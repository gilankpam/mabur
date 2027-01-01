# Luckfox Pico (RV1103) with the SC3336 camera

A proof of concept: `maburd` built for a Rockchip RV1103 board, with the
encoder driven through Rockchip's media libraries instead of SigmaStar's.
The link, the radio driver and the protocol are the same code, so the ground
station needs no change beyond matching `RC_VERSION`.

**Status: camera, encoder and radio run on a real board and link to the ground
station; a proof of concept, not flown.** With an 8812EU on the firmware image
below, the link carries 1152x648 at 60 fps and 20 to 27 Mbps from the encoder
on MCS4 at 40 MHz with about 65 % of the core busy (about 48 % at 5 Mbps), or
1920x1080 at 60 fps and 10 Mbps with about 60 %. On a Luckfox Pico Mini B with the vendor's 5.10.110 image, `maburcam`
gives 1152x648 at a steady 60.0 fps, 6 ms from capture to encoded frame, about
20 % of the core and 10 MB of memory available. The picture is clean and a shade
bluer than the full-size mode. With generated pictures the encoder holds 1 to
24 Mbit/s, but its keyframes are far too big for a weak link until they are
capped, which is not built:
[`findings/2026-12-31-rv1103-encoder.md`](findings/2026-12-31-rv1103-encoder.md).

## What is different

`drone/venc/venc_core.h` is the seam. `MABUR_VENC` (CMake) picks what is
behind it: `star6e` (default) or `rkmpi`, which is
`drone/venc_rkmpi/venc_core_rkmpi.c`:

    SC3336 -> ISP (rkaiq: exposure, white balance) -> VI -> VENC H.265 CBR
           -> encoder thread -> /mabur_f ring -> the rest of maburd

| Works the same | Not ported |
|---|---|
| bitrate, frame rate and keyframe requests from the link | anything above 60 fps |
| the 1:1 droppable-frame split (`VENC_GOPMODE_TSVC2`) | slices (`venc.slices` must be 1), so no slice salvage |
| mirror / flip, a rebuild over MAVLink | `qp_delta`, `max_ipprop`, `min_iqp`, `superframe_p_pct`, `intra_refresh_*`, ROI: ignored, and said so at boot |
| frame timestamps and `enc_us` | snapshot, the SD recorder |
| the phase lock ([`phase-lock.md`](phase-lock.md)): the ground station steers the camera's frame rate | |

`venc.fps` and `venc.size` pick the camera mode, the first row that fits:

| `venc.fps` | `venc.size` up to | Camera mode | Field of view | Camera driver |
|---|---|---|---|---|
| up to 30 | 2304x1296 | 2304x1296 at 30 fps (25 on the 5.10.110 image) | full | stock |
| 31 to 60 | 1152x648 | 1152x648 at 60 fps, 2x2 binned | full | patched `sc3336.ko` |
| 31 to 60 | 1920x1080 | 1920x1080 at 60 fps, a window | the centre 83 % each way | patched `sc3336.ko` |

The 60 fps mode is `drone/venc_rkmpi/sc3336-60fps.patch`. The SC3336's vendor
driver has no such mode, so the patch takes it from the sister chip's
(SC3336P): the registers that differ between that chip's full-size and binned
modes, put on the SC3336's own 30 fps table. The clocks agree (51 MHz over
1280 x 664 is 60.0 fps) and the sensor delivers that rate.

The 1920x1080 mode is in the same patch and is no vendor mode either: the
sensor is rated for 30 fps at full size, and this mode reads its rows 1.7 times
faster. It is the 30 fps table with a centred window, 1160 lines a frame, and
both sensor clocks multiplied by 29/17: the pixel clock from 51 to 87 MHz, the
link from 510 to 870 Mbit/s a lane. The two must move together; with only the
pixel clock raised the picture is shifted sideways and its edges are jagged. On
one sensor, in a bright room and with the camera still, the picture is as clean
as the 30 fps mode's and the frame rate a steady 60.0.
`bundle/mabur.luckfox.toml` and the image select this mode. It needs three
settings:

- `venc.sensor_bin` pointing at its own tuning files: `out/luckfox/iq-1080`,
  on the image `/usr/share/iqfiles-1080`. They use the full picture's lens
  shading table on the window, which is a little too strong at its corners.
- 20 MB of camera memory, so `rk_dma_heap_cma=24M` on the kernel command line,
  which the image has. With 12M the encoder channel is not created.
- `encoder.bitrate_max_kbps = 10000`. The one core is busier in this mode. Above about 12 Mbit/s the TX queue backs up, the congestion shed
  ([`link-adaptation.md`](link-adaptation.md)) drops the droppable frames and
  the ground station shows 30 fps. At 10 Mbit/s the link holds 60 fps on MCS4 at
  40 MHz with about 60 % of the core busy.

**The ground station's colour correction must be off for this drone**
(`[colortrans] enable = false` in `maburplay.toml`, the page toggle on the web
GS; mabur-ground `docs/colortrans.md`). It undoes the flattening that the other
drones' sensor file applies on purpose. The SC3336's tuning files are the
vendor's and give a normal picture, so the correction would distort it. The
setting belongs to the ground station and does not follow the drone. On those
drones the flattening also keeps frame sizes down at low bitrates; this build
has no counterpart.

**The encoder starts on a frame while the camera is still reading it out.** The
ISP writes into a wrap buffer of half the picture's height and the encoder
follows it (Rockchip's "wrap" mode), so a frame is encoded about 4 ms after its
last line: 20 ms from the start of the readout at 1920x1080, where encoding a
finished frame took 30. It is used when `venc.size` is the camera mode's own
size. With a quarter of the height, the vendor sample's value, the encoder
fell behind about once in 500 frames at 1920x1080 and 60 fps and skipped the
frame; with half it did not in 10 000. A skipped frame (a gap in the encoder's
sequence numbers) asks for a keyframe, like a frame lost to a full ring.

**The phase lock writes the sensor's frame length itself**, over the camera's
I2C bus: the driver's control for it cannot make a frame shorter than the
mode's own, which steering needs. One line is 52 mfps at 1920x1080. The auto
exposure runs at a fixed frame rate and leaves the register alone.

The encoder does not mark its droppable frames in the stream the way the link
reads them; it reports them beside it (`enRefType`). `publish()` sets the NAL
type from that.

The RV1103 has one Cortex-A7, where `maburd`'s thread placement assumes two.
On one core it pins nothing and leaves the TX writer at normal priority.
The radio driver's housekeeping runs at the lowest priority here (devourer's
`tuning.j3_runtime_nice`, set in `real_mode.cpp`): every 2 s it is 25 to 45 ms
of register transfers, and at normal priority the frames sent meanwhile arrive
about 10 ms late. That is enough to widen the ground station's lateness
allowance and to drop its phase lock every half minute.

With all of that, the ground station measures 45 ms from the start of a frame's
readout to the screen at 1920x1080, 60 fps and 10 Mbit/s on MCS4 at 20 MHz,
phase lock held: 20 ms to the encoded frame, 7 on the air and in FEC, 4 to
decode, 8 waiting for the refresh, 4 to the display.

## Build

    git clone --depth 1 https://github.com/LuckfoxTECH/luckfox-pico
    export LUCKFOX_SDK=$PWD/luckfox-pico
    tools/build-luckfox.sh          # -> out/luckfox/maburd, maburcam
    tools/build-luckfox-sc3336.sh   # -> out/luckfox/sc3336.ko, iq/, iq-1080/ (60 fps)

The SDK's GCC 8.3 cannot compile mabur, so the first run builds GCC 13 over
the SDK's own sysroot. Only the SDK's `tools/linux/toolchain/`, `media/`,
`sysdrv/source/kernel/` and `sysdrv/drv_ko/rockit/` are used.

**The SDK must match the kernel of the image `maburd` will run on** (`uname -r`):
the camera module loads only on its own kernel release, and the media
libraries' structs change between versions. The firmware image below needs the
SDK's current `main` (5.10.160). For a vendor image on 5.10.110 check out
commit `6a7f87806f` (July 2024).

## Firmware image

`firmware/` builds a small image for the Mini B like it does for the other
drones (OpenIPC's buildroot, its `rockchip-rv1106` kernel, `maburd`), in place
of the vendor's with its Samba and Python. It boots, and on it
`maburcam` gives the same steady 60 fps at 19 % of the core. With `maburd`
running, 13 MB of memory is available in either 60 fps mode.

    export LUCKFOX_SDK=<luckfox-pico on main>
    tools/build-luckfox.sh && tools/build-luckfox-sc3336.sh
    firmware/builder.sh rv1103_fpv_luckfox-pico-mini-b

Use a `FIRMWARE_DIR` no ssc338q board was built in. In
`firmware/openipc/output/images/`:

| File | Partition | What |
|---|---|---|
| `boot.img` | mtd3 `boot`, 4 MB | kernel and device tree |
| `rootfs.ubi.rv1103` | mtd4 `oem`, 30 MB | the system (read-only squashfs) and a volume for settings |
| `env.img` | mtd0 `env` | the kernel command line: root on mtd4, camera reservation 24 MB |

U-Boot and the partition table stay the vendor's. So does the vendor's root
filesystem in mtd6: with mtd0, mtd3 and mtd4 saved first, writing those three
back restores the old system.

To install over USB, hold BOOT while plugging the board into a computer. It
comes up in Rockchip's loader mode (`2207:110c`), and Rockchip's `upgrade_tool`
(the SDK's `tools/linux/Linux_Upgrade_Tool/`) writes the three files.
`rv1106_download_*.bin` is made in the SDK's `sysdrv/source/uboot/rkbin` with
`tools/boot_merger RKBOOT/RV1106MINIALL.ini`. The numbers are 512-byte sectors:

    upgrade_tool db rv1106_download_*.bin
    upgrade_tool rl 0x0 0x200 mtd0.img        # save the three partitions first
    upgrade_tool rl 0x800 0x2000 mtd3.img
    upgrade_tool rl 0x2800 0xf000 mtd4.img
    upgrade_tool el 0x2800 0xf000
    upgrade_tool wl 0x0 env.img
    upgrade_tool wl 0x800 boot.img
    upgrade_tool wl 0x2800 0xf000 rootfs.ubi.rv1103
    upgrade_tool rd

The system image goes onto an erased partition and with the partition's size,
which the tool asks for. That erases the settings with it: copy the pairing key
again (`scp -O mabur.key root@192.168.77.1:/etc/mabur.key`) and set
`radio.channels` in `/etc/mabur.toml` to the ground station's.

What is particular about it:

- **Two C libraries.** Rockchip's camera libraries exist for uClibc only, the
  rest of the image is glibc. `maburd` is the uClibc build from
  `tools/build-luckfox.sh`, with its own loader and libraries in `/oem/usr/lib`.
- **The USB port does one thing at a time.** At boot it is a network card to the
  computer: `ssh root@192.168.77.1`. Root has no password on this image, and
  OpenIPC's first-login step that asks for one is taken out (`builder.sh`):
  whoever holds the USB port or the serial pins is root. It is a serial port too, with the kernel's boot messages and a login.
  If no computer has set the port up 10 s after `S95radio` runs, `usb-host` gives
  it to the radio and starts `maburd`. To get ssh back, plug it into a computer
  and power-cycle it. Do not switch back by writing to `otg_mode`: the kernel can
  crash.
- **Radio register transfers go one at a time.** This build sets devourer's
  `usb.ctrl_batch` off (`real_mode.cpp`). Sent back to back, as on the other
  drones, they stop an 8812EU answering on this board's USB host, and it then
  stays at full speed until its 5 V is cut.
- **8812EU and 8812CU radios.** The CU has not linked yet.
- **The serial pins are the way in while the radio has the port.** 115200 baud,
  3.3 V: pin 4 is the board's TX, pin 5 its RX, pin 2 ground. `ttyFIQ0` has to be
  the only `console=` in `env.img`: U-Boot keeps just the first, and with the
  USB serial port as console and no computer reading it, the start-up scripts
  block for good.
- **Pin 1 is the USB port's own 5 V, without a diode between.** It can power the
  board and the radio while the port is in use, but never with a computer
  plugged into the port as well.
- The 60 fps camera driver and its tuning files are included:
  `maburcam /etc/mabur.toml` is the camera test.

**`rockit.ko` must be loaded with the helper processor's firmware**
(`hpmcu_wrap.bin` from the SDK, `load_rockchip` passes it). Without it the driver
writes zero to physical address `0xe0` a few times a second. Any program can be
loaded there, so random commands crash and files read back wrong. OpenIPC's own
`load_rockchip` for this chip leaves the firmware out.

If the board no longer boots or answers: hold BOOT while plugging it in, load
`rv1106_download_*.bin` with Rockchip's `upgrade_tool db`, and write saved copies
of `boot` (`wl 0x800`) and `env` (`wl 0x0`) back. The vendor's system in the last
partition then starts again, with adb.

## Flight controller OSD

The image turns on two serial ports for a flight controller, and `maburd` reads
its OSD (MSP DisplayPort) from UART4:

| Port | Device | Board TX, to the FC's RX | Board RX, from the FC's TX |
|---|---|---|---|
| UART4 (default) | `/dev/ttyS4` | pin 11 | pin 10 |
| UART3 | `/dev/ttyS3` | pin 12 | pin 13 |

Both are 3.3 V. Connect the grounds too (pin 2 or 21). On the flight controller
set that UART to MSP DisplayPort at 115200 baud. For UART3 set
`serial = "/dev/ttyS3"` under `[msp]` in `/etc/mabur.toml`.

**Do not put the flight controller on UART2 (pins 4 and 5), the console.** U-Boot
reads that port at power-on and takes some bytes as commands: `0x02` for the
loader mode, `0x03` to stop the boot. OSD messages are full of those bytes, so a
flight controller that is already sending can keep the board from booting.

Without a flight controller `maburd` runs as before, only without an OSD. With
one, the ground station also learns whether it is armed. Not yet tried with a
flight controller.

A board installed before the ports were on needs only the new `boot.img`; the
settings stay. It also keeps its old `/etc/mabur.toml`: set `enable = true` and
`serial = "/dev/ttyS4"` under `[msp]` there.

## Camera test, without the radio

`maburcam` runs only the camera and encoder. It works on the stock image with
the board on a USB cable, so nothing is flashed. Do this before "Board setup".

1. Check that the module fits: `adb shell uname -r` must print the release in
   the `vermagic=` line of the module build. If not, stop: the module will not
   load, and the board has no camera until the old one is back.
2. Copy the files, keeping the old module:

       adb shell mkdir -p /userdata/mabur
       adb push out/luckfox/maburcam out/luckfox/iq out/luckfox/iq-1080 bundle/mabur.luckfox.toml /userdata/mabur/
       adb shell cp /oem/usr/ko/sc3336.ko /userdata/mabur/sc3336.ko.stock
       adb push out/luckfox/sc3336.ko /oem/usr/ko/sc3336.ko
       adb shell 'sync; reboot'

3. Stop the stock camera app and run 10 s at 6 Mbit/s:

       adb shell RkLunch-stop.sh
       adb shell /userdata/mabur/maburcam /userdata/mabur/mabur.luckfox.toml 10 6000 /userdata/mabur/cam.h265

It prints a line per second, then `ok` or `FAIL` for the frame rate, the
droppable frames and lost frames, with the CPU load and free memory. Pull
`cam.h265` and look at it: wrong colours or a shifted picture mean the camera
mode needs work, which the counters cannot see. To undo, copy
`sc3336.ko.stock` back and reboot. For the stock driver's 30 fps, change the
config as its comment says.

## Board setup, on the vendor's image

The firmware image above takes care of steps 1 and 3; step 2 applies to both.

1. **USB must be in host mode.** The Pico has one USB port and the stock image
   makes it a device port, so the radio never appears. Set
   `dr_mode = "host"` under `&usbdrd_dwc3` in the SDK's
   `rv1103g-luckfox-pico.dts` and rebuild the image. After that `adb`
   over USB is gone: have the serial console (or Ethernet on a Pico Plus)
   working first.
2. **Power the radio separately.** An 8812EU draws far more than the board can
   pass through; give it its own 5 V supply with a common ground.
3. **Stop the stock camera app**, which holds the camera: `RkLunch-stop.sh`.
   To keep it off, remove the `rkipc` start from `/oem/usr/bin/RkLunch.sh`,
   but leave its `insmod_ko.sh` call: that loads the camera and encoder
   modules.

## First run

Copy `out/luckfox/maburd` to `/usr/bin/`, `bundle/mabur.luckfox.toml` to
`/etc/mabur.toml` and the pairing key to `/etc/mabur.key` (the camera module
and the tuning files in `/userdata/mabur` stay from the camera test), then run
`maburd -c /etc/mabur.toml` by hand. `bundle/S96mabur` works as the init
script once that is good.

What to read in the output, in order:

- `opened device 0bda:…`: the radio is on the bus. If not, it is step 1 or 2.
- `> venc: camera m00_b_sc3336 …`: the sensor driver is loaded.
- `> venc: frame N: nal type T, ref type R …` for the first six frames. Expect
  19/0 (a keyframe), then 1/5 and 1/3 in turn. **Ref type 5 is the droppable
  frame.** Without any, video works but every frame is sent as important.
- `no frame for 5 s`: the pipeline started but the camera delivers nothing.

If channel creation fails, suspect memory: the image reserves 24 MB for camera
and encoder buffers (`RK_BOOTARGS_CMA_SIZE`, `rk_dma_heap_cma=` on the kernel
command line). The 1152x648 mode uses 8.1 MB of it at its peak and the 1920x1080 mode 20 MB; the rest is
idle, because Linux cannot use what is reserved.

## Open questions for the bench

- CPU above 27 Mbps, and on rungs other than MCS4 at 40 MHz.
- Memory left at 1920x1080 and 30 fps. The stock app saves some with a wrapped line
  buffer and shared reference buffers; neither is used here.
- Glass-to-glass latency. The camera alone adds up to 17 ms at 60 fps, 33 ms at 30.
- The 1920x1080 mode in low light, with the camera moving, on a second
  sensor, and for longer than a few minutes.
