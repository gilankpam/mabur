# Luckfox Pico (RV1103) with the SC3336 camera

A proof of concept: `maburd` built for a Rockchip RV1103 board, with the
encoder driven through Rockchip's media libraries instead of SigmaStar's.
The link, the radio driver and the protocol are the same code, so the ground
station needs no change beyond matching `RC_VERSION`.

**Status: the camera and encoder run on a real board, the radio has not been
tried.** On a Luckfox Pico Mini B with the vendor's 5.10.110 image, `maburcam`
gives 1152x648 at a steady 60.0 fps, 6 ms from capture to encoded frame, about
20 % of the core and 10 MB of memory available. The picture is clean and a shade
bluer than the full-size mode. The scene was still, so the encoder never went
above about 4 Mbit/s: higher rates are untested.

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
| frame timestamps and `enc_us` | phase lock, snapshot, the SD recorder |

`venc.fps` picks the camera mode. Both show the full field of view:

| `venc.fps` | Camera mode | `venc.size` up to | Camera driver |
|---|---|---|---|
| up to 30 | 2304x1296 at 30 fps (25 on the 5.10.110 image) | 2304x1296 | stock |
| 31 to 60 | 1152x648 at 60 fps, 2x2 binned | 1152x648 | patched `sc3336.ko` |

The 60 fps mode is `drone/venc_rkmpi/sc3336-60fps.patch`. The SC3336's vendor
driver has no such mode, so the patch takes it from the sister chip's
(SC3336P): the registers that differ between that chip's full-size and binned
modes, put on the SC3336's own 30 fps table. The clocks agree (51 MHz over
1280 x 664 is 60.0 fps) and the sensor delivers that rate.

The encoder does not mark its droppable frames in the stream the way the link
reads them; it reports them beside it (`enRefType`). `publish()` sets the NAL
type from that.

The RV1103 has one Cortex-A7, where `maburd`'s thread placement assumes two.
On one core it pins nothing and leaves the TX writer at normal priority.

## Build

    git clone --depth 1 https://github.com/LuckfoxTECH/luckfox-pico
    export LUCKFOX_SDK=$PWD/luckfox-pico
    tools/build-luckfox.sh          # -> out/luckfox/maburd, maburcam
    tools/build-luckfox-sc3336.sh   # -> out/luckfox/sc3336.ko, iq/ (60 fps)

The SDK's GCC 8.3 cannot compile mabur, so the first run builds GCC 13 over
the SDK's own sysroot. Only the SDK's `tools/linux/toolchain/`, `media/` and
`sysdrv/source/kernel/` are used.

**The SDK must be the one the board's image was built from.** The camera
module loads only on its own kernel release, and the media libraries' structs
change between versions. `adb shell uname -r` tells: 5.10.160 is the SDK's
current `main`; for 5.10.110 check out commit `6a7f87806f` (July 2024).

## Camera test, without the radio

`maburcam` runs only the camera and encoder. It works on the stock image with
the board on a USB cable, so nothing is flashed. Do this before "Board setup".

1. Check that the module fits: `adb shell uname -r` must print the release in
   the `vermagic=` line of the module build. If not, stop: the module will not
   load, and the board has no camera until the old one is back.
2. Copy the files, keeping the old module:

       adb shell mkdir -p /userdata/mabur
       adb push out/luckfox/maburcam out/luckfox/iq bundle/mabur.luckfox.toml /userdata/mabur/
       adb shell cp /oem/usr/ko/sc3336.ko /userdata/mabur/sc3336.ko.stock
       adb push out/luckfox/sc3336.ko /oem/usr/ko/sc3336.ko
       adb shell 'sync; reboot'

3. Stop the stock camera app and run 10 s at 6 Mbit/s:

       adb shell RkLunch-stop.sh
       adb shell /userdata/mabur/maburcam /userdata/mabur/mabur.luckfox.toml 10 6000 /userdata/mabur/cam.h265

It prints a line per second, then `ok` or `FAIL` for the frame rate, the
droppable frames and lost frames, with the CPU load and free memory. Pull
`cam.h265` and look at it: wrong colours or a shifted picture mean the binned
mode needs work, which the counters cannot see. To undo, copy
`sc3336.ko.stock` back and reboot. For the stock driver's 30 fps, change the
config as its comment says.

## Board setup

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
and `/userdata/mabur/iq` stay from the camera test), then run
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
command line). The 1152x648 mode uses 8.1 MB of it at its peak; the rest is
idle, because Linux cannot use what is reserved.

## Open questions for the bench

- CPU: does one core carry FEC, USB and the ISP's exposure loop at 60 fps, and
  up to which bitrate?
- Memory left at 1920x1080 and 30 fps. The stock app saves some with a wrapped line
  buffer and shared reference buffers; neither is used here.
- Glass-to-glass latency. The camera alone adds up to 17 ms at 60 fps, 33 ms at 30.
