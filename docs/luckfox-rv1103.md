# Luckfox Pico (RV1103) with the SC3336 camera

A proof of concept: `maburd` built for a Rockchip RV1103 board, with the
encoder driven through Rockchip's media libraries instead of SigmaStar's.
The link, the radio driver and the protocol are the same code, so the ground
station needs no change beyond matching `RC_VERSION`.

**Status: never run on a board.** Under ARM emulation the binary starts with
the vendor libraries and stops at "no radio found", and the encoder code
passes start, stop, restart, bitrate and frame-order checks against a fake
media SDK. No real camera, encoder or radio has been involved.

## What is different

`drone/venc/venc_core.h` is the seam. `MABUR_VENC` (CMake) picks what is
behind it: `star6e` (default) or `rkmpi`, which is
`drone/venc_rkmpi/venc_core_rkmpi.c`:

    SC3336 -> ISP (rkaiq: exposure, white balance) -> VI -> VENC H.265 CBR
           -> encoder thread -> /mabur_f ring -> the rest of maburd

| Works the same | Not ported |
|---|---|
| bitrate, frame rate and keyframe requests from the link | 60 fps and up: the stock camera driver has one linear mode, 2304x1296 at 30 fps |
| the 1:1 droppable-frame split (`VENC_GOPMODE_TSVC2`), if the encoder marks it as expected ("First run") | slices (`venc.slices` must be 1), so no slice salvage |
| mirror / flip, a rebuild over MAVLink | `qp_delta`, `max_ipprop`, `min_iqp`, `superframe_p_pct`, `intra_refresh_*`, ROI: ignored, and said so at boot |
| frame timestamps and `enc_us` | phase lock, snapshot, the SD recorder |

The RV1103 has one Cortex-A7, where `maburd`'s thread placement assumes two.
On one core it pins nothing and leaves the TX writer at normal priority.

## Build

    git clone --depth 1 https://github.com/LuckfoxTECH/luckfox-pico
    LUCKFOX_SDK=$PWD/luckfox-pico tools/build-luckfox.sh     # -> out/luckfox/maburd

The SDK's GCC 8.3 cannot compile mabur, so the first run builds GCC 13 over
the SDK's own sysroot. Only the SDK's `tools/linux/toolchain/` and `media/`
are used.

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
`/etc/mabur.toml` and the pairing key to `/etc/mabur.key`, then run
`maburd -c /etc/mabur.toml` by hand. `bundle/S96mabur` works as the init
script once that is good.

What to read in the output, in order:

- `opened device 0bda:…`: the radio is on the bus. If not, it is step 1 or 2.
- `> venc: camera m00_b_sc3336 …`: the sensor driver is loaded.
- `> venc: frame N: nal type T …` for the first six frames. Expect 19 (a
  keyframe) and then 1 and 0 in turn. **0 is the droppable frame.** If the
  second type is 2 or anything else, video works but every frame is sent as
  important, and `publish()` needs to learn that type.
- `no frame for 5 s`: the pipeline started but the camera delivers nothing.

If channel creation fails, suspect memory: the SDK reserves 24 MB for camera
and encoder buffers (`RK_BOOTARGS_CMA_SIZE`). The bundled config starts at
1280x720 for that reason.

## Open questions for the bench

- CPU: does one core carry FEC, USB and the ISP's exposure loop at 30 fps, and
  up to which bitrate?
- Memory left at 1920x1080. The stock app saves some with a wrapped line
  buffer and shared reference buffers; neither is used here.
- Glass-to-glass latency. A 30 fps camera alone adds up to 33 ms.
