# The airtime model — how frame bytes become latency and jitter

The reference for how a frame's bytes turn into air time, completion delay
and jitter; for the **encoder bitrate formula** (this page is its one
home — other pages link here); for the per-rung UEP overhead policy; and
for the encoder size knobs that work, and the ones that don't, on this
SoC. Measured figures come from the bench, the prod pair at mcs5 /
10 Mbit/s 20 MHz, unless marked otherwise. Dated history (the AirBalancer
solver, the 4-stream flat-refs policy, the measured bitrate inputs, the
parked 90 fps canary): `docs/findings/2026-08-29-airtime-model-history.md`.

## 1. The model

The wire is a serial pipe only ~2.4× faster than the video it carries.
An AU is *complete* at the GS when its last needed symbol (data + FEC)
has arrived and decoded, so:

    completion(frame) ≈ capture + encode + air_bytes / drain_rate
    air_bytes         = payload_bytes × (1 + overhead(sid)) (+ framing)

The nominal `len·(1+ov)` term underestimates real air at large frames:
header and fragment framing and repair rounding measured a reproducible ~2×
gain error in the open-loop model
(`docs/findings/2026-08-29-airtime-balance-spike.md`), and framing excess
runs ~5 % at large frames, more as frames shrink. The bitrate formula
below counts it from a model of the sender, not from a measurement.

### The encoder bitrate formula

`RcAgent::run_bitrate_policy` (`drone/src/rc_agent.cpp`) sets the
encoder's rate from the applied op:

    kbps = the highest bitrate with  video_air_share(kbps) ≤ airtime_budget

`video_air_share` (`drone/src/air_rate.h`) is the share of the air the
video takes as the sender really spends it. Per layer (base `f0` of the
bytes, enh the rest; each layer is every other frame, so `fps/2` frames a
second):

    len   = mean frame bytes of the layer = kbps·125·share / (fps/2)
    n     = len / 1376 + 0.5          packets (a frame is cut into
                                      ceil(len/1376) equal-size packets)
    r     = max(n·ov + 0.5, floor)    repairs (ceil(n·ov) per frame, and
                                      at least the rung's repair floor, §2)
    air   = (fps/2) · (n + r) · packet_air(len/n + 29)

plus one probe packet after every frame:

    probe = fps · packet_air(1405)    at the next MCS up, same width

`packet_air(bytes)` is the packet's bytes at the nominal PHY rate plus a
fixed per-packet cost: what a full 1405-byte packet loses between the
nominal rate and `delivered_mbps` (nominal ×
`air_clock.efficiency_<bw>[mcs]`, §7). The efficiency tables are measured
with full-size packets, and the loss they measure (preamble, gaps, backoff)
is per packet, so a short packet pays all of it. The 29 bytes are the
packet header (21) and the fragment framing (8). The share only grows with
the bitrate, so the answer is found by bisection.

- Both layers fly the op's MCS; the two terms differ by their share of the
  bytes and their overhead.
- `ov_base`, `ov_enh` = the commanded per-rung pair from the RCF (§2), or
  the debug-HTTP `ov_base_pct`/`ov_enh_pct` override while both are set.
- `f0` = `kShareBase` = **0.60**, a fixed base byte share (the median of
  flight-0000).
- `fps` = the frame rate the drone commands: `venc.fps`, or
  `low_power.fps` while the low-power mode is active.
- `airtime_budget` = `encoder.airtime_budget`, (0, 1], default **0.70**:
  the share of the air the video takes, with its repairs, packet overhead
  and probe. The rest is what the GS uplink, MSP and re-sends have.
- The probe is counted whether or not the GS commands one. The target is
  a function of the operating point and the frame rate alone, so a probe
  coming and going writes no bitrate (every write costs a keyframe).
- The result is clamped to `[encoder.bitrate_min_kbps,
  encoder.bitrate_max_kbps]`, capped at `low_power.bitrate_kbps` while the
  low-power mode is active (`docs/link-adaptation.md`), and rounded to
  100 kbps.
- Write policy: forced on entering LINKED and on the 5 s re-assert
  (`kReassertMs`); otherwise every decrease is written at once and an
  increase at most once per second. State latches only when the encoder
  verb succeeds, so a failed write is retried on the next RCF.

**Why the inputs are fixed.** On Star6E every `MI_VENC_SetChnAttr` that
changes the rate emits a keyframe that bypasses `idr_rate_limit` (15 real
changes → 15 IDRs; same-value writes → none). A formula fed with live
measurements (a measured base share and framing excess) re-evaluated on
every RCF and dithered across the 100 kbps grid: ~150 keyframes per
12-minute flight for a few percent of airtime accuracy. A probe is not a
term either: the probe stream changes MCS only, never bitrate (§6), so it
costs zero encoder writes and zero IDRs.

### Completion delay and the encoder

Measured calibration: completion delay ≈ **4.2 ms + 0.85 µs per payload
byte** (≈ 9.4 Mbit/s effective payload drain at mcs5/20). The encoder
contributes almost nothing to its variance: `maburd` publishes into the
frame ring at a flat 16.7 ms cadence, publish jitter EMA 0.3–0.5 ms,
pts→publish < 1 ms for every frame type. That pts→publish figure is
cross-timebase (vendor pts leads CLOCK_MONOTONIC), so it proves flatness,
not absolute encode latency; the wire `enc_us` (MI_SYS_GetCurPts basis) is
the true per-frame figure.

### Jitter is the second difference of air sizes

Inter-completion interval = 16.7 ms + (air_this − air_prev)/rate, and the
player's jitter metric is an EMA of |Δ interval| — an alternation
detector. Any pattern that makes consecutive frames occupy different air
time shows up multiplied by ~2:

| pattern | EMA |
|---|---|
| payload sizes alternating 1.8:1 (a 2-back reference structure, TRAIL_R vs TRAIL_N) | ~21 ms |
| equal payloads, unequal per-class FEC overhead (base 2.5× air vs enh 1.5×) | ~10–15 ms |
| equal air per class | **5–8 ms** |

The remaining 5–8 ms is the floor: ~2–5 ms of transport noise
(FEC-generation close timing, USB/radio batching, scheduling) plus
scene-driven within-class size variance under CBR. The only lever below
it is more air-rate headroom — running at lower utilization or a higher
MCS margin halves the 0.85 µs/B slope — which is a ladder-policy trade,
not a config knob.

## 2. Overhead policy — a per-rung pair

UEP is expressed only through FEC overhead: both layers ride the op's
MCS, and every `[[link.ladder]]` rung carries an `overhead_base` /
`overhead_enh` pair (GS config, 0.1–2.0, `overhead_base >= overhead_enh`
enforced — the base layer is the one every frame depends on; bundle
0.5 / 0.25 on every rung). The GS sends the rung's pair in the RCF and the
drone applies it directly to the two `UepEncoder` layers
(`set_layer_overhead`, no per-frame redistribution). A pinned link uses
`link.static_overhead_base` / `static_overhead_enh`; before the first op
arrives the drone runs both layers at overhead 0.5 (not a setting). The
values are actual overhead (0.5 = +50 % repair bytes).

The pair is a jitter trade (§1): any base/enh difference is a
per-class air difference, which the jitter EMA shows at ~2× Δair /
wire-rate. Measurement basis for the pairs:
`docs/findings/2026-08-30-same-rate-uep.md`.

### Repairs at the frame end

Sources ship as soon as they are sealed, in every stream. A repair covers
only the symbols sealed before it, so a placement that spends credit
continuously — one repair per whole `overhead` credit, as it accrues —
does not leave a frame's tail with no repair at all: a repair still
fires every `1/ov` seals, and the undeclared streams add a frame-end
tail repair of their own as a backstop. The weakness is depth, not
absence: a frame's last ~`1/ov` packets (`ov` is the layer's overhead)
have less than one repair behind them inside the frame, so a loss
there often waits for the next frame
of the layer (two display periods at 120 fps, since base and enhance
alternate), completes next to it, and the display drops one of the
pair. The undeclared streams (MSP, linkbench) run exactly this
continuous placement, plus one tail repair built at `flush()` as a
burst-tail backstop.

Every video frame declares itself instead (`UepEncoder::add_frame` calls
`SwEncoder::begin_frame` before fragmenting it). Its repairs cover only that
frame and leave together right behind its last source:

- **Equal packets.** The frame is cut into the fewest packets that hold it
  (`n`), all of one size, so no packet carries padding beyond a few bytes. The
  largest symbol is 1384 B (`kVideoSymbolSize`), a 1405 B packet with its
  21-byte header.
- **Parts.** A frame of more than 128 packets (`kFrameWindowCap`, about
  175 kB) is cut into equal parts of at most 128, each its own FEC frame with
  its own frame number and repairs, so a big frame is protected throughout.
- **Repair count.** `ceil(n × ov)`, at most what the code can build. The
  rounding is not carried into another frame, and there is no separate tail
  repair.
- **Repair floor.** At a rung that aggregates (§7) a frame gets at least
  `ampdu.max_num` repairs (6): as many as one aggregate holds packets. A
  frame then survives the loss of any one transmission at every rung: one
  packet where the rung flies singles (`ceil(n × ov)` is at least 1), one
  aggregate where it aggregates. Without the floor an enh frame of fewer
  than 21 packets has fewer than 6 repairs at overhead 0.25, and one lost
  aggregate takes it whole. `RcAgent` sets the floor with every op
  (`AppliedOp::min_repairs`, `SwConfig::min_repairs`); the GS reads each
  frame's repair count from its packets, so nothing there follows it. The
  bitrate formula counts the floor (§1): it costs bitrate only where frames
  are small: about 2 % at MCS 4 / 20 MHz and MCS 2 / 40 MHz at 60 fps
  (7 % at 90 fps, 12 % at 120 fps), 3 / 7 % one rung up at 90 / 120 fps,
  and nothing above that.
- **The code.** A systematic Reed-Solomon code over GF(256), built with an
  additive FFT (`common/src/rs_fft.cpp`) on the hot thread as the part ends.
  Any `n` of the part's packets rebuild it. Its cost grows with
  `n × log2(repairs)`. It has room for 256 packets, repairs rounded up to a
  power of two, so a full part of 128 takes up to 128 repairs.

With repairs off (`overhead <= 0`) nothing is built and the packets carry no
frame fields.

**Why the reach stops at the frame.** A repair that also covers an earlier
frame carries that frame's losses as extra unknowns. After a dropout, every
new repair would hold old losses, and the next frames could not be solved
either: at a low rate a base frame is about 11 packets, so a reach of 128
packets spans many frames. Kept inside its frame, a repair has only that
frame's losses to solve, so the frame completes as long as it lost no more
packets than it has repairs. An earlier frame that is still
incomplete is not FEC's job: a late base frame is recovered by the NACK
(`docs/fec-nack.md`), a late enhance frame is skipped.

The rule has no config key: it applies to every declared frame
unconditionally. Undeclared streams repair over their configured window, across
flushes. The repair header carries `seq` and `window_len`, so the decoder needs
no knowledge of the rule. Because the reach varies per frame, the GS gap
timeout sizes its wait from `SwDecoder::repair_window_recent` (the largest
reach of the last one to two seconds), not from the session's high-water mark,
which one big frame would otherwise raise for good.

Measurements: `docs/findings/2026-11-08-frame-tail-repairs.md`.

## 3. Encoder-side size shaping — what works on this SoC

The encoder decides payload sizes; the transport faithfully converts
their variance into jitter. Knobs, in order of proven usefulness:

- **Reference structure is the big lever.** `venc.ref_base` /
  `ref_enhance` / `ref_pred` program the SVC-T hierarchy
  (`MI_VENC_ParamRef_t`); bundle 1 / 1 / true = every other frame
  droppable with enhance→base prediction, which keeps base and enhance
  payloads equal. A 2-back reference structure is structurally 1.8:1
  (windowed CBR won't equalize it) — don't run it if jitter matters.
  The rolling refresh (`venc.intra_refresh_frames` / `intra_refresh_qp`,
  `MI_VENC_IntraRefresh_t`) would spread intra cost across P frames, but
  it only runs at a GOP start and the defaults have no periodic refresh
  (`venc.gop_s` 0), so the sweep ships off too (`intra_refresh_frames`
  0). The QP field is a no-op on star6e CBR regardless — the stripe is
  coded at the RC's P QP and the I-frame knobs below do not catch it;
  only the `superframe_p_pct` re-encode cap does, at +4 ms encode:
  `docs/findings/2026-10-15-gdr-slices.md`. The picture now heals on
  demand instead (`docs/fec-nack.md` "Demand refresh");
  `drone/venc/venc_cfg.h` documents each field.
- **`venc.max_ipprop`** (config, 0=off; also volatile via
  `:8301 POST /venc/set?max_ipprop=N`) programs `u32MaxIPProp` — the ONE
  RC size cap star6e actually enforces (dose-response measured). It bounds
  the I:P *ratio*: the default is 2, which clips the IDR size
  distribution flat at 2× the P average. Achieved-ratio floor ≈ 1.4 (I-QP
  rails); below that the encoder refuses. It's worst-case insurance —
  inert while the natural ratio is under the cap.
- **`venc.qp_delta`** (s32IPQPDelta, −12..12, bundle 4) is a weak bias:
  ~2% IDR size per QP step. Average-shifter, not a bound.
  **Every RC write stages the whole intent** (`qp_delta`, `max_ipprop`,
  `min_iqp`, `max_iqp` — `g_rc_intent` in `drone/venc/star6e_controls.c`):
  `MI_VENC_GetRcParam` returns stale driver defaults for ~5 s after
  `StartRecvPic`, so a Get→modify→Set of one field in that window would
  silently revert another. The encoder loop prints `rc_readback t+10s: …
  OK|MISMATCH` so the log proves what the encoder holds, not just what was
  written.
- **`venc.min_iqp`** (config, 0=leave firmware 12, bundle **34**; also
  volatile via `:8301 POST /venc/set?min_iqp=N`, 1..51, with `max_iqp=N`
  beside it) programs `u32MinIQp`, the I-frame QP floor — **the one
  direct IDR SIZE bound star6e honours.** Raising it shrinks IDRs steeply
  while P frames are unchanged; the `SetRcParam` write fires no IDR and
  the very next IDR honours it. It exists for the demote IDR at the bottom
  rung, which otherwise costs tens of ms of air at mcs0. Cost: one soft
  keyframe per transition, refined by the following P frames. Bench
  records: `docs/findings/2026-09-06-iqp-cap.md`,
  `docs/findings/2026-08-29-airtime-model-history.md`.
- **`venc.superframe_p_pct`** (config, default **200**, 0=off; also volatile via `:8301 POST /venc/set?superframe_p_pct=N`,
  100..1000) programs `MI_VENC_SetSuperFrameCfg` REENCODE with a
  **P-frame** bit threshold of N % of the rung's per-frame budget
  (kbps×1024/(fps×8)), re-derived on every bitrate write; I stays
  unlimited unconditionally because an I threshold below the IDR size
  stalls the channel for good. **The RC re-plans well under the cap**, so
  this is a quality lever as much as a bound; it targets scene-cut P
  frames at 2–6× budget (`docs/findings/2026-09-03-handover-venc-overshoot.md`).
- **`u32MinQp` — no knob, do not rebuild.** It acts as a bit *ceiling*
  that collapses the rate past the scene's natural QP, and the quiet-scene
  QP-floor hypothesis it was added for was refuted
  (`docs/findings/2026-09-03-handover-venc-overshoot.md`). The firmware's
  MinQp/MaxQp/MinIQp/MaxIQp stay visible in the `rc_readback t+10s:` line.
- **`u32MaxISize` / `u32MaxPSize` are DEAD on star6e** — SetRcParam
  accepts them, `SetRcPriority(FRAMEBITS_FIRST)` succeeds, output is
  bit-identical even at absurd caps (verified at 13× overshoot). The
  star6e.h comment promising hard ceilings describes maruko, not this
  chip. Do not rebuild that feature.
- **`I6_SYS_LINK_LOWLATENCY` on the VPE→VENC bind is REJECTED** —
  `MI_SYS_BindChnPort2` fails with `-1610014712` (0xa00a8008) and venc
  init dies (respawn loop, no video). It would have overlapped encode with
  sensor readout (~4-6 ms of the `enc` segment); on this SDK encode start
  stays gated on the last readout line. FRAMEBASE is the only accepted
  mode for this hop (comment at the bind site,
  `drone/venc/star6e_pipeline.c`): the kernel reports the VENC input's
  bind mask as `00000001`. `MI_SYS_EnableChnOutputPortLowLatency` on the
  VPE port is accepted but changes nothing (`LowLatencyIsrCnt` stays 0),
  and per-band strip channels (`MI_VENC_SetCrop`) run one after another on
  the one engine (`docs/findings/2026-11-12-venc-strips.md`).
- **GOP length is not a rate-control window.** A bitrate step emits its
  own keyframe and the rate control settles within a second whatever the
  GOP (`statTime` 1 s); the default is `venc.gop_s = 0`, no periodic
  refresh, and heals on demand (`docs/fec-nack.md`). Measured:
  `docs/findings/2026-10-17-long-gop-spike.md`,
  `docs/findings/2026-10-17-sdk-gop-ceiling.md`.
- **The sensor does not run at `venc.fps`, and the VPE→VENC bind must not
  try to make it.** The IMX415's frame period is a whole number of sensor
  lines: the driver answers `SetFps(60)` with VMAX 3375 at HMAX 365, which
  is 60.27 Hz, and in dim light the auto-exposure pins the shutter at the
  frame period and stretches VMAX to 3386 (60.08 Hz). A bind whose dst is
  60 engages the SDK's frame-rate control, which passes "at most dst per
  second" by its own clock (effective ceiling ~59.95) and drops one frame
  per beat period — every 3.6 s at 60.27 Hz, every 10 s at 60.08 — booked
  as VPE chn `DropCnt` / out-port `FailCnt`. The wire closes seamlessly
  over the hole (no `frame_id` gap, no FEC counter); only the pts step
  shows it, and the player repeats a frame. Two things fix it, both in
  `drone/venc/sensor_cal.[ch]`:
  1. **Full rate binds src:src** (`sensor_cal_bind_dst_fps`): a request at
     or above the sensor's set rate binds VPE→VENC (and VPE→recorder) at
     the mode's rate on both sides, so no limiter sits in the path. Only a
     request below it — the low-power 30 fps — keeps dst = request and
     decimates. RC `fpsNum` and GOP stay at the requested fps.
  2. **The boot-time trim** (`SensorCal`, armed on the encoder thread
     right after the cold-boot fps re-kick): measures the real rate from
     the encoded frames' pts over 1 s windows (median step), and
     re-requests the sensor in milli-fps (the driver accepts
     `[min*1000, max*1000]`) until the real rate sits in
     `[fps − 0.300, fps − 0.004·k]` Hz, under the configured rate and
     inside the phase lock's steering reach (`docs/phase-lock.md`), which
     does the last fraction of a Hz. One VMAX line is fps² / line rate:
     ~0.018 Hz at 60 on the binned modes (~202.5k lines/s), ~0.032 Hz on
     native 2944x1656 (HMAX 652), ~0.074 Hz at 100 on native 2272x1278
     (HMAX 548); the band spans several lines on every mode, since a band
     narrower than a line can be straddled forever. Each request aims
     0.040·k Hz under the rate, inside the band, so the driver's rounding
     to a whole line lands the first request in it; k = (fps/60)² above
     60 fps (the same number of lines), 1 below. Locks after one request
     (`[sensor] cal:` lines, `snr_mhz=` on the stats line, `sensor_mhz` on
     `GET /venc`); steering waits for the lock, so a fast trim is a fast
     start for the phase lock after every boot and pipeline rebuild.
     The request never exceeds the sensor mode's ceiling (maxFps × 1000,
     which the driver refuses above); a mode whose fastest line sits under
     the band (1728x816@120 tops out at 119.660 Hz) locks at that ceiling
     (`locked at the mode's ceiling`). After 8 rounds without convergence
     it falls back to the request that measured fastest under the
     configured rate, and to the integer boot request only when none did:
     the native modes' integer request runs ~0.5 Hz fast, past the GS's
     rate-match gate and the steer's reach. A driver that refuses
     milli-fps keeps its last accepted request and stops. It only
     measures a full-rate stream: while the bind decimates (a drone that
     boots disarmed into low-power 30 fps) it holds, and resumes with a
     fresh window once the fps verb returns to full rate, so that drone
     locks in the first ~13 s after arming. With the phase lock off, what
     remains is the beat between the trimmed sensor and the GS panel:
     one panel repeat per ~25 s at 0.04 Hz under a 60.000 Hz panel. Bench
     record of the original trim:
     `docs/findings/2026-10-14-sensor-rate-trim.md`.
- **Sensor mode and the shutter cap follow `venc.fps` and `venc.binning`.**
  The pipeline asks the driver for the mode `camera_mode_for` names
  (`drone/venc/camera_modes.c`): binned, 1920x1080@90 (2x2 binned, full
  view) up to 90 fps, 1728x972@100 up to 100, 1728x816@120 above; native
  (`venc.binning = false`), 2944x1656@60 up to 60 fps, 2272x1278@100 up to
  100, nothing above. It finds that mode in the driver's list by size and
  ceiling and fails boot if the driver lacks it. The VPE only scales
  that mode down, so the loader requires `venc.size` to keep the mode's
  aspect ratio and fit inside it; modes, views and size rules are in
  `docs/camera-modes.md`. The AE shutter ceiling (`sensor_cal_shutter_cap_us`) is the whole frame
  period up to 90 fps and 90 % of it above: in a dim scene the sensor's
  frame is the shutter plus ~22 lines, which at a full 10 ms cap holds
  a 100 fps mode at 98.94 Hz whatever is requested, out of the trim's and
  the phase lock's reach. Bench record: `docs/findings/2026-10-19-100fps.md`.

## 4. Measuring it — rigs and gotchas

- **Drone side** (encoder cadence): poll `write_idx` on
  `/dev/shm/mabur_f` (static armv7 sniffer; recipe = 8-byte-aligned
  slot stride `(4+slot_data_size+7)&~7`, header 192 B). Lines:
  `mono_us pts len flags nal0`. ⚠ Under SVC-T + intra refresh the
  periodic refresh AUs are VPS-led AUs whose slice NAL is not IDR type
  19/20, so the ring meta IDR flag misses them — count IDRs **GS-side** (`nal0==32`), and don't trust
  drone-side class buckets.
- **GS side** (the truth for jitter): poll the AU ring
  `/dev/shm/mabur-au` (ausniff layout), per-AU
  `t_us pts sid fid len flags nal0`. Jitter EMA formula matches the
  player: `ema += (|iv − prev_iv| − ema)/16`. Per-class completion
  offset: min-normalized `(t_us − pts) & 0xFFFFFFFF`.
- **Decomposition trick**: predict intervals purely from sizes
  (`16.7 ms + 0.85 µs/B × Δlen`) and compare EMAs — whatever the size
  model explains is encoder/policy-fixable; the residual is the floor.
- **Loss injection**: build maburgs with `-DMABUR_LOSS_SIM=ON`
  (bench-only; prod builds contain zero rig code). ⚠ The control
  socket's default port 8302 collides with the GS's secondary sideport
  fan-out — pass another port. ⚠ The ON build for the GS must be
  cross-compiled arm64; a naive host cmake of the ON config yields an
  x86 binary that will not run on the GS.

## 5. Where the model could go next

- **Below the floor**: headroom. At 2× the air-rate margin the
  serialization slope halves; that's a ladder policy question
  (utilization target per rung), not an encoder or FEC change.
- **Differentiated protection** costs jitter: §1 prices any per-class air
  difference (Δair × 0.85 µs/B, ×2 in the EMA), so a rung that wants a
  larger base/enh gap pays for it knowingly.
- A 90 fps canary layer (60 fps guaranteed + 30 fps disposable) was
  explored and parked on a 60 Hz display; the reasoning and the
  conditions for revisiting it are in
  `docs/findings/2026-08-29-airtime-model-history.md`.

## 6. Probe stream air share

The always-on probe stream (`docs/link-adaptation.md` "Probe stream")
adds one packet of the largest video size (1405 B) after **every**
video AU that went on air, base or enh — 60 bodies/s at 60 fps — at the
MCS of rung `current + link.probe.rung_offset`, capped at the top rung
(`drone/src/probe_source.h`, `LadderController::probe_rung()`).
Its air share is 60 × the serialization of 1405 B at that MCS (lower MCS
serializes a fixed byte count more slowly). It is NOT budgeted by
`run_bitrate_policy` or the RcAgent airtime estimator — the probe
changes MCS only, never bitrate, so it costs zero encoder writes and zero
IDRs. At the top of the ladder (no probe commanded, `probe_rung() == -1`)
the cost is zero.

## 7. Per-MCS capacity and per-rung A-MPDU

- **`run_bitrate_policy` and the air clock price off `delivered_mbps` =
  nominal × `air_clock.efficiency_<bw>[mcs]`** (`drone/src/air_rate.h`),
  never the nominal rate alone. The config is one 8-entry per-MCS table
  per width (`docs/bw40.md`); absent = all ones = nominal.
  `encoder.airtime_budget` is a share of real air time: the formula (§1)
  counts the packet headers, the per-packet cost, the repair rounding and
  the probe, so the default 0.70 is the same share at every rung and frame
  rate. MSP and the GS uplink are outside it. The gap between a bench table
  (no GS uplink) and the flight-fitted value is the RCF/telemetry slot
  share; it is not in the table.
- **Small frames leave less bitrate.** The per-frame costs (a repair count
  rounded up, a probe, a header on every packet) weigh more as frames get
  smaller, so the same share holds less video at a low rung and at a high
  frame rate. At 20 MHz with overheads 0.5 / 0.25 and the default tables the
  formula gives about 18600 kbps at MCS 5 and 2500 / 2250 / 2050 kbps at
  MCS 0 for 60 / 90 / 120 fps. Bytes × (1 + overhead) alone would put
  2800 kbps on MCS 0 at every frame rate, which is 78 / 83 / 89 % of the air.
- **The tables are measured per unit.** `maburcal`'s capacity sweep
  (`docs/calibration.md`) saturates the air at each (MCS, width) for 2 s
  with production-sized frames, the production power and the production
  aggregation mode, and writes `efficiency_<bw>[mcs]` = delivered air bits
  / (receive span × nominal): timed from the GS's first to last frame of
  the point, since the drone's TX queue keeps the air busy past the
  commanded dwell. A point the drone's own TX path limited (its sender
  rarely blocked on the device) is flagged `tx_bound` and keeps the
  existing value. A new table takes effect at the next `maburd` start.
  The default tables are the reference unit's bench numbers:
  `docs/findings/2026-09-17-bandwidth-sweep.md` measured 0.87 / 0.78 /
  0.71 / 0.76 / 0.76 / 0.76 / 0.78 / 0.76 of nominal at mcs0-7 with agg6
  and 0.93 / 0.88 / 0.84 / 0.80 with singles at mcs0-3 at 20 MHz (linkbench,
  prod geometry, three channels within 0.5 %), giving 20 MHz `[0.93, 0.88,
  0.84, 0.80, 0.76, 0.76, 0.78, 0.76]` (singles below mcs4, agg6 above)
  and 40 MHz `[0.77, 0.75, 0.75, 0.75, 0.74, 0.77, 0.76, 0.75]` with agg6.
- **The aggregation mode is per rung and per width**: `ampdu.min_mcs_20`
  (bundle 4) / `ampdu.min_mcs_40` (bundle 2) — singles below the floor,
  the configured aggregate at and above (`drone/src/ampdu_policy.h`,
  switched live by `RealActuator::apply_op`). The bundle ladder is six
  20 MHz rungs, mcs0-5, so mcs0-3 fly singles and mcs4/5 aggregate. Do not
  read a fixed A-MPDU cost into the model.
