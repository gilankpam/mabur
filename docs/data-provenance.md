# Data provenance — date every recording

Several link-wide behaviours and metric scales changed on known dates.
Recordings that span one of these are not the same experiment and must
not be pooled. Nothing in the sideport reports most of them, so the only
reliable method is to date the recording against this page.

Every format marker (`ctllog N`, `scanlog N`, `aulog N`, `probelog N`,
`feclog N`, `latlog N`, `framelog N`, `reglog N`, `callog N`) and every
removed sideport key is
recorded here with its date, so a recording on the DVR can be read with
the meaning it was written under.

## Quick index

Chronological; each line names the section below that carries the detail.

- 2026-08-04 — `classes.*.snr` / `drone.uplink.snr_*` half-dB → dB scale break.
- 2026-08-05 → 2026-09-23 — carrier sense OFF on both daemons.
- 2026-08-10 — `classes.*.evm*` added; EVM is op-point-dependent.
- 2026-08-12 — TX power constant; sideport key removals start (see
  "Removed sideport keys").
- 2026-08-15 — RF labels pooled, fade deltas unsuppressed
  (`docs/link-adaptation.md`); `link.attrib.on` removed.
- 2026-08-26 — DVR filenames carry no date.
- 2026-08-29 — UEP overhead flatten; later the same day overhead goes
  literal and streams collapse 4 → 2 (RC_VERSION 4).
- 2026-08-30 — overhead splits into base/enh pairs, `ctllog 8` (RC_VERSION 5).
- 2026-08-31 — SlotHdr v2 / `# aulog 2`; aucadence completion clock →
  ring `t_complete_us`; `air` segment basis fix; vsync servo moves the
  `reg`/`dsp` split (sum still comparable); `dq` → true TxQueue wait.
- 2026-09-02 — post-FEC residual re-based to symbol abandonment, `ctllog 9`;
  OSD LAT headlines become absolute.
- 2026-09-03 — per-card `loss_pct` phantom fixed; `drone.enc.qp` re-pointed
  then deleted, `roi_qp`/`congestion_shed` added.
- 2026-09-04 — `link.pre_fec_loss` added; `venc.resilience` deleted; probe
  stream replaces the discrete s3 probe, `ctllog 10`, `probe_u`/`probe_n`
  become a continuous EWMA (RC_VERSION 6).
- 2026-09-05 — `probelog 2` adds the per-body `first_ms` arrival stamp (a
  `probelog 1` file's `t_ms` is the finalize tick and cannot be joined to
  the AU log for timing; `docs/findings/2026-09-05-probe-blanking-fix.md`); `u`/`u3`/util become arrival-booked, `ctllog 11`.
- 2026-09-06 — air clock: `# aulog 3`, SBI ver 2, SlotHdr v3; debug logs
  consolidate into one session directory, `au.log` clock WALL → MONOTONIC
  (`# aulog 4`, `# latlog 2`, both drop the `# sync` bridge); the
  (`essential`) OSD's LAT rows lose their segments, and with them the
  floor folded into `air+`.
- 2026-09-08 — per-card `crc_fail` live (structurally 0 before);
  `streams[].corrupt`/`salvaged`/`sub_fail` added.
- 2026-09-09 — `streams[].salvage_only` added.
- 2026-09-10 — walls measured by `maburcal`, not txagcbench (`callog 1`).
- 2026-09-13 — relative walls (`callog 3`, `radio.*_wall_rel`).
- 2026-09-16 — probe per AU (~60/s, was enh-only ~30/s): probe.log density
  and probe air share double; `link.probe.streak_ms` → `streak_bodies`.
- 2026-09-20 — every recording opens with a low-power segment.
- 2026-09-21 — `drone.sys.load` → `drone.sys.cpu_pct`.
- 2026-09-23 — carrier sense ON again (RC_VERSION 10); `link.pre_fec_loss`
  guard 32 → 192 and pooled base + enh.
- 2026-09-24 — 40 MHz rungs: `ctllog 12` (`bw:` prefix), `scanlog 3`,
  `feclog 2` and `probelog 3` add a `bw` column after `mcs` (older rows are
  20 MHz), `air_clock.efficiency`/`ampdu.min_mcs` → `_20`/`_40`, required
  `link.ladder[].bw` (`docs/bw40.md`).
- 2026-09-25 — NHM airtime evidence: `scanlog 4`, sideport
  `cards[i].energy.busy_pct`/`.own_air_pct`
  ([`docs/inflight-channel-hop.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/inflight-channel-hop.md), `docs/findings/2026-09-25-nhm-airtime-spike.md`).
- 2026-09-28 → 2026-09-29 — raw DVR sync point: BASE AUs before, any
  VPS+SPS+PPS AU for a day, IRAP-only after.
- 2026-09-30 — telem diet: RC_VERSION 13, Telem 98 → 48 bytes, many
  `drone.*` keys removed.
- 2026-10-01 — link pairing: RC_VERSION 14, `vtx_id` gone, `link.key_fp`,
  `link.state = key_mismatch`, `drone.auth_reject`.
- 2026-10-02 — relay cards: `cards[i].kind`, null SNR on relays, TX selector
  on RSSI.
- 2026-10-03 — channel set replaces home + candidates: `scanlog 5`,
  `link.home` removed ([`docs/channel-select.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/channel-select.md)); 2026-10-04, same marker:
  H `boot_order` → `relocate`, M gains `link_found`, `scan.pick` latched.
- 2026-10-04 — pin is static: `hop.enable` deleted, no more `would_` rows.
- 2026-10-05 — CPE relay interference sweep/hop: `scanlog 6`, sideport
  `cards[i].relay.tx_scan_drop`/`.sweeps`, `hop.sweep_timeouts`
  ([`docs/cpe510-relay.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/cpe510-relay.md)).
- 2026-10-06 — software NACK: RC_VERSION 15, `T_NACK`, `feclog 3` (`rtx`
  column after `rec`; feclog 1/2 rows read as rtx 0), sideport `link.nack`
  and `drone.nack` (`docs/fec-nack.md`).
- 2026-10-10 — slices: `# aulog 5` (+4 salvage columns), sideport
  `link.video.slice_*`, FrameHdr byte 3 is `slice_rows` (was codec id
  0x01, never logged) (`docs/slices.md`); maburplay submits slice-salvaged
  AUs, so LAT / e2e tails during loss include frames skipped before; AU
  ring v4.
- 2026-10-11 — the `essential` (four-corner) GS OSD style is removed along
  with `osd.gs.style`: a burned DVR from before may show either layout
  (whichever the config picked), one from after shows only the compact bar.
  The same day the bar's text labels (`ch:`, `rssi:`, …) become icons and
  `res:1280x720` becomes `720p` — a display change only, at the same type
  size; the figures themselves are unchanged.
- 2026-10-15 — `# aulog 6`: three GS stamp columns, `t_last t_drain
  t_push` (19 columns); aulog ≤ 5 rows have none of them.
- 2026-10-15 — `frame.log` appears as `# framelog 1`; the same day
  `# framelog 2` prints its `flags` column in hex (`0x80`) as `au.log`
  does. A `framelog 1` file carries the same byte in decimal (`128`); the
  columns are otherwise identical. `int(x, 0)` reads both.
- 2026-10-16 — `# framelog 3` appends `t_commit pbits` (22 columns): when
  the frame's atomic commit returned and the presenter's commit bits.
  Rows of `framelog ≤ 2` end at `exact`. The same day `reg.log`
  (`# reglog 1`) appears beside it: the player's 1 Hz `regulator:` line,
  whose trailing `present= acq= req= ioctl=` fields are the present()
  stage split (the first build of the day printed `fd2h= addfb=` in
  their place, for the few minutes before the framebuffer cache).
- 2026-10-17 — demand refresh: `# aulog 7` (+vcl column), `feclog 4`
  (I/H rows), sideport `link.refresh` (docs/fec-nack.md "Demand refresh").
- 2026-10-21 — maburplay's release thread (docs/phase-lock.md "Threads"):
  `# reglog 3` appends `rlate= hand= rt= flushes= recstarts=` (reglog 2
  rows, with the phase-lock fields, end at `ioctl=`); `t_release`,
  `present=` and `present_jitter=` are the release thread's from here,
  the main loop's before. `display.rec_vsync_lead_ms` is removed: a burned-DVR recording
  from before ran the regulator's lead at 8 ms while recording (+3 ms on
  `dsp` and `e2e` against live view), one from after runs the one
  `vsync_lead_ms` throughout.
- 2026-10-22 — `# reglog 4` appends `burn_in= burn_enc= burn_drop=`; reglog
  3 rows end at `recstarts=`. Burned DVR files from this build record the
  frames the display flipped to, stamped on the panel's vblank grid
  thinned by `dvr.burned.every`, at `dvr.burned.size` (default the decoded
  size); `dvr.burned.fps_cap` is removed. A burned file's sample
  timestamps and durations therefore measure the display (holds are whole
  grid periods), no longer the link: before this build they were the
  drone's pts of decoded frames, capped by `fps_cap`.
- 2026-10-31 — calibration over MAVLink: RC_VERSION 18 (`T_CAL_CMD`/
  `T_CAL_RESULT` deleted), `callog 4`/`5` (per-width walls and capacity;
  5 times capacity over the receive span),
  `scanlog 7` (`H` reason), the single wall table → one per width, sideport
  `link.cal` (`docs/calibration.md`).
- 2026-10-31 — GS live config (`set`/`get` on 8402): `ctllog 13` — a
  `ctl.log` can carry a second `ctllog 13 <header_info>` line mid-file at a
  live ladder swap, and its rows index the most recent header; `E` reasons
  `ladder_swap` and `unpin`; sideport `scan.pinned` (the live pin).
- 2026-11-03 — HT40 pair dwell: `scanlog 8` — at `radio.width` 40 the boot
  scan writes one `D` row per pair per round; `scanlog ≤ 7` files have
  two, one per half, at bw 20. No column change.
- 2026-11-03 — hop detection is NHM occupancy only: `interfered` needs
  `occupied` + `blocked`; loss/foreign/FA windows read `unknown`;
  `radio.scan.blocked_pct` 50 → 30, `hop.verdict.occupied_windows` 7 → 5.
  Verdict histograms and blocked/occupied tallies are not comparable across
  the break (same marker, `scanlog 8`).
- 2026-11-04 — hop verdict evidence terms retired: `scanlog 9` drops the
  `fading`/`contended`/`raised` evidence bits (0x04/0x08/0x10, now
  unassigned) and the V line's per-card `drssi` field (10-field card
  blocks become 9-field); `hop.verdict.fading_drop_db`/`foreign_pps`/
  `fa_pps` are removed config keys.
- 2026-11-04 — the detect route: evidence bit 0x04 is `detected` from
  `scanlog 9` on (same marker); `interfered` gains a second route below
  `blocked_pct`. Verdict histograms are not comparable across the change.
- 2026-11-04 — every pick moves on busy %: `radio.scan.pick_margin` (the
  frame-score margin) is a removed config key; the boot pick (20 and
  40 MHz) and the calibration pick leave the current channel only for a
  better tier, a busy reading where it has none, or a `pick_margin_pct`
  busy-% lead. At 20 MHz `ChannelRanker::ranked` sorts the unblocked tier
  by busy % before frame score (it did so only for the blocked tier
  before), and the calibration pick ranks its best candidate the same way,
  so a `K` record's picked channel is not comparable across the change
  (same marker, `scanlog 9`). The `K` rows themselves are unchanged: same
  fields, written in config order.
- 2026-11-04 — the verdict's loss is the worse video layer: the `V` line's
  `link_loss_pct` was the base layer's pre-FEC loss and is now the larger
  of the base and enhancement layers' (`hop_verdict_link_loss`), so it and
  the `impaired` bit read higher under a jam that hurts the enhancement
  layer first; not comparable across the change (same marker, `scanlog 9`).
- 2026-11-04 — `radio.width` is removed from the GS config: the receiver
  width is derived from `[link]` instead (`derived_width`). New sideport
  key `link.width` (the live derived width, 20 or 40); a recording from
  before this date has no `link.width` key. From this build on, a
  `scanlog 8`/`9` boot scan dwells once per pair when the derived width
  is 40 (an all-20 ladder, the bundle default, dwells per member at bw 20),
  and a live width flip changes the `D` rows' `bw` mid-file.
- 2026-11-04 — `own_air` (`V` rows) / `energy.own_air_pct` become
  delivery-scaled; no marker change.
- 2026-11-05 — the GS's own NACK/MAV leave the per-card seq walk: before
  it, one card's `loss_pct` could read `null` and its `own_air` 0 for up
  to ~1.2 s after a NACK while it decoded normally; no marker change.
- 2026-11-08 — refresh sync (docs/phase-lock.md "Display actuator: refresh
  sync"): `# reglog 5` appends `lact=<sensor|nudge|follow>` after `lctr=`.
  Under `lact=sensor` `loff`/`lctr` are mfps as before; under `nudge`/
  `follow` they are display lines (the frame-length register's and the
  grid's), and the drone's sensor runs on its trim (RCF `snr_off` 0).
  Reglog ≤ 4 rows carry no `lact=` and are all the sensor steer.
- 2026-11-15 — the drone's carrier sense is the config key `radio.cca`
  (default on); a recording does not carry its state (see "2026-09-23 —
  carrier sense back ON").
- 2026-11-22 — the frozen handshake: RC_VERSION 19. DISC was 27 bytes
  (`RC|ver|2|flags 0x04|u32 vrx_nonce|op_channel|op_width|table_ver|init_profile|u16 cap_bits|u16 seq|tag|crc`),
  is 20 (`RC|ver|2|u32 vrx_nonce|u16 seq|tag|crc`). DISC_ACK was 22
  bytes, untagged
  (`RC|ver|3|flags 0x04|u32 vrx_nonce|u32 vtx_nonce|u16 chip_caps|agreed_channel|agreed_width|flags|u16 seq|crc`),
  is 26 and tagged (`RC|ver|3|u32 vrx_nonce|u32 vtx_nonce|flags|channel|u16 seq|tag|crc`).
  Drone → GS MAVLink is type 9 (`T_MAV_UP`), tagged; before it, type 8
  untagged. Telem 54 → 57 bytes: `chip_caps` and `width` appended. Layouts
  from here on: `docs/link-pairing.md` "Frozen handshake".
- 2026-11-27 — the drone measures its own TX walls: RC_VERSION 20,
  `callog 6`, `/etc/mabur.walls`, the per-width wall config keys removed
  (see "2026-11-27 — drone self-calibration of TX walls").
- 2026-11-28 — walls from two probes and a PA fit: `maburwalls 2`, the
  wall floor is a predicted point, `floor too high` no longer produced
  (see "2026-11-28 — walls from two probes: maburwalls 2").
- 2026-12-29 — one FEC block per packet, RC_VERSION 21: block and symbol
  counts drop 4x, sideport `salvaged` / `salvage_only` removed (see
  "2026-12-29 — one block per packet: RC_VERSION 21").

## 2026-09-23 — `link.pre_fec_loss` scale break, twice

The ArrivalTracker
guard behind `link.pre_fec_loss` (and the OSD LOSS row, `ctl.pre_fec_loss`,
`streams[*].arr_late`) moved from a compile-time 32 to the new
`link.arrival_guard_syms` key, default 192; and the link-level key now
pools base + enh where it was base-only before (`ctl.pre_fec_loss` is
still base-only). Recordings before this date
carry ~1 % of "loss" that was late arrival from the drone's USB TX pool
reordering, not air loss ([`docs/observability.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/observability.md) "pre-FEC loss is late,
not lost"); after it the same channel reads ~0.02 %. Compare
`streams[*].recovered` per second across the break, never
`pre_fec_loss`.

## 2026-09-23 — carrier sense back ON

Carrier sense is ON on both daemons from 2026-09-23 (`RC_VERSION`
10, `docs/findings/2026-09-23-cca-on.md`): both bring-up lines read
`requested ON`, and `Telem`/the sideport carry the drone's own RX-side
channel view (`drone.radio.rx`, per telemetry period) so a recording
says what the drone deferred to. Recordings from the OFF era below
are the blind-injection era; the GS-send self-collision they carry
(~1.5 lost drone PPDUs/s on both cards, visible as `streams[*].recovered`
and fec.log episodes) does not exist after it.

From 2026-11-15 the drone's side is the config key `radio.cca` (default
`true`); the GS's stays on. Neither the sideport nor Telem reports the
key, so a recording flown with `radio.cca = false` is told apart only by
the drone's bring-up line below or by its config file: note it with the
recording.

## 2026-08-05 → 2026-09-23 — carrier sense OFF

`maburd` and
`maburgs` both set `dev_cfg.tuning.disable_cca = true` at bring-up, so the
radios injected without the MAC CCA/EDCCA gate — no deferral to co-channel
802.11. In a congested environment a recording from this window and one
from either side of it are not the same experiment (the drone's injection
rate under interference differs); on a clean channel the gate never trips
and they stay comparable. Rationale and measurements:
`docs/findings/2026-09-23-cca-on.md` and the gitignored spec
`docs/superpowers/specs/2026-08-05-cca-disable-design.md`. Nothing in the
sideport of that era reports the CCA state — date the recording.

To confirm the state on a running device, grep the daemon log for
`carrier sense`: both daemons print a one-line bring-up record
(`maburd radio: MAC carrier sense (CCA+EDCCA) requested …` /
`maburgs radio card N: …`, once per card bring-up — a recovered front-end
reprints it, so more than one line per card on a multi-card GS is
expected). devourer's own carrier-sense line is info-level and so is
compiled out of the cross-builds' `DEVOURER_LOG_MAX_LEVEL=WARN` — its
absence means nothing. Both lines record the state mabur *requested*, not
a register readback.

## 2026-08-12 — TX power constant

There is no runtime power
control anywhere in mabur: no GS-commanded offset, no thermal derate, no
per-profile offset. Under `radio.power_mode = "offset"` `maburd` programs
the wall-equalized per-rate diff table and zeroes the global offset at
bring-up; each rate `r` sits at effective TXAGC index `anchor(channel) +
wall[r] − round(wall_margin_db * 4)`, `wall` from the walls the drone
measured for the link's channel at the live rung's width (`/etc/mabur.walls`,
from 2026-11-27; before that a config table per width from 2026-10-31, and
one table for every width before 2026-10-31). Note the
`* 4`: the chip's index step is 0.25 dB, so `wall_margin_db` is a dB
figure converted to index steps, and a 1 dB margin is 4 steps
(`make_power_plan()` in `drone/src/power_plan.h`). The only later power
calls re-apply that same plan or belong to calibration: `ReApplyTxPower()`
after every retune (2026-09-14, so the diffs sit on the new channel's
anchor) and `maburcal`'s sweep, index override and live apply
(`docs/calibration.md`). The config keys
`radio.thermal_max_delta`,
`radio.min_offset_qdb`, `radio.power_offset_qdb` and
`link.static_offset_qdb` were REMOVED and now FAIL BOOT, as does
`radio.power_mode: "override"` (it had become identical to `"none"`).
Also REMOVED: `radio.rate_walls_idx`, `radio.legacy_wall_idx`,
`radio.base_ref_idx` (2026-09-13, replaced by a relative wall table and
`legacy_wall_rel`), the single wall table (2026-10-31, replaced by one per
width) and those per-width tables (2026-11-27, see "2026-11-27 — drone
self-calibration of TX walls").
Sideport keys `link.op.offset_qdb`, `drone.applied.offset_qdb` and
`drone.applied.derate_qdb` are gone. The PA thermal reading left the
sideport with the 2026-09-30 telem diet (`drone.sys.thermal_delta`); it
survives only as `thermal_delta=` on maburd's own stderr `stats:` line.
Nothing acts on it — acting on it is a human decision (most likely an
airframe cooling fix, not a power one). Until 2026-09-10 the walls were
measured by `bench/txagcbench` (driving `SetTxPowerOffsetQdb` directly);
see the next section. Date any recording against this line, the same way
the 2026-08-04 SNR scale break is dated.

## 2026-09-10 — walls measured by `maburcal`, not txagcbench

`bench/txagcbench/` was deleted that day. The kit that replaced it
(`docs/calibration.md`)
sweeps from inside the running daemons rather than from a bench harness:
the drone's own `CalSweep` parks each TXAGC index through the same
`SetTxPowerIndexOverride` path production uses, and the GS tallies
delivery. Two consequences for comparing runs. A wall measured before
this date came from a standalone TX/RX pair with no daemon MAC config
(carrier sense ON); one measured after
comes from the flying pair with the GS silent while each sweep phase airs.
And a post-2026-09-10 run leaves its own raw record, `cal.log` (in the
debug-log session directory, or `<debug_log.dir>/cal/` when debug logging
is off): `callog 1`/`2` (absolute walls, anchor on
the R line) through 2026-09-13, `callog 3` (relative walls, `-128` =
undetermined, one width, flags off) until 2026-10-31, `callog 4`
(per-width walls and capacity, below) and then `callog 5` (capacity
timed over the receive span) after; `maburcal report` reads every one —
where a txagcbench run left a CSV the deleted Python analyzer read.

## 2026-08-26 — DVR filenames carry no date

`maburplay` writes
`record-NNNN.mp4` (index one past the highest already on the card), where it
used to write `record_%Y-%m-%d_%H-%M-%S.mp4` with a `-1`/`-2` suffix for
collisions inside the same second. The date came from the GS RTC, which is
wrong at boot, so it never dated anything reliably — but it did sort, and
files written before this date still sort chronologically among themselves
while the new ones sort by index. A card holds both: the two families never
collide (the scan ignores `record_`-prefixed names) and old files keep their
names, so pair an old recording with its jsonl/ctl neighbours by mtime, not
by the stem. Same reasoning as `ctl-NNNN` and `flight-NNNN`, which were
index-first all along — both names retired by the 2026-09-06 consolidation,
whose own `NNNN` session-directory index is index-first for the same
reason.

## Removed sideport keys

Schema/design references (local, gitignored):
`docs/superpowers/specs/2026-07-25-gs-stats-sideport-design.md` and
`docs/superpowers/specs/2026-07-26-drone-telemetry-design.md`. The schema
is NOT additive-only — per the compatibility policy in CLAUDE.md, keys get
removed and re-typed under `v: 1` without bumping `v`, and the rule is to
update [`tools/maburtop.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/maburtop.py) and [`tools/flightreport.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/flightreport.py) in the same commit.
Removed keys are absent, not null. Keep appending to this list — not to
protect consumers, but because a recording made before a removal still
carries the key and `flightreport.py` still reads old recordings. The
sideport config lives in `/etc/maburgs.toml` under `[stats]` (enabled in
the shipped bundle).

- **2026-08-12** — `link.op.offset_qdb`, `drone.applied.offset_qdb`,
  `drone.applied.derate_qdb` (TX power constant, above).
- **2026-08-15** — `link.attrib.on` (pooled-RF note in
  `docs/findings/2026-08-14-ladder-attribution-fade-wave.md`).
- **2026-08-29** — `drone.applied.overhead` (singular) →
  `drone.applied.overhead_base`/`drone.applied.overhead_enh`, and
  `link.streams` shrank from 4 entries to 2 (overhead scale break below).
- **2026-08-30** — `link.op.overhead` → `link.op.overhead_base`/
  `link.op.overhead_enh`, `link.ctl.rung.ov` → `link.ctl.rung.ov_base`/
  `link.ctl.rung.ov_enh`, `link.ctl.ladder[].ov` →
  `link.ctl.ladder[].ov_base`/`link.ctl.ladder[].ov_enh`, `link.rungs[].ov`
  → `link.rungs[].ov_base`/`link.rungs[].ov_enh` (base/enh pairs scale
  break below).
- **2026-08-30** — `link.deadline_ms` (the
  `fec.decode_deadline_ms` row-expiry knob it mirrored was deleted after
  the wall-2 bench measurement,
  `docs/findings/2026-08-30-wall2-deadline.md` addendum — the video
  decoders rely on the seq horizon alone; MSP's SwDecoder keeps its
  own 2 s expiry).
- **2026-09-02** — `link.attrib.suppressed` (deleted with the
  packet-level delivery window it was defined against — it counted windows
  where the total and attributed packet views disagreed, a question the
  symbol-based measure cannot ask; residual scale break below).
- **2026-09-04** — `link.ctl.last_probe` (the discrete probe-attempt
  snapshot — there is no discrete attempt any more, its live state is
  `link.probe`), `counters.probes_started`/`probes_ok`/`probe_fails`/
  `probe_aborts` (replaced by `counters.promotes_probed`/`probe_holds`),
  `classes.s2`/`classes.s3` (always empty since the 2026-08-29 UEP
  flatten; `classes.probe` added) — probe stream section below.
- **2026-09-21** — `drone.sys.load` (was `/proc/loadavg[0]`, which on the
  SigmaStar image counts the SDK's parked D-state workers and read a flat
  ~13 whether idle or pegged — never a CPU signal in any recording;
  replaced by `drone.sys.cpu_pct`, the busy percent of the telemetry tick
  from a `/proc/stat` delta, `null` on the first tick after a maburd
  start).
- **2026-09-30** — the telem diet (RC_VERSION 13, section below):
  `drone.gen`, `drone.radio_rx_ok`, `drone.probing`, `drone.air_shed`,
  `drone.air_backlog_max_ms`, `drone.air_shed_drops`, `drone.channel`,
  `drone.hop_epoch`, `drone.applied` (the whole block),
  `drone.enc.fps`/`mbps`/`roi_qp`/`ring_drops`/
  `idr_disagree`/`enhance_disagree`/`vanished_base`/`vanished_enh`/
  `self_idr_refused`/`venc_full_drops`/`venc_ring_fill_pct`/`idr_gs`,
  `drone.txq.depth`/`cap`, `drone.radio.sent_pps`/`drops`,
  `drone.sys.thermal_delta`.
- **2026-10-01** — `link.vtx_id` (link pairing, section below).
- **2026-10-03** — `link.home` (the channel set, section below).
- **2026-10-04** — `hop.enable` (pin is static, section below).
- **2026-12-29** — `link.streams[].salvaged`, `link.streams[].salvage_only`
  (nothing is taken out of a damaged packet any more, section below).
- **2027-01-02** — `link.ctl.counters.demotes_fade` (the ladder no longer
  steps on an RSSI + SNR drop, section below).

## 2026-08-04 — SNR scale break: `classes.*.snr` is dB, was half-dB

The
sideport had been exporting devourer's raw half-dB SNR under a key
documented as dB, so every `classes.*.snr` (and the `snr_min`/`snr_max`
derived from it) in any recording made BEFORE that date reads exactly
2× the real figure. Recordings that span the change are not numerically
comparable and must not be pooled — a "9 dB improvement" across it is an
artifact. `flightreport.py` warns on the old scale — but that warning is a
BACKSTOP, not a detector: it fires only at `max(snr) > 60`, where the old
scale exceeds anything a real link produces. A normal 10–25 dB link reads
20–50 on the old scale and never trips it, and no threshold can do better,
because a pre-fix 48 (24 dB) and a post-fix 48 (an ordinary strong bench
link) are the same number with nothing in the schema to tell them apart.
**Silence from that warning means "not obviously old", never "confirmed
dB".** Date the recording instead — anything before 2026-08-04 is half-dB.
This is recorded here because it is the only committed, discoverable place:
the schema doc lives under gitignored `docs/superpowers/`.

`drone.uplink.snr_a`/`snr_b` had the SAME bug and were fixed the same day —
the drone's own receiver reads the uplink through the same devourer
`RxAtrib.snr`, and `telemetry.cpp` forwards it raw. Both are corrected at
the exporter, not at the source: the uplink's wire field is an `int8_t` the
drone `lround()`s, so halving before that rounding would quantize to whole
dB and lose half the resolution. Everything above about pre-2026-08-04
recordings applies to `drone.uplink.snr_*` too, and `flightreport.py` warns
on both with the same backstop threshold and the same caveat.

`classes.*.evm[_a|_b]` (added 2026-08-10) never had the bug: it is dB from
day one (devourer raw is the same half-dB family, halved at the exporter).
⚠ Raw EVM is op-point-dependent — the same clean bench link legitimately
reads −16 dB at mcs0 and −30 dB at mcs7, because per-MCS TX power moves the
PA between compression and linear regimes. Never compare EVM across rungs
or threshold it globally; use deviation from the same rung's baseline. The
sweep that established this (and the interpretation: walls stay
delivery-defined; EVM's job is per-rung baselines + live PA-compression
watchdog) is `docs/findings/2026-08-10-evm-sweep.md`.

## 2026-08-29 — UEP overhead flatten

`kUepRefOverhead`
changed {1.00, 0.75, 0.50, 0.25} → {1.00, 0.50, 0.50, 0.50}. Sideport
`streams[].ov` values and the ladder's utilization/`u` readings are on a
new scale from this date; per-stream ov in recordings before/after the
flag day is not comparable. Ladder thresholds (down_util etc.) were NOT
retuned. Same day: drone venc.resilience ltr:1 → rally (frame sizes
equalize; base/enh size split in older recordings is a preset artifact,
not a regression). Later the same day, s0 joined the flat ladder too
({0.50, 0.50, 0.50, 0.50}) — sideport s0 `ov` values change scale again.
See `docs/superpowers/specs/2026-08-29-uep-flatten-rally-design.md`.

## 2026-08-29 — overhead goes literal, streams collapse 4→2 (RC_VERSION 4)

Bench record: `docs/findings/2026-08-29-airtime-balance-spike.md`.
LATER THE SAME DAY as the flatten
above, the wire's `fec_overhead` field changed meaning from a per-layer
`uep_layer_overhead`-scaled fraction to the LITERAL FEC command overhead
(`repair/data`) — old cmd × 2 = new actual. Every overhead-shaped value
in a recording from before this date is cmd-scale: **HALF the actual air
overhead a post-break recording of the same nominal number would carry.**
That covers `link.op.overhead`, `link.ctl.rung.ov`,
`link.ctl.ladder[].ov`, `link.streams[].ov`, `link.rungs[].ov` and the old
singular `drone.applied.overhead` (see the removal note above). The video
link collapsed from 4 UEP streams to 2 in the same change (BASE sid0 +
ENH sid1, `docs/link-adaptation.md`), so **a 4-entry `link.streams` array
is the shape signature of a pre-break recording** — `flightreport.py`
detects it (`streams` length) and LABELS the overhead values "cmd-scale
(x0.5 air)" rather than converting them, per the provenance policy in
CLAUDE.md: recordings outlive the code that wrote them, so a historical
number is read as what it was, never silently rescaled to match today's
meaning. A 2-entry array is post-break and needs no label.

⚠ The ×2 rescale is not the only wrinkle: the old ladder's config
overhead values were ALSO coarser than they looked. mcs6/mcs7 used to
read 0.15/0.10 — two visibly different numbers — but both collapsed to
the *same* repair-symbol count on the FEC's quantization grid, so their
actual on-air overhead was identically ~0.125 in every pre-break
recording (**0.10 ≡ 0.15 ≡ 0.125 on air**). The 2026-08-29 config bump
that doubled the nominal values (0.15→0.3, 0.10→0.2 — see
[`gs/bundle/maburgs.default.toml`](https://github.com/gilankpam/mabur-ground/blob/master/gs/bundle/maburgs.default.toml)) was not "just x2": it also resolved
that collision, so mcs6 and mcs7 now carry genuinely different overhead.
Do not back-compute a pre-break "real" overhead by simply halving a
post-break number for mcs6/mcs7 specifically — the halved figure lands
on the wrong side of the quantization collision. Every other rung is a
clean ×0.5.

## 2026-08-30 — overhead splits into base/enh pairs; ctllog 8

Bench record: `docs/findings/2026-08-30-same-rate-uep.md`. Every overhead-shaped sideport key
that used to carry ONE value per rung/op now carries a base/enh PAIR,
mirroring the RCF wire and per-rung config split landed the same day
(RC_VERSION 5, [`gs/src/op_point.h`](https://github.com/gilankpam/mabur-ground/blob/master/gs/src/op_point.h), `Rung::overhead_base/overhead_enh`):
`link.op.overhead` → `link.op.overhead_base`/`link.op.overhead_enh`;
`link.ctl.rung.ov` → `link.ctl.rung.ov_base`/`link.ctl.rung.ov_enh`;
`link.ctl.ladder[].ov` → `link.ctl.ladder[].ov_base`/
`link.ctl.ladder[].ov_enh`; `link.rungs[].ov` → `link.rungs[].ov_base`/
`link.rungs[].ov_enh`. A recording from before this date has ONE `ov`/
`overhead` number per rung where a post-break one has two — that is the
shape signature, the same detection idiom as the 2026-08-29 4→2 streams
collapse above. `link.streams[].ov` keeps its key (not renamed) — sid0
already read `overhead_base`-equivalent and sid1 `overhead_enh`-
equivalent before this date whenever telemetry was live, so only its
pre-telemetry fallback value changed (sid1 now falls back to
`overhead_enh` instead of `overhead_base`; a divergent enh rung was
silently masked as the base value until telemetry arrived, on any
recording from before this date with a gap at session start).

The maburgs ctl log's header line bumped `ctllog 7` → `ctllog 8` the
same day ([`gs/src/ctl_log.h`](https://github.com/gilankpam/mabur-ground/blob/master/gs/src/ctl_log.h)): a HEADER-ONLY change — no S/E/P/N/R
per-tick line carries an overhead field at all, so nothing about a
recording's per-tick rows moved. Only the header's `ladder=` token
changed shape, from `<mcs>/<ov>,...` (one value per rung, ×100) to
`<mcs>/<ovb>:<ove>,...` (a base/enh pair, both ×100). `flightreport.py`
reads ctllog v1–v8: a pre-v8 log's single per-rung value is read as both
base and enh (that rung had no split to lose), and the tool prints a
NOTE on any log older than v8 saying so.

## 2026-08-31 — aucadence completion clock: read-time → ring `t_complete_us`

Offsets recorded before this date fold in reader poll
latency (~0–0.5 ms one-sided). Context:
`docs/findings/2026-08-31-latency-budget.md`. [`tools/bench/aucadence.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/bench/aucadence.py)'s per-AU
completion delay used to be `arrival_mono_us − pts`, where `arrival_mono_us`
was stamped by the ~0.5 ms poll loop that reads the ring's write index —
not the writer's own completion time, which SlotHdr v2 (2026-08-30) now
carries as `t_complete_us`. The tool switched to the ring-stamped clock the
same day the latency-accounting tools landed; the JSON output's `"clock"`
key records which basis produced a given capture (`"t_complete"` post-
switch, and a slot whose `t_complete_us` is 0 — pre-epoch writer, or a
caller that never passed `AuLatMeta` — still falls back to the old poll-time
basis, counted in `fallback_rows`). [`tools/flightjitter.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/flightjitter.py)'s jitter-EMA
reproduction made the same switch: it now uses a row's `t_complete` (when
nonzero) as the inter-AU arrival basis instead of `au-NNNN.log`'s `t_us`
column, which was the (since retired) external `flightrec.py` reader's
own read-time stamp, same imprecision as the
old aucadence poll. Pre-2026-08-31 `--gate-ms` baselines and `flightjitter`
`jitter_ema_ms`/`residual_jitter_ms` numbers are not directly comparable to
post-switch ones for this reason — expect the poll-time noise floor (~0.5
ms) to shrink, not the underlying transport behavior to have changed.

## 2026-08-31 — the `air` segment's basis changed (enc-excess fix)

The first deployed build computed `air` by clamping
`enc`/`dq` against the span above a capture-anchored floor, which
double-counted encode time (the floor already contained the floor frame's
encode) and pinned `air` at 0 in every clean capture from that build. The
fix anchors on the encode/queue-corrected arrival: `enc`/`dq` now report
their full wire values (previously clamped to the span) and `air` is real
transit excess. `e2e` (and the anchored floor) therefore shifted lower by
roughly the floor frame's `enc` (~2–4 ms) between the two same-day builds;
`link.video.lat` and player `lat:` numbers from the few hours in between
under-report `enc`/`dq`/`air` accordingly and show `air` ≈ 0 by
construction. Corrupt-body protection also landed with the fix: wire
`enc`/`dq` from FCS-failed bodies read as 0 = unknown from this point on.

## 2026-08-31 — `# aulog 2`: latency columns

au-NNNN.log rows grew 4 columns (`t_first t_complete enc dq`, SlotHdr v2's
latency fields) behind a `# aulog 2` marker line, written once at session
start by `flightrec.py` (retired 2026-09-06). A log without the marker is the old 7-column v1
format; `flightjitter.load_au_log` keys its row parsing on the marker's
presence, and a v1 row is padded with `t_first=t_complete=enc_us=dq_ms=0`
so the fec-wait class and the t_complete arrival-basis fallback both treat
"absent" the same as "present but zero".

## 2026-09-06 — air clock: `# aulog 3`, SBI ver 2, SlotHdr v3

AU rows
gain a 12th column, `air_ms` — the drone's modelled air backlog at the
AU's arrival (`AirClock`, `docs/link-adaptation.md`), carried in the SBI
body header (ver 2, 13-byte header; ver-1 bodies are rejected) and the AU
ring slot at offset 52 (`kAuRingVersion` 3). A row without the column
predates the model; `airdrain.py --model` says so instead of comparing.
`flightjitter.load_au_log` and `flightreport.load_aulog` ignore the extra
column. Recordings from the observe-only period (`air_clock.shed_ms` 0)
carry a live `air_ms` and zero `drone.air_shed_drops`; a non-zero drop
count means the gate was armed for that flight. Two caveats from the
first armed flight (`docs/findings/2026-09-06-air-clock-flight.md`
§5): the counter runs from link-up, so ground-time drops before takeoff
are in it (flight 0032 started at 12); and a missing enh AU in the AU
log is not a shed unless a neighbouring `air_ms` is near `shed_ms` —
~1 enh per rung transition is lost over RF, so `ausniff`'s missing-enh
count exceeds `air_shed_drops` on a lossy flight even with CONG off.
The `encoder.airtime_budget` flag day is 2026-09-06 as well: flights up
to `ctl-0351` / `au-0030` flew 0.6 (commanded `nominal/3`), from
`ctl-0352` / `au-0031` on 0.5 — `enc.cmd_kbps` in the flight jsonl says
which, and latency/air numbers across that break are not comparable.

## 2026-08-31 — vsync servo: `reg`/`dsp` semantics change

When `display.vsync_lock` is on, `reg` becomes hold-to-vblank (grows to
~½ panel period mean, up from the old D=12 dejitter hold); `dsp`
collapses to ≈ lead (`display.vsync_lead_ms`, 6 ms then, 5 since
2026-10-17) + flip
completion, down from the old 10–25 ms beat sweep. Their SUM is
comparable across the change — total release→latched time moves the way
the vsync-locked-regulator spec predicts — but the SPLIT between the two
segments is not: a `reg`/`dsp` pair from before this date and one from
after cannot be compared segment-by-segment, only as a sum, and only when
both recordings agree on `vsync_lock`. `lat-NNNN.log` (`# latlog 1`,
under the then `display.lat_log_dir`, default `/media/dvr/log`; the key
was retired when lat.log moved into the session directory on 2026-09-06)
starts existing at this date — see [`docs/observability.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/observability.md) for its format. `lat:` lines from
before this date lived only in tmpfs (`/tmp/maburplay.log`) and are gone;
there is no way to recover the player tail segments for any flight
recorded before 2026-08-31.

## 2026-08-31 — streaming push: `dq` changed meaning and scale, ~6 ms → ~0

Before this date the drone stamped every body's
`enqueued_ms` at the TOP of the hot-loop iteration, so the wire `q_ms`
(→ player/au-log `dq`, sideport `drone.txq_wait_ms`) spanned venc-ring
wait (~2.6 ms, fictitious — the frame did not exist yet) + FEC/SBI-pack
CPU (~3.4 ms) + true queue wait (~40 µs) — see
`docs/findings/2026-08-31-dq-spike.md`. After it, bodies stream to the
TxQueue as each seals, stamped at the actual push: `dq` is the true
TxQueue wait and reads ~0 in a healthy link; the pre-push CPU overlaps
the radio drain instead of preceding it, which also moved real latency —
same-config A/B on the bench: `e2e` p50 55.9 → 45.3 ms, `air` 2–3 → 0–1,
`reg` mean −2.6 (shallower vsync hold). A `dq` from before this date
cannot be compared to one after it at any scale; a healthy pre-change
recording shows `dq`≈6–7 where a healthy post-change one shows 0.
`dq` > a few ms now genuinely means TxQueue backlog.


## 2026-09-02 — post-FEC residual is symbol abandonment, was packet-seq gaps; ctllog 9

Everything that reports "residual"/"post-FEC loss"
changed what it counts: `link.residual_loss` and `link.attrib.residual_cur`
on the sideport, `resid`/`resid_cur` on the ctl log's S lines, `resid` on
its R lines, `link.layer_delivery_pct`, and the player OSD's post-loss row.

Before: `1 - delivered/expected` over a per-RCF-period window, from FRAG-seq
continuity of completed packets. That measure inferred loss from sequence
gaps, and a gap is indistinguishable from a unit that has not completed
*yet*. Sliding-window FEC completes a repaired unit *after* a later clean
one, so the next forward gap re-booked an already-delivered unit as a fresh
expectation. In a 50 ms window holding 3–6 units that reads as exactly
0.2500 or 0.3333.

After: `abandoned/expected` from the FEC decoder's own counters
(`SwDecoder::syms_abandoned`), which is seq arithmetic over a span and is
immune to arrival order. One formula for every consumer, in
[`gs/src/ladder_residual.cpp`](https://github.com/gilankpam/mabur-ground/blob/master/gs/src/ladder_residual.cpp).

**Why recordings must be dated against this.** The old number was not a
noisy version of the new one — on a clean bench it was pure artifact. A
57-minute run on 2026-09-02 logged **200 `reason=residual` demotes with
`syms_abandoned` frozen at 139 across 6.2 M packets**, i.e. zero real
post-FEC loss the entire time, and `syms_recovered_arrived` (late originals)
= 218, tracking the demotes ~1:1. Consequences when reading pre-2026-09-02
data:

- A pre-break `resid > 0` does **not** mean video was lost. Do not pool
  per-rung `resid` across the boundary.
- Pre-break per-rung residual tables (including `flightreport.py`'s
  inversion callout) are contaminated by *reorder rate*, which scales with
  packet rate and therefore with rung — so they systematically overstate
  the high rungs. The "mcs5 is lossier" shape in older rung stores may be
  this artifact rather than PHY.
- Pre-break ladder behaviour is not comparable: the link could not hold a
  rung, so dwell-time-per-rung, promote/demote counts and time-at-max are
  all measuring the artifact.
- The ladder's demote input additionally narrowed from pooled base+enh to
  **BASE only** at the same date (the pooling was a 4-stream-era leftover);
  the S line still logs the pooled view.
- Post-break loss is booked ~80 ms later — a symbol counts abandoned only
  once the sliding-window horizon passes it (`seq_horizon` 512 at ~6.4 k
  sym/s). Sub-100 ms timing comparisons against pre-break recordings are
  not valid.

The ctl log self-identifies: `ctllog 9` and later are symbol-based, v1–v8
are packet-based, and `flightreport.py` prints a pre-v9 warning.

## 2026-09-02 — OSD LAT headlines became ABSOLUTE (link-rtt)

Before this date the burned-in `P50`/`P99` e2e (and `air+`)
were relative to the luckiest observed frame's transit — the anchor ate
the absolute network floor. After it, when `link.rtt.pts_off_us` is live
the player folds the floor (own anchor + telem-derived pts offset) into
`air+` AND the headline, so both read a few ms HIGHER than a pre-change
recording of the same link; the segments still sum to the headline. The
rows self-identify: a `~` prefix on the headline means the number is
still the old relative kind (offset estimator cold, or sync lost — the
floor freezes at last-good and drifts ~1 ms/min of outage). Sideport
`link.video.lat` is untouched — the fold-in is display-side only. A new
`RTT <n> ms` row above `P50` is control-path RTT (telem queues behind
video on the drone TX: reads high under saturation by design), never a
segment. Recordings' jsonl gains `link.rtt` the same date (additive).
Even absolute, the headlines still exclude sensor pre-pts (~10–16 ms
est.) and post-scanout display latency — only an LED/camera measurement
sees those.

## 2026-09-06 — burned-DVR shape change: LAT segments left the screen

Recordings burned before this date show each LAT row as
`P50 <e2e> | enc… dq… air+… fec… dec… reg… dsp…`; after it the rows read
`LAT P50 <e2e> ms` / `LAT P99 <e2e> ms`, right-flushed under `RTT`, with
no segments. This is a DISPLAY change only — no scale break, the same
frames and the same absolute e2e — but a burned-video comparison across
the date will look like data went missing. It did not: the segments are
in the flight jsonl `lat:` line for both eras, and the sideport
`link.video.lat` block is unchanged.

This was the `essential` OSD style (the four-corner layout, removed
2026-10-11; `compact` came later and never carried segments). Each pre-break
row rendered its own frame's seven segments, never independently-ranked
percentiles, so a row's segments summed to its headline. Between
2026-09-02 (link-rtt) and this date the absolute floor was folded into
the on-screen `air+` segment as well as the headline, so a burned `air+`
from that window reads a few ms higher than the jsonl `air` for the same
frame; after it only the headline takes the floor.

## 2026-09-03: per-card `loss_pct` phantom before the MSP seq fix

Recordings made before the MSP seq-walk fix carry an inflated `cards[].loss_pct`: the GS excluded MSP bodies and
the drone's RC frames (DISC_ACK, T_TELEM) from the per-card 802.11 seq
walk on the (wrong) assumption that they carried their own counters. The
chip stamps ONE hardware seq on every frame it injects (EN_HWSEQ), so
each such frame booked one phantom lost frame. At the bench's ~5–10 MSP
+ ~2 RC frames/s over ~2300 bodies/s that is ~0.3–0.5 percentage points
of phantom on top of the real figure (0.67 % reported vs ~0.35 % real,
2026-09-02). `pre_fec_loss` and every ladder input are unaffected. When
comparing `loss_pct` across the fix, subtract the non-video rate
(`cards[].classes.msp.pps + ctrl.pps`, over `inj_pps`) from the old
values, or compare `pre_fec_loss` instead.


## 2026-09-03: `drone.enc.qp` changes meaning; `roi_qp` and `congestion_shed` added

Before this date the sideport key `drone.enc.qp` (Telem byte `qp`) was
RcAgent's **ROI QP override** (`actuator.last_roi_qp`, 0 = normal,
`encoder.roi_qp_low` when the bitrate sat under `roi_threshold_kbps`).
It read 0 for whole flights and says nothing about the encoder's rate
control — flight-0011's analysis fell for exactly that
(`docs/findings/2026-09-03-handover-venc-overshoot.md`). From this date
`drone.enc.qp` is the **encoder's QP** for the last frame it published
(venc `startQual`, 0 = unavailable — host build or no frame yet) and the
override lives in the new `drone.enc.roi_qp` (signed). Do not compare a
`qp` column across the date: an old recording's 0 is "ROI normal", a new
recording's 30-ish is a real QP. `drone.congestion_shed` (Telem flags
bit4) is additive the same day: true while the drone-local
TxQueue-pressure / USB-failure shed holds the enh layer, absent (not
false) in older recordings — an enh gap in a pre-date recording cannot be
attributed to congestion after the fact.

**Same night: `drone.enc.qp` deleted.** The encoder `startQual` it was
re-pointed at reads 0 on every frame this firmware emits (no
`GetChnStat` QP exists either), so the key and the Telem byte behind it
were removed rather than shipped as a permanent 0 (Telem 84 → 83). The
only recordings with a non-zero `drone.enc.qp` would be from the few
hours between the two changes, and would still be 0. `roi_qp` and
`congestion_shed` stay. `vencprobe` captures from that window carry a 3rd
`s,` column (always 0 or −1); both analyzers tolerate its absence.


## 2026-09-04: `link.pre_fec_loss` added (a gauge, not the ladder's number)

Additive: recordings before this date have no `link.pre_fec_loss` and
only the in-ctl `link.ctl.pre_fec_loss`. The two are NOT interchangeable
and neither replaces the other.

- `link.ctl.pre_fec_loss` is the last s1 sample the **ladder controller
  acted on**. `LadderController::update()` returns early on a starved or
  `!sample_valid` window ([`gs/src/ladder_controller.cpp`](https://github.com/gilankpam/mabur-ground/blob/master/gs/src/ladder_controller.cpp)), so through
  those windows this key **holds its previous value**. It is null in
  static-pin mode, where the controller is never ticked at all.
- `link.pre_fec_loss` is that poll's **raw measured** s1 window loss,
  exported unconditionally alongside the post-FEC `link.residual_loss`.
  It is null when the window produced no valid sample, and — the reason
  it exists — it is present in static-pin mode.

Expect them to differ by a fraction of a poll's worth of drift while the
ladder runs (bench 2026-09-04: 0.01029 vs 0.01001 on the same datagram),
and to diverge properly across a starved run. Prefer the ctl figure when
reconstructing a ladder decision; prefer the gauge when asking what the
link was actually doing, and use it exclusively for pinned flights.

Before this date the player's OSD read the rung and the pre-FEC half of
its LOSS row **only** from `link.ctl`, so both rendered as em-dashes for
the entire duration of any `link.static_mcs >= 0` flight. A pinned
recording from before 2026-09-04 therefore shows a blank MCS/FEC/LOSS-pre
OSD in its burned DVR video while the jsonl beside it has the real values
in `link.op` — the display was wrong, the data was not.

## 2026-09-04: `venc.resilience` deleted; the encoder structure is six keys

The drone config key `venc.resilience` — a string naming a row in a preset
table (`rally`, `fpv`, `ltr:<N>`, …) that expanded into intra-refresh and
SVC-T settings — no longer exists. A config still carrying it fails boot on
the unknown-key path. Its components are now config keys of their own, each
one an MI struct field verbatim:

| was, inside the preset | is now |
|---|---|
| intra mode name → target ms → CTU rows/P | `venc.intra_refresh_rows` (rows/P directly, 0 = off) |
| per-mode stripe QP (36/32/28) | `venc.intra_refresh_qp` |
| `ref_base` / `ref_enhance` / `ref_pred` | `venc.ref_base` / `venc.ref_enhance` / `venc.ref_pred` |
| preset-pinned GOP | `venc.gop_s`, which is now always authoritative |

The shipped values (`rows 4, qp 36, base 1, enhance 1, pred true, gop_s
2.0`) are what `rally` expanded to at 1080p60, so **recordings either side
of this date are directly comparable** — the encoder structure did not move,
only the way it is spelled. Two behaviour changes worth knowing when reading
older material:

- The preset path **clamped** an over-wide stripe to the picture height and
  warned on stderr; config now refuses to boot instead. No flown config ever
  hit the clamp.
- **2026-09-27: `venc.intra_refresh_rows` → `venc.intra_refresh_frames`.**
  The key is now the sweep length in frames; the pipeline derives rows/P as
  ceil(CTU rows / frames) from the encoded height (so the boot-time bound
  above is gone too). The encoder output is unchanged for the values in
  use: rows 34 at 1080p = frames 1, rows 4 at 1080p = frames 9 (the
  default). The boot log's `intraRefresh: rows=R/T` line reads the same.
- Auto-GOP (one IDR per full stripe sweep, when no explicit GOP was set) is
  gone. It was unreachable in mabur for its whole life — every preset pinned
  a GOP — so no recording was ever produced under it.
- **`venc.gop_s` was previously MASKED and is now authoritative.** Under the
  preset path `gop_sec` was `preset.gop_overridden ? preset.gop_s :
  cfg->gop_s`, and every named preset set `gop_overridden` — so whatever
  `venc.gop_s` a config carried alongside `resilience: "rally"` was ignored
  and 2.0 s was used. It takes effect from this date, so a recording's
  IDR interval from here on is whatever `venc.gop_s` the drone's live
  config carried (deployed configs have diverged from the bundle before —
  `docs/findings/2026-09-03-handover-venc-overshoot.md`).
- The `rescue` preset's 0.25 s GOP is no longer expressible. It wrote
  `gop_sec` directly and so bypassed the `venc.gop_s` range check, whose
  floor is 0.5 s. The IDR-spam escape hatch is gone; nothing flew on it.

Mentions of `venc.resilience ltr:1 → rally` and of the "rally preset" in
the notes above and in `docs/findings/2026-08-12-venc-ring-vanish.md` describe
configs that produced data on the DVR. They stay accurate about that data;
they just name a key that is no longer settable.

## 2026-09-04: probe stream replaces the discrete s3 probe — RC_VERSION 6, ctllog 10

Bench record: `docs/findings/2026-09-04-probe-stream.md`.
The s3 probe-before-promote design (2026-08-05) is gone: the drone no
longer moves the whole ENH stream to a candidate MCS for 2 s per promote
attempt. Instead it always sends a dedicated probe-stream canary body
(SBI stream id 5) behind every ENH access unit, at the MCS of rung
`current + link.probe.rung_offset`, and the ladder's promote trigger
reads a continuous verdict instead of starting a discrete probe. Detail
in `docs/link-adaptation.md` "Probe stream". RCF gains a fixed
`probe_profile` byte (`RCF_F_PROBE_ENH`/`CAP_ENH_PROBE`/`CAP_S3_PROBE`
deleted); RC_VERSION 5 → 6 — a drone/GS pair must be swapped together
(`docs/deploy.md`).

Sideport (schema `v: 1`, unchanged): REMOVED `link.ctl.last_probe`,
`counters.probes_started/probes_ok/probe_fails/probe_aborts`,
`classes.s2`, `classes.s3` (the last two were always empty since the
2026-08-29 UEP flatten — no data lost). ADDED `counters.promotes_probed`,
`counters.probe_holds`, `classes.probe`, and the `link.probe` block
(gate state, rung/mcs, streak, union + per-card loss and counts — see
[`docs/observability.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/observability.md)).

**Scale break: `link.rungs[].probe_u`/`probe_n` change from a discrete
per-attempt sample to a continuous EWMA.** Before this date a rung's
`probe_u` was the last COMPLETED 2 s discrete probe's utilization at that
rung — one sample roughly every few minutes, only while a promote to
that rung was actually being attempted. From this date it is the same
`RungStore` field fed by the always-on gate, updating at ~20 samples/s
continuously while that rung is the commanded probe candidate. **Do not
pool `probe_u`/`probe_n` populations across this date**: a pre-date
`probe_n` of a few tens means a handful of discrete attempts: a post-date
one of the same magnitude means well under a second of continuous
sampling. The `age_s` column next to it in the `R` ctl-log line is
unaffected — `age_s` was always wall-clock time since the last sample.

**`ctllog 10`'s `P` line is REPURPOSED, not just reformatted.** Through
v9 a `P` row was one discrete probe ATTEMPT outcome (`pass|fail|abort`)
written once per 2 s probe. From v10 it is a GATE-STATE EDGE
(`clean|lossy|noinfo`) written every time
`LadderController::probe_gate()`'s state changes — a continuous-state
transition, not an attempt outcome. `flightreport.py`'s wall-fit maps
`clean→pass, lossy→fail, noinfo→abort` for the per-rung wall report, but
a v9-vs-v10 P-row COUNT is not the same kind of number (attempts vs
edges) and must not be pooled. The `E` line's reason vocabulary gains
`promote_probed` (a probe-gated promote); existing reasons are
unchanged. `R`'s `probe_u`/`probe_n` line position is unchanged but
carries the new continuous meaning above from this date.

## 2026-09-05: `u`, `u3`, `link.pre_fec_loss`, `link.ctl.util` are arrival-booked — ctllog 11

Scale break, not additive. Before this deploy the ladder's pre-FEC
util number was `1 − (delivered + recovered_arrived) / (delivered +
recovered + abandoned_cur)` from the FEC decoder's completion counters:
a lost symbol entered it only when repaired or given up on (a repair
window to ~80 ms late), and right after a rung change the first bucket
had almost no deliveries, so a handful of repairs read as 50–100 %
(flight-0023's two `probation` demotes at +151/+160 ms; bench ctl-0299
u = 1.125). Since ctllog 11 the number is `1 − arrived/expected` from
`SwDecoder`'s `ArrivalTracker`: `expected` is sequence advance past a
32-seq settle line, `arrived` is what was heard, both booked at arrival,
current-only via the transition watermark. Consequences for readers:

- `u`/`u3` on S lines, `u` on util/probation E lines, `link.pre_fec_loss`,
  `link.ctl.util`/`util3` and the RungStore `u` columns read LOWER and
  SMOOTHER across transitions and react sooner to a fade. Do not pool
  them across the ctllog 10/11 boundary; `flightreport.py` prints which
  definition a log used.
- New `link.streams[].arr_*` keys (cumulative). The old
  `recovered`/`recovered_arrived`/`abandoned` keys stay and still describe
  decoder completion; they are no longer what the ladder acts on.
- The 150 ms util settle blank is gone; the residual blank stays.

## 2026-09-06 — debug-log consolidation, and the au-log clock break

`au.log`'s `# aulog 4` marker means its leading `t_us` column is
CLOCK_MONOTONIC µs. In `aulog 1..3` — written by the retired
`flightrec.py`, which read the ring from outside maburgs — it was WALL-clock
µs, and the file carried `# sync <wall_us> <t_ms>` anchors every 10 s so
`flightjitter.py` could bridge to the jsonl's monotonic `t_ms`. Do not pool
`t_us` across the version boundary, and do not assume a v4 log has any
`# sync` line. `lat.log`'s `# latlog 2` drops its own `# sync` header for the
same reason.

Recordings made before this change are three independent session counters
across two directories (`/media/dvr/ctl-NNNN_<date>.log` and
`/media/dvr/log/{au,flight,lat}-NNNN.*`), which is why pairing them needs
mono-span overlap and `last_event` identity. Sessions from `NNNN/` onward
need none of that: one directory is one session.

A format marker line may appear more than once in a v4/v2 file — each
daemon restart within a session appends and re-states its header, including
a `header_info` that may have changed. Parsers must treat a repeated marker
as a re-statement, not as the start of a new file.

## 2026-09-08 — per-card `crc_fail` goes live; corrupt-body salvage

The GS asks devourer to keep FCS-failed frames (`rx.keep_corrupted`, set
unconditionally in [`gs/src/radio_frontend.cpp`](https://github.com/gilankpam/mabur-ground/blob/master/gs/src/radio_frontend.cpp)), so a corrupt frame now
reaches the aggregator, bumps that card's `cards[i].crc_fail`, and hands
its body to the UEP decoder, which keeps the SBI sub-blocks whose own
CRC16 still passes. **Before this date the chip dropped those frames and
`crc_fail` was structurally 0** — damage unseen, not absent; do not read
a pre-date 0 as a clean channel. Foreign traffic that fails FCS is
counted too (the SA filter cannot trust a corrupt address), so per-card
`crc_fail` creeps on a busy channel even with the drone off. Same date:
per-stream `link.streams[].corrupt`, `.salvaged` and `.sub_fail` are new
(absent before). Bench record:
`docs/findings/2026-09-09-sbi-salvage-flights.md`.

## 2026-09-09 — `streams[].salvage_only` added

`link.streams[].salvage_only` counts seqs whose only arrival inside the
arrival guard was a salvaged sub-block — the value of salvage, where
`salvaged` is only the upper bound (the other card's clean copy shadows
most salvaged sub-blocks). Recordings from 2026-09-08 carry the other
salvage keys without it; `flightreport.py`'s SALVAGE section prints the
column only when the recording has the key.

## 2026-09-16 — probe per AU: probe density doubles, streak in bodies

The probe canary trails every video AU (base and enh), not only enh AUs:
~60 probe bodies/s at 60 fps instead of ~30/s. Consequences when comparing
across the date:

- **`probe.log` rows and probe air share roughly double**; per-second
  probe counts, `link.probe.n`/`exp`, and the probe class's pps are not
  comparable across it. One lost probe body is now a smaller loss quantum,
  so `link.probe.u` reads on a finer grid.
- **Sideport `link.probe.streak_ms` → `link.probe.streak_bodies`** (the
  clean streak as a body count; recordings before the date carry
  `streak_ms`). Config: `link.probe.clean_ms` → `link.probe.clean_bodies`
  (90), probe `max_util` 0.15 → 0.05, `link.clean_ms` 3000 → 1500 in the
  bundle — promotes land faster after this date at the same confidence.
- The gate also stays alive when the enh layer is absent (enh shed, SVC-T
  off), where it used to read `noinfo` and hold every promote.

Detail: `docs/link-adaptation.md` "Probe stream — the promote gate"; bench record
`docs/findings/2026-09-16-probe-per-au-bench.md`.

## 2026-09-20 — every recording now opens with a low-power segment

Low-power (disarmed) mode (`docs/link-adaptation.md`) runs the encoder at
`low_power.bitrate_kbps` / `low_power.fps` — 1 Mb/s and 30 fps by
default — from boot until the FC's first ARMED report. On a normal flight
that is the whole ground phase: power-on, radio link-up, taxi/hover checks,
every second before the arm. So from this date **every recording begins
with a leading segment that is not flight data**, and it is usually the
longest single-operating-point stretch in the file.

What differs across the arm boundary, in the same recording:

- **Bitrate.** Capped at 1 Mb/s (a `min()` against the ladder's budget, so
  the rung's own number is not what the encoder was given). Every
  bitrate-derived figure — `drone.enc.*`, the player's measured `mbps`, AU
  sizes in `au.log` — reads at the cap, not at the rung.
- **Frame rate, and therefore body rate.** 15 fps instead of 60. Anything
  counted per body or per AU changes rate by 4x without any link event
  behind it: `au.log` row cadence, probe canaries (one per enh AU),
  jitter/latency percentiles computed over a fixed number of samples, and
  the ladder's body-counted promote windows.
- **GOP frame count.** `venc_set_fps` rescales the GOP from `venc.gop_s`
  rather than keeping the frame count, so a 0.5 s GOP is 8 frames in low
  power and 30 at full rate. An IDR-interval histogram is bimodal in
  frames and unimodal in seconds.
- **Ladder rung.** The ladder converges against roughly 1/8 the offered
  load for the whole segment, so a pre-arm rung is not comparable to an
  in-flight rung at the same label (see the arm-transition bullet in
  `docs/link-adaptation.md`).

`drone.low_power` (sideport, Telem flags bit7) is true for exactly this
segment and is the marker to split on; `drone.armed` (Telem flags bit2 +
bit5: `null` while the FC has not answered for 1.5 s) gives the arm state
itself, with low power on or off; the drone `stats:` line carries
`lp=`/`armed=` and `rc: low_power ENTER/EXIT` brackets it in stderr.
**[`tools/flightreport.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/flightreport.py) does not know about any of this** — it neither
excludes nor annotates the segment, so a whole-file mean of bitrate, fps,
AU size or rung silently mixes the two operating points. The exclusion is
**manual** for now: find the `drone.low_power` false-edge in the jsonl (or
the `rc: low_power EXIT (armed)` line) and compare only what follows it.

Recordings from before this date have no `drone.low_power` key at all and
no leading segment — they are full power throughout, and absence of the
key means "older build", not "full power confirmed".

## 2026-09-24 — 40 MHz rungs: ctllog 12, scanlog 3, per-width config keys

Full detail: `docs/bw40.md`.

- **`ctllog 12`.** The ctl.log header's `ladder=` token gains a `bw:` prefix
  per rung (`ladder=bw:mcs/ovb:ove,...`); `ctllog 11` and earlier have no
  prefix and every rung is implicitly 20 MHz. [`tools/bench/switchloss.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/bench/switchloss.py)
  parses the prefix but still keys rungs by MCS only.
- **`scanlog 3`.** Bumped from `scanlog 2`: the `D` dwell line gains a
  trailing `bw` column (the dwell's tuned width — 20 during a boot scan,
  `radio.width` in an in-flight session), and the `K` pick line gains a
  trailing `pair=<lo>+<hi>|-` (the picked channel's standard 40 MHz pair, or
  `-`). A `scanlog 2` file has neither column.
- **Removed drone config keys:** `air_clock.efficiency` → `efficiency_20` /
  `efficiency_40`; `ampdu.min_mcs` → `min_mcs_20` / `min_mcs_40` — both keyed
  by width, not a single table/threshold. No migration; an old key fails
  boot.
- **New GS config key:** `link.ladder[].bw`, required (20 or 40) — a rung is
  now `(bw, mcs)`, not just `mcs`. A pre-2026-09-24 `[[link.ladder]]` block
  with no `bw` fails boot rather than defaulting to 20.

## 2026-09-25 — NHM airtime evidence: scanlog 4

Full detail: [`docs/inflight-channel-hop.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/inflight-channel-hop.md) §2/§3/§8,
[`docs/channel-select.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/channel-select.md) ("`scan.log`"), `docs/bw40.md`,
`docs/findings/2026-09-25-nhm-airtime-spike.md` (the measured defaults).

- **`scanlog 4`.** Bumped from `scanlog 3`:
  - `V`'s per-card block grows from 7 fields to 9: `foreign fa cca crc rssi
    snr drssi` gains a trailing `nhm_busy` (`-` when the card's NHM window
    didn't cover this verdict window on this channel) and `own_air` (always
    present, % of the window, never `-`).
  - `D` gains a further trailing `busy` column (NHM busy % over the dwell's
    observe span, `-` when the card has no NHM or the read was invalid) —
    on top of `scanlog 3`'s `bw` column, so a `scanlog 4` `D` line has one
    more field than a `scanlog 3` one and two more than `scanlog 2`.
  - `K`'s per-channel entries **reshape**, not just extend: `scanlog 3`'s
    `ch:worst_busy[:floor]` (floor bracket-optional) becomes
    `ch:worst_busy:floor:busy`, with `floor` now always present (a number or
    `nan`) and `busy` appended (`-` when invalid) — a `scanlog 3` parser
    that assumed a variable 2-or-3-field entry will misparse a `scanlog 4`
    line. [`tools/flightreport.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/flightreport.py) reads `scanlog 3` and `4`.
- **New GS config keys:** `[hop.verdict] busy_dbm = -83` (must sit on an
  `nf::kNhmAbsThDbm` bucket edge — config validation rejects any other
  value) and `blocked_pct = 50` (the design spec's own draft carried a
  provisional 30; the hw spike replaced it before shipping). Both are
  wholly new keys with defaults, so an old config without them boots
  unchanged.
- **New evidence bit and verdict rule:** `kEvBlocked` (hex `0x20`) in `V`'s
  `evidence_hex` column — a `scanlog 3` recording's evidence hex never has
  this bit set, since the code that could set it did not exist yet, not
  because the channel was never blocked. `blocked` also changes which
  windows classify `interfered`: a window reading `unknown` under a
  pre-2026-09-25 build could read `interfered` on the identical air under
  the new one if it also has NHM evidence, so verdict-histogram counts
  (`flightreport.py`'s HOP section) are not comparable across the break.
- **Sideport:** `cards[i].energy` gains `busy_pct`/`own_air_pct` (both
  `null` on an older maburgs or before the first verdict window lands);
  [`tools/maburtop.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/maburtop.py) gains a per-card `fbusy` column (renamed from `air%`
  in the final-review fix wave: it was always foreign busy, never own
  airtime) (`max(0, busy_pct − own_air_pct)`). See [`docs/observability.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/observability.md).

## 2026-09-28 / 2026-09-29 — raw DVR sync points

Raw-mode `maburplay` DVR files (and the web GS's local recordings) differ
in what they flag as a sync point, by date:

- **Before 2026-09-28** the player's raw DVR synced on `sid == 0` (BASE).
  Since the 2026-08-29 4→2 stream collapse that is every other AU, not the
  refresh, so a raw file from then marks every base frame as a sync point
  and its fragments run ~33 ms (one base+enh pair) instead of the refresh
  period.
- **2026-09-28 → 2026-09-29** (shared `mabur::RawDvr`, `common/`) it synced
  on any AU carrying VPS+SPS+PPS — the GDR encoder's TRAIL_R refresh
  start, a P slice. Those files open on a P slice, flag every refresh
  sync, and Apple's decoder refuses them. Repair recipe:
  `docs/findings/2026-09-29-web-gs-raw-dvr-irap-sync.md`.
- **From 2026-09-29** only a complete IRAP (`au_is_irap()`) once
  VPS+SPS+PPS are known is a sync point.

Files from before 2026-08-26 are also named `record_<date>.mp4` rather
than `record-NNNN.mp4` (see "DVR filenames carry no date").

## 2026-09-30 — telem diet: RC_VERSION 13, Telem 98 → 48 bytes

`T_TELEM` dropped every field no GS consumer read — link control, the
player OSD, the web UI, `flightreport.py` / `flightjitter.py` — leaving
the ones that were maburtop-only on the wire nowhere. A **flag day**: a
v12 drone and a v13 GS (or the reverse) do not parse each other's RC
frames at all (`docs/deploy.md`).

- **Removed Telem fields:** `generation`, `enc_frames`, `enc_kbytes`,
  `roi_qp`, `ring_drops`, `idr_disagree`, `enhance_disagree`,
  `vanished_base`, `vanished_enh`, `self_idr_refused`, `venc_full_drops`,
  `venc_ring_fill_pct`, `txq_depth`, `txq_cap`, `radio_sent`,
  `radio_drops`, `air_backlog_max_ms`, `air_shed_drops`, `thermal_delta`,
  `channel`, `hop_epoch`, `applied_profile`, `applied_ov_base`,
  `applied_ov_enh`, `idr_gs`, and flag bits 1 (`radio_rx_ok`), 2
  (`probe_on`), 5 (`air_shed`). The drone-side counters still exist; most still print
  on maburd's own 5 s `frame_ring:` stderr line.
- **Removed sideport keys:** the list above. A recording before this date
  still carries them; nothing in-repo reads them any more.
- **Where the evidence went:** per-frame air backlog was always in the SBI
  `air_ms` → `au.log` column 12 (finer than the 1 Hz window max);
  "drone heard nothing" is `drone.radio.rx` own + foreign + crcfail = 0
  (maburtop derives its `DEAF` cell from it); the drone's channel is
  whichever channel its video arrives on (`link.channel`, `scan.log` `H`
  lines); `link.streams[].ov` is now always the commanded op pair (it only
  ever differed from the applied echo under the bench `:8301` override); a
  web spotter's link setting is its configured width, no MCS; a web GS sees
  for itself whether a requested key frame arrived, so the drone's served
  count (`drone.enc.idr_gs`) went too.
- **Exporter restart detection** used `generation` regressing as its
  second signal; it now uses `drone.rcf_rx` / `drone.txq.drops`
  regressing. Rates (`drone.rcf.rx_pps`, `drone.txq.drop_pps`) are
  unaffected otherwise.
- **`flightreport.py` DRONE TX PATH** (new section): txq wait p50/p90/max,
  txq drops and USB fails as summed per-period growth, CPU p50/p90/max,
  congestion/failsafe shed period counts — once per `tlm_seq`. It reads
  keys that predate the diet, so it also reports on older recordings.

## 2026-10-01 — link pairing: RC_VERSION 14, vtx_id deleted, auth tag

Every GS→drone RC frame (DISC, RCF, CAL_CMD, CAL_RESULT) carries an 8-byte
SipHash-2-4 tag before its CRC; DISC_ACK carries `vtx_nonce` + a flags byte.
`vtx_id` is gone from every frame and both configs. A **flag day**.
`docs/link-pairing.md`.

- **Removed sideport key:** `link.vtx_id`.
- **New sideport keys:** `link.key_fp` (string: `default` or 4 hex),
  `link.state` gains the value `key_mismatch`, `drone.auth_reject` (bool,
  Telem flags bit1 — bit1 was `radio_rx_ok` until 2026-09-30, so a
  recording between those dates reads bit1 as the old meaning).
- **Removed config keys:** `link.vtx_id` on both ends. **New:**
  `link.key_file` on both ends, `link.key` (inline hex, web overlay only) on
  the GS. An old config fails boot.
- `ctllog 12` unchanged; the KEY MISMATCH state is in `flight.jsonl` via
  `link.state`, not in `ctl.log`.


## 2026-10-02 — relay cards: `cards[i].kind`, null SNR, TX selector on RSSI

`maburgs` can run a CPE510 `mabur-relay` unit as a card (`[radio] relays`,
[`docs/cpe510-relay.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/cpe510-relay.md)). No wire change, no flag day, no new log marker.

- **New sideport keys:** `cards[i].kind` (`"usb"` | `"relay"`) on every
  card, and `cards[i].relay` (eleven keys, [`docs/observability.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/observability.md)) on
  relay cards only. A recording before this date has no `kind`: every card
  in it is USB.
- **Null SNR/EVM on a relay card.** From this build on a recording may
  carry a card with `kind: "relay"` whose per-class `snr`/`snr_a`/`snr_b`/
  `evm*` are always `null` while its `rssi*` are real — the relay's "SNR"
  is RSSI above a calibrated floor, so it is not exported. Card ids are
  roster order (USB first, relays after), so a relay's id is
  `n_usb + k`. [`tools/flightreport.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/flightreport.py) already tolerates null per-card SNR
  (its sideport SNR readers take numbers only or print nothing; a relay's
  `probe.log` rows carry `nan` SNR, which the probe stats already exclude);
  it ignores `relay`.
- **TX selector compares RSSI, not SNR — on every GS, relay or not.**
  `TxSelector` picks the uplink card on best-chain RSSI with a true 3 dB
  margin (2 s hold and the dead-card rule unchanged). Before, it compared
  `snr_ema` in raw half-dB units against the same `3.0`, so the effective
  margin was **1.5 dB** of SNR. A flight's `link.tx_card` switches (and
  which card held the uplink) are not comparable across this line.
- **Boot-scan DISC beacons leave the first non-scout card** (`boot_home_card`
  in [`gs/src/main.cpp`](https://github.com/gilankpam/mabur-ground/blob/master/gs/src/main.cpp) at the time; renamed `boot_scout_card` by the
  2026-10-03 channel set below — same variable, same rule), not a
  hard-coded card 0. On an all-USB GS that is still card 0; with one USB
  card plus a relay the relay beacons on home while the USB card scans.

## 2026-10-03 — channel set: scanlog 5, link.home removed

Home channel + candidates is replaced by one shared channel set,
`radio.channels`, on both ends. A "home" channel no longer exists as a
concept: the drone parks on its remembered member (or the first) and only
ever moves on a GS proposal, a GS order, or an unconfirmed move back to
where it came from — never to a privileged fallback channel. Full detail:
[`docs/channel-select.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/channel-select.md).

- **`scanlog 5`.** Bumped from `scanlog 4`. The header line reshapes from
  `home=<n> candidates=<c1,c2,...> dwell_ms=<n> min_rounds=<n>
  enable=<0|1> cards=<n>` to `channels=<c1,c2,...> mode=<auto|pinned>
  dwell_ms=<n> min_rounds=<n> cards=<n>` — no `home=`, no `enable=`
  (`radio.scan.enable` is gone), a `mode=` token in its place. `C`/`D`/`K`
  record shapes are unchanged from
  `scanlog 4`. `M`'s reason vocabulary **loses** `split_home` and
  `reunite` — there is nothing to split from or reunite to any more — and
  keeps `commit`/`ack_override` plus the in-flight hop's
  `hop_lead`/`hop_follow`/`hop_withdraw`/`hop_one_card`. `H`'s kind
  vocabulary **gains** `boot_order`: the one-time boot hop placed through
  `HopController` while the boot pick is open, alongside the in-flight
  hop's `order`/`verify_fail`/`escape`. A `scanlog 4` or earlier
  recording's `M` lines may carry `split_home`/`reunite` and its `H` lines
  never carry `boot_order` — read both as what they were.
  **2026-10-04, marker unchanged:** `boot_order` is renamed `relocate`
  (any order moving the link to where it should live — the pin or the
  boot pick — after the link formed where the drone was found; only the
  pre-merge 2026-10-03 bench builds wrote `boot_order`, and flightreport
  reads both), `M` gains `link_found` (the link formed on the member the
  drone's ack was heard on), and the sideport's `scan.pick` is latched at
  the freeze instead of following the live op (before, it moved with
  every hop).
  [`tools/flightreport.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/flightreport.py) reads `scanlog 5` and still parses `split_home`
  out of an older-marker file.
- **Removed sideport key:** `link.home` (the configured home channel —
  there is no home to report). `link.channel` is unchanged: the live
  channel of the GS's TX card.
- **Removed GS config keys:** `radio.channel` as a bare number (home),
  `radio.scan.enable`, `radio.scan.candidates`, `radio.scan.home_window_ms`,
  `radio.scan.split_after_ms`, `radio.scan.home_margin`. **Removed drone
  config keys:** `radio.channel`, `radio.follow_gs`. **New, both ends:**
  `radio.channels` (the set, 1-8 members); GS only: `radio.channel =
  "auto"` (a string now, not a number) or a member to pin, plus
  `radio.scan.search_ms`/`op_window_ms`/`pick_margin`/`one_card_ms`/
  `max_ms`. No `RC_VERSION` bump — `Disc.op_channel`/
  `DiscAck.agreed_channel` and `Rcf.hop_ch`/`hop_epoch` are unchanged wire
  fields, now read over the whole set instead of a single home channel.
- **State files, new:** `/etc/mabur.channel` (drone), `/etc/maburgs.channel`
  (GS) — the remembered member, decimal text. Neither existed before this
  date; their absence on an older recording's device is simply "older
  build," not a fault.
- **[`tools/maburtop.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/maburtop.py):** drops the `h{home}` field; shows `scan.state`
  (now including `moving`, the boot pick's relocation in flight) and
  `scan.rounds`.

## 2026-10-04 — pin is static: `hop.enable` deleted, no more `would_` rows, sideport `hop.enable` gone

- `scan.log` `H` rows prefixed `would_` (shadow hops, `hop.enable = false`)
  appear only in sessions recorded before this date. `flightreport.py`'s
  HOP report still reads them and tags those rows `[SHADOW]`; no later build emits one.
- **Removed sideport key:** `hop.enable`. Pinned reads `scan.state == "off"`
  (so does a relay-only roster, which in auto is still reactive on its
  one-card path); the authoritative mode is the `scanlog 5` header's
  `mode=<auto|pinned>`.
- **Removed GS config keys:** `hop.enable`, `hop.scout_when_disabled`;
  `hop.verdict.busy_dbm`/`blocked_pct` are `radio.scan.busy_dbm`/
  `blocked_pct`. A session's `scanlog 5` header is unchanged
  (`mode=<auto|pinned>` already names the only mode knob).
- **Behaviour break for comparisons:** a pinned flight before this date
  could hop (and its `scan.pick` then disagreed with `link.channel`); after
  it a pinned flight never hops, and its `cards[i].dwell` stays `null`
  (no in-flight dwells). [`docs/channel-select.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/channel-select.md) "Which knob drives which
  piece".

## 2026-10-05 — CPE relay interference sweep/hop: scanlog 6

Relay protocol v4 (`../mabur-openwrt`) adds `SURVEY`/`SCAN`/`SCAN_RESULT`,
which lets a CPE510 relay card feed the in-flight hop verdict and the hop
ranker; full detail: [`docs/cpe510-relay.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/cpe510-relay.md) "Interference + hop on a
relay", [`docs/inflight-channel-hop.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/inflight-channel-hop.md) §2/§3/§8.

- **`scanlog 6`.** Bumped from `scanlog 5`: `D` gains a further trailing
  `<rx|->` (a relay sweep entry's rx % of the observe span; `-` for a USB
  dwell, which has no rx reading, or an invalid relay reading) — on top of
  `scanlog 4`'s `busy` column, so a `scanlog 6` `D` line has one more field
  than a `scanlog 4`/`5` one. `C`/`K`/`M`/`V`/`H` are unchanged by this
  bump. A relay sweep's `D` records come from the relay card (its `C`
  record's positional `chip` field reads `ath9k`), carry `in_session=1`
  and an `observe_ms` around 20 (the sweep's requested `observe_ms`,
  `kSweepObserveMs`) rather than the USB dwell's 5. [`tools/flightreport.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/flightreport.py)
  reads the new field
  (`load_scanlog`'s `D` branch); a `scanlog 5` or earlier file has no `rx`
  column and the parser reads it as `None` rather than misparsing the
  line.
- **New sideport keys:** `cards[i].relay` gains `tx_scan_drop` (owner `TX`
  frames the relay dropped mid-sweep) and `sweeps` (`SCAN`s this card has
  sent); `hop` gains `sweep_timeouts` (relay `SCAN`s that got no
  `SCAN_RESULT` before their request-derived timeout, cumulative per
  maburgs process; added in the final-review fix wave, same date) —
  [`docs/observability.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/observability.md). A recording before 2026-10-05 has none of the
  three; absent means "not recorded", not 0.

## 2026-10-06 — software NACK: RC_VERSION 15, T_NACK, feclog 3

Full detail: `docs/fec-nack.md`; bench records
`docs/findings/2026-10-05-fec-nack-spike.md`,
`docs/findings/2026-10-06-fec-nack-bench.md`. A **flag day**: `T_NACK`
(GS → drone) and the Telem growth (48 → 54 bytes) bump `RC_VERSION` 14 → 15.

- **`feclog 3`.** Episode rows gain an `rtx` column after `rec` (symbols the
  episode received via retransmit). `feclog 1`/`2` rows read as `rtx` 0
  ([`tools/flightreport.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/flightreport.py) pads them).
- **New sideport keys:** `link.nack` (cumulative `requests`, `repeats`,
  `syms_requested`, `tail_requests`, `filled`, `late_fill`, `wasted`,
  `dropped_deadline`, `suppressed`, `lead_skipped`, plus per-window
  `fill_pps`, `fill_ms` p50/p90/max, `settle_ms`, `late_ms_max`) — present
  only while `[link.nack] enable = true`; and `drone.nack`
  (`rx`, `retx_syms`, `retx_refused`, per Telem period). Absent means
  "older build or NACK off", not 0.
- **Comparing flights across it.** The NACK is repair-only: a symbol a
  retransmit filled still counts as loss for every ladder input (residual
  inputs use `abandoned + syms_retx`), so ladder behaviour is comparable.
  What moves is video-level damage — base truncations and fid gaps in
  `au.log`, abandoned base episodes in `fec.log` — which drop on a flight
  with the NACK on. Check `link.nack` presence before attributing a
  truncation-count change to RF.

## 2026-10-10 — slice salvage: salvaged AUs reach the glass

From 2026-10-10 maburplay (and the web GS) decode slice-salvaged AUs
(`kRecFlagSliceSalvaged`, `docs/slices.md`) instead of skipping the
damaged AU. Those frames now reach the glass and are timed, so the LAT /
e2e latency distribution during loss includes frames that before
2026-10-10 were skipped and never measured — typically the late ones
that waited out `gap_ms`. A latency tail that grew across this date is
not by itself a regression: compare flights across it knowingly, and
split by `au.log`'s salvage columns (`# aulog 5`) where it matters.

## 2026-10-10 — AU ring v4: slots published while they fill

`kAuRingVersion` 3 → 4 ([`gs/src/au_ring.h`](https://github.com/gilankpam/mabur-ground/blob/master/gs/src/au_ring.h), spec 2026-10-10-h265-slices
§6.2). SlotHdr byte 30 (`codec`, a constant 0x01 since 2026-10-10) is gone;
bytes 54/55/56 carry `state` (0 closed, 1 open, 2 aborted), `nslices` (0/1 =
whole AU) and `valid_len`; RingHdr offset 40 is `open_rec`. maburgs claims a
slot at the AU's first byte and readers may follow it while it fills. An AU
that outgrows its slot leaves an `aborted` slot and still counts
`dropped_oversize`. `ausniff.py`/`aucadence.py` read v4 only and count
closed records only. No recording format changes: `au.log` stays `aulog 5`
(it is written from the writer's own record meta, not the ring bytes), and
the ring itself is never recorded — an old ausniff against a new ring
refuses on the version.

## 2026-10-15 — `# aulog 6`: per-AU GS stamps

`au.log` gains columns 17–19, `t_last t_drain t_push` (mono µs). `t_last`
is the AU's last body arrival, the stamp the `maburgs au_tail:` stderr gauge
averaged over 5 s windows (the gauge is removed the same day); `t_drain`/`t_push` are core-thread stamps of the AU's
last-pushed fragment. Together they split each frame's
`t_complete − t_first` into the arrival span and the GS tail's queue wait,
batch + FEC work, and emit ([`docs/observability.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/observability.md)). Recordings up to
`aulog 5` carry only the combined figure, so a per-frame split is possible
from this date only. Every in-repo reader indexes the first columns
positionally and ignores the extra ones.

A bench session that a maburgs restart rejoined can hold rows of both
widths under the file's original marker: the marker is written when the
file is created, not when a newer binary appends. Key per-row on the
column count, not the marker, when reading such a file.


## 2026-10-24 — bundle ships low-power off and NACK on

The drone bundle sets `low_power.enable = false`: recordings from builds
that ship this no longer open with the disarmed low-power segment described
under 2026-09-20 — the ground phase runs at the full ladder bitrate and fps.
The GS bundle sets `[link.nack] enable = true`, so sideport `link.nack` and
the `retx` accounting class are populated from boot on these recordings
rather than only on a GS overlaid by hand. A recording that does open with a
low-power segment came from a drone config with the mode turned back on.

## 2026-10-31 — calibration over MAVLink: RC_VERSION 18, callog 4, scanlog 7

`maburcal` measures per width (20 and 40 MHz) and adds a capacity sweep;
its messages ride the MAVLink tunnel in the mabur dialect
(`docs/calibration.md`, `docs/mavlink.md`). A **flag day**: RC_VERSION
17 → 18 deletes the `T_CAL_CMD`/`T_CAL_RESULT` frame types (5 and 6, not
reused), and the drone config loses a key.

- **Walls before and after are different measurements.** Before
  2026-10-31 a run swept HT20 only, with LDPC and STBC off, coarse then
  fine, and one table flew at every width. From 2026-10-31 a run sweeps
  each width once at full resolution (20 frames per cell) under
  `radio.ldpc` and STBC on — which reads mcs5-7 far higher than the
  flags-off table (`docs/findings/2026-10-31-calibration-shortening-spike.md`)
  — and the drone swaps tables with the rung's width. A flight on a
  calibrated drone across this date flies different TX power on mcs5-7;
  date it before comparing range or loss.
- **Efficiency tables become measured.** `air_clock.efficiency_20/_40`
  were the reference unit's September bench numbers on every drone; a
  drone calibrated after this date carries its own, which moves the
  bitrate the formula commands at every rung. Compare bitrate and air
  share only within one table (the drone's `/etc/mabur.toml` at the
  time, or its `.pre-cal`).
- **Config.** The single wall table is REMOVED and fails boot; the
  per-width tables are optional (`power_mode = "offset"` needs one), each
  with a key recording the coding flags it was measured under (all of
  them removed again on 2026-11-27).
- **`callog 4`.** The `R` line gains `<ch> <pick> <ldpc>`; new `S` (sweep:
  seq, kind, width, param — scopes the rows after it to its width), `P`
  (capacity point) and `A` (apply outcome) records; `C` loses its leading
  phase field. Flag bits gain 64 `tx_bound`, 128 `lossy` and 256 `lost`
  (a capacity point under half delivered, not written); 32 `drift`
  is retired (no fine phase) and never reused, so a `callog 1`-`3` file
  may still carry it. A `callog 3` file found in the log directory is
  renamed `cal.log.callog3` by the new `maburgs`. `maburcal report` reads
  1-5; nothing else reads `cal.log`.
- **`callog 5`: capacity efficiency timed over the receive span.** A
  `callog 4` `P` row's `eff` is delivered bits over the commanded 2 s
  dwell, which reads high: the drone's TX queue keeps airing after its
  blast returns, so the air was busy longer than the dwell (a bench run
  read 1.00, clamped from 1.07, at 20 MHz mcs0 where the reference is
  0.93, and every point high). `callog 5` times each point over the best
  card's first-to-last receive span (`P` gains a trailing `span_ms`; flag
  512 `short_span` marks a point too short to time, which falls back to
  the dwell). The GS also listens through the last point's queued tail
  before closing a capacity sweep, so a `callog 4` file's last `P` row
  undercounts `recv_best` by that tail and its run's `mismatch=` counted
  the rest. Do not compare a `callog 4` `eff` with a `callog 5` one, nor
  trust an `efficiency_<bw>` table a `callog 4` run wrote; re-run the
  capacity sweep. A `callog 4` file is renamed `cal.log.callog4`.
- **`scanlog 7`.** `H` gains a trailing `<reason|->` (`cal` on the
  relocate a calibration run orders); `K` also closes a calibration
  measure round, with that round's scores. [`tools/flightreport.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/flightreport.py) reads
  the reason (as `None` on older lines).
- **New sideport key:** `link.cal{state, sweep, kind, bw, cell}`, present
  only while a calibration run owns the air ([`docs/observability.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/observability.md)).
  Absent before this date.
- **Drone stderr:** `cal_auth_rej=` on `maburd tx_send:` is gone; its
  successor is `cal_latch_drop=`, and a calibration frame failing its tag
  now counts in the `stats:` line's `mav … reject=`. The `mav` part also
  gains `cal_late=`: the closed run's trailing frames under its pair (its
  closing Abort's repeats), which on early builds of this date counted
  ~2 per run in `reject=` and raised `auth_reject`.

## 2026-10-31 — GS live config: ctllog 13, sideport `scan.pinned`

`maburgs` takes `set`/`get` on loopback UDP 8402 for a closed set of keys
([`gs/src/gs_config_apply.h`](https://github.com/gilankpam/mabur-ground/blob/master/gs/src/gs_config_apply.h)), so the link's ladder, static pin, channel
pin, NACK, MSP and debug-log switches can change without a restart.

- **`ctllog 13`.** No column change. A `set link.ladder` rebuilds the
  ladder controller and writes a fresh `ctllog 13 <header_info>` line into
  the same `ctl.log` (a swap is not a new flight); the rows after it index
  the new ladder, and a drone-restart rotation opens the next session's
  file on it. Read every row against the most recent header line above
  it — a `ctllog 12` file has exactly one ladder (a rejoined session's
  restated marker aside). [`tools/flightreport.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/flightreport.py) stamps each row with the
  ladder of the header above it (its DWELL rung labels and BW40 time read
  a pre-swap row on the old ladder); [`tools/bench/switchloss.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/bench/switchloss.py) already
  replaced its ladder on every `ctllog` line.
- **`E` reason `ladder_swap`.** The swap's rung re-entry is an
  `E <t_ms> 0 <idx> ladder_swap` line after the new header: from the new
  controller's rung 0 to the index the old rung landed on. `hop_restore`
  stays the in-flight hop's alone, so flightreport's hop rows (which pair
  `hop_restore` lines with hop orders within 5 s) never take a swap's
  re-entry for a hop's. No marker bump: the column layout is unchanged,
  and `ctllog 13`, the first marker under which a swap can happen, arrives
  with the reason on this date (as the `boot_order` → `relocate` rename
  kept `scanlog 5`). Pre-merge bench builds of this date wrote the
  re-entry as `hop_restore` from rung 0; flightreport reads the first such
  `E` after a mid-file header as `ladder_swap`.
- **`E` reason `unpin`.** A live `set link.static_mcs` back to adaptive
  re-enters the ladder: `E <t_ms> <from> <idx> unpin`, where `from` is the
  rung the ladder held before the pin (the link flew the pin, not that
  rung) and `idx` the rung with the pinned `{mcs, bw}`, else 0.
  flightreport's BW40 summary counts neither it nor `ladder_swap` as a
  promote. Pre-merge bench builds of this date had no unpin re-entry: the
  first tick after an unpin from a ladder rung above 0 logged a `timeout`
  demotion to rung 0 that no feedback loss caused.
- **Sideport `scan.pinned`** (bool): the live channel pin, which a `set
  radio.channel` moves. Absent before this build; the boot config's
  `radio.channel` is not the pin of a recording made after a live set.
- **The sideport follows the live config.** `link.ctl` (and its `ladder`
  and per-rung rows) follows the live ladder and the live static pin;
  `link.nack` the live `link.nack.enable`. A recording can switch between
  static and adaptive, or change ladders, mid-session: the GS config a
  session booted with is no longer proof of what every row flew.

## 2026-11-03 — hop detection is NHM occupancy only

`HopVerdict` classifies a window `interfered` only when `occupied` (the op
blocked for `hop.verdict.occupied_windows` consecutive windows with a busy
reading) and `blocked` in that window ([`docs/inflight-channel-hop.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/inflight-channel-hop.md) §2).
Before, `blocked` plus loss-type impairment, or loss plus `contended` /
`raised` without `fading`, also read `interfered`. No format marker moved:
`V` lines keep their columns, but the verdict column changes meaning — a
`V` line that read `interfered` on loss with foreign frames or FA reads
`unknown` from this build on, and the first `interfered` window of a jam
comes `occupied_windows` windows into it. The same build moves the
defaults: `radio.scan.blocked_pct` 50 → 30 (the `blocked` bit, and with it
`occupied`, the in-flight ranker's and the boot pick's blocked tiers and
the calibration pick, fire on less foreign airtime) and
`hop.verdict.occupied_windows` 7 → 5. `flightreport.py`'s HOP verdict
counts, its `blocked`/`occupied` evidence tallies and its onset → order
timing are therefore not comparable across the break; the other evidence
bits are unchanged.

## 2026-11-04 — hop verdict evidence terms retired: scanlog 9

`fading`, `contended` and `raised` were evidence-only bits even before the
2026-11-03 change above — they moved on a plain fade or a quiet neighbour
and never routed to `interfered` — and this build deletes them along with
the per-card RSSI trailing reference that fed `fading` and the
`hop.verdict.fading_drop_db`/`foreign_pps`/`fa_pps` config keys that fed
all three. `scan.log` bumps to `scanlog 9`: the `V` line's per-card block
drops its `drssi` field (10 columns → 9) and evidence bits 0x04/0x08/0x10
go unassigned. `VerdictCardIn::foreign`/`fa` are unchanged and still reach
the sideport's per-card `foreign_pps` and the in-flight ranker — only the
hop verdict's own use of them is gone. `scanlog <= 8` files still decode
under the old 10-field blocks and the old bit names
([`tools/flightreport.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/flightreport.py)'s `evidence_bit_tally`); a session's `blocked`/
`starved`/`occupied` counts are comparable across the break, `fading`/
`contended`/`raised` obviously are not.

A same-day follow-up drops `starved` (0x40) too — unlike the three bits
above, `starved` drove `impaired` on its own (zero own frames on every
valid card, or an AU-rate collapse against `hop.verdict.starved_frac`).
Detection is left entirely to `occupied` now: a jam that starves the link
without also filling NHM airtime for `occupied_windows` consecutive
windows reads `healthy` indefinitely. No further `scan.log` field or
marker change: `scanlog` stays at 9 and 0x40 is unassigned in it.
`starved_frac` and `VerdictLinkIn::au_count`/`starved` are gone;
[`tools/flightreport.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/flightreport.py) prints the `starved windows` tally only for
`scanlog < 9` rows.

A second same-day follow-up reuses 0x04 for `detected` — the detect route
([`docs/inflight-channel-hop.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/inflight-channel-hop.md) §2): a ring of `hop.verdict.detect_windows`
windows whose median foreign busy % is at least `detect_pct`, confirmed by
a loss-impaired window inside it, reads `interfered` well under
`blocked_pct`. Again no marker change: a `scanlog 9` file written before
this build never sets 0x04 (the `fading` bit went with the 9 bump), so
decoding it as `detected` is safe, and `flightreport.py` tallies it under
that name for every `scanlog 9` row. A file's verdict histogram is not
comparable with an earlier `scanlog 9` file's: a lossy run over
`detect_pct` that used to read `unknown` (or, lossy and blocked, waited
for `occupied`) now reads `interfered` once the ring's median crosses.
A GS restart rejoins the session directory, so a deploy session can hold
`scanlog 8` rows followed by `scanlog 9` rows in one file:
`flightreport.py` decodes each `V` row under the marker in force when it
was written, so 0x04 reads `fading` in the first and `detected` in the
second.

## 2026-11-04 — own airtime is delivery-scaled: `V` `own_air`, `energy.own_air_pct`

No marker change (`scanlog 9` stays). The per-card `own_air` field of a
`V` row, the sideport's `cards[i].energy.own_air_pct`, and therefore every
foreign-airtime figure derived as `busy − own_air` (the verdict's
`blocked`/`detected` reading, maburtop's `fbusy`, both rankers' op
reading, the calibration pick's op busy) change meaning: before this
build own airtime was rebuilt from the frames the card decoded; from this
build it is that figure scaled by the window's seq delivery
(`seq_expected / seq_received`), capped at 100 %
([`docs/inflight-channel-hop.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/inflight-channel-hop.md) §2). On a clean link with no loss the two
agree. Under a fade the old figure under-counts and the old foreign
reading inflates with the card's own frame loss — up to ~56 % on a card
decoding a third of our frames — which is what made session 0344's six
hops (`docs/findings/2026-11-04-fade-false-hops.md`). Verdict histograms
and `fbusy` traces from lossy windows are not comparable across the
break; a file's date against this page is the only way to tell which
figure it holds.

## 2026-11-05 — the GS's own NACK/MAV leave the per-card seq walk

No marker change. Before this build the aggregator diverted only the GS's
own RCF and DISC as self frames; its T_NACK and tagged T_MAV, heard
point-blank by the other card, entered that card's seq walk carrying the
GS's own seq counter. Roughly half the time that counter sat ahead of the
drone's mark, and the card's walk then read every drone frame as "behind"
for up to ~1.2 s: `cards[i].loss_pct` reads `null` (expected did not
advance) or understated, and the card's delivery-scaled `own_air` (`V`
rows, `energy.own_air_pct`) reads 0 while the card decodes normally, so
`busy − own_air` reads the card's whole busy airtime as foreign. Session
0347 holds 12 such stalls, each starting within one 200 ms sideport row
of a NACK request, and one false hop from them (599.8 s). From this build
those frames count in `self_pps` instead, and own airtime is also floored
at the decoded airtime ([`docs/inflight-channel-hop.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/inflight-channel-hop.md) §2). In older
files, a run of `loss_pct: null` on one card while its `pps` holds marks a
stalled walk, not lost video.

## 2026-11-27 — drone self-calibration of TX walls: RC_VERSION 20, callog 6

The drone now measures its own TX-power walls, per channel and width
(`docs/calibration.md`). Before this build the GS's power sweep measured
them (a receiver-side delivery count, one table per width for every
channel, verified by a parked pass) and wrote them into `/etc/mabur.toml`;
a wall figure from before and one from after are different measurements.
What changed for a recording or a comparison:

- **RC_VERSION 20.** The calibration messages change: SWEEP kinds are Wall
  and Capacity (power and verify gone) and SWEEP gains `channel`; ACK
  gains the refusals `bad_channel` and `bad_width`; SWEEP_DONE carries a
  Wall report; APPLY / APPLIED carry efficiency only (`docs/mavlink.md`).
  A drone and GS at different versions do not link.
- **Walls.** One curve per (channel, width) in `/etc/mabur.walls`
  (`maburwalls 1`; `maburwalls 2` from 2026-11-28, below), derived to
  walls at load; a wall figure is an EVM
  crossing on the drone's own PA A, not a delivery threshold at a
  receiver, and 20 MHz is measured on a 20 MHz tuning. Walls from the GS
  sweep and walls from the drone are not pooled. A channel and width never
  measured fly the chip's own table, not another channel's walls.
- **Config.** The per-width wall tables and their coding-flag keys are
  REMOVED and fail boot. Nothing converts them.
- **`callog 6`.** `C` (power cells) and `V` (verify) are no longer
  written; `S`'s kind is `wall` or `capacity` and its `param` is the
  measured channel for a wall sweep; `W` is `<bw> <channel> <anchor>
  <floor_evm_x10> <w0>…<w7>` as the drone reported it; new `X <seq> <token>
  <reason>` for a skipped sweep (which gets no `S`); the `R` line's `ldpc` is `-` when no ack was heard before the run's first record. The wall flag bits 1–16 are no longer
  written; capacity flags are as in `callog 5`. `maburcal report` reads
  `callog 1`–`6`. The sideport `link.cal` kind is `wall` or `capacity`.

## 2026-11-28 — walls from two probes: maburwalls 2

The drone's wall measurement hunts two probe indices, fits the PA's gain
curve to each and predicts the 25-point curve from the fits, where the
2026-11-27 build captured all 25 points (`docs/calibration.md`). No wire
change (RC_VERSION 20, `callog 6`). What changed for a recording or a
comparison:

- **Cache format `maburwalls 2`.** Lines are
  `<ch> <bw> <anchor> <p|w> <e0>…<e24>`: the `p|w` flag (parked, or a weak
  park whose thresholds are lowered 2.5 dB) is new. A `maburwalls 1` file
  reads as nothing measured (reason `version 1 (re-measure)`): every
  channel flies the chip's table until it is measured again.
- **The floor.** `floor_evm_x10` (`W` records) and the wall report's
  `floor` are, from this build on, the lowest point of a predicted curve,
  bounded by an assumed −27 dB listener floor. Before it they were the
  listener's measured floor, typically −30 dB or better. The two are not
  comparable, and the new one says nothing about the listener's health.
- **`wall_result` 3 (`floor too high`)** is no longer produced; a `W` or
  sideport result of 3 is from an earlier build.
- **Wall figures.** Walls from this build are typically 1–2 index steps
  lower than the 25-point sweep's for the same channel and width, and
  repeat within about 4 steps where the sweep repeated within about 1
  (`docs/findings/2026-11-28-wall-probe-fit.md`). Walls from the two
  builds are not pooled.

## 2026-12-29 — one block per packet: RC_VERSION 21

A video packet is one 21-byte header and one FEC block (before: a 13-byte
header and four blocks of 332 B, each with its own checksum), and each frame's
repairs cover only that frame. What changed for a recording or a comparison:

- **RC_VERSION 21.** Telem gains `igi_floor` (sideport
  `drone.radio.igi_floor`); recordings before it have no record of the drone's
  IGI floor. A drone and GS at different versions do not link.
- **Config.** The drone keys `fec.symbol_size`, `fec.window`,
  `fec.blocks_per_body`, `fec.flush_ms` and `radio.tx_threads` are removed.
- **Counts.** Every block or symbol count in `fec.log`, `ctl.log`,
  `probe.log` and the sideport counts packets: 4x lower than before.
- **Damaged packets.** They used to give up their good blocks. Now a packet
  that fails the radio's frame check is lost whole: `streams[].corrupt` still
  counts it, and `streams[].salvaged` and `salvage_only` are gone.
- **The ladder's loss.** With `link.exact_loss` (on by default) a frame more
  packets short than it has repairs is the loss, booked when the send order
  proves it. Before, and with the setting off or a relay card in the receiver,
  it is packets passing the decoder's horizon. `events.log`'s first line names
  the settings in effect.
- **Loss shape.** A frame is lost to shorter bursts than before, but a lost
  frame no longer weakens the next one.
- **Stream start.** Losses before the first source a decoder hears (at a
  join or a reset) are not counted.
- **Drone log.** The repair-cost line `maburd fec_worker sid=N: …` is
  `maburd fec sid=N: frame_end=… frame_end_us/rep=…`.
- Recordings from the two sides of the change are not pooled.

## 2027-01-02 — settings trimmed after the per-frame FEC change

Settings that did nothing, or were known weak, are removed. No wire change.

- **Drone config.** `fec.base_overhead` (the start overhead is 0.5),
  `air_clock.body_us`, `encoder.roi_threshold_kbps`, `encoder.roi_qp_low`
  and `encoder.roi_qp_normal` are removed. The drone no longer changes the
  ROI QP with the bitrate.
- **GS config.** `video.enh_skip_ms` and `link.fade.predict`, `rssi_db`,
  `snr_db`, `trigger_ms`, `min_rung` are removed; a file that carries them
  still starts.
- **No `fade` demotes.** The ladder no longer steps down on an RSSI + SNR
  drop: a `ctl.log` from here on has no `fade` reason, and every demote is
  measured loss. Compare demote counts across this date with that in mind.
- **Removed sideport key:** `link.ctl.counters.demotes_fade`.
  `link.ctl.fade.drssi` / `dsnr` stay as labels.
- **`events.log`.** The header is `eventlog 3`, without `enh_skip_ms`.

## 2027-01-02 — one loss source on the GS

With `link.exact_loss` (the default, off with a relay card) the GS reads
every loss number from the send-order loss record. No wire change.

- **Pre-FEC loss** (`link.pre_fec_loss`, `link.ctl.pre_fec_loss`, the `S`
  line's util columns in `ctl.log`) counts every settled packet,
  repairs included, and is booked within a millisecond of the next packet
  heard. Before, it counted sources only, 48 packets of the layer later.
- **Residual loss** (`link.residual_loss`, `link.attrib.residual_cur`,
  `link.layer_delivery_pct`, the `S` line's `resid` columns) is the
  undelivered sources of dead frames, booked when the frame is settled, and
  counts a frame no card heard. Before, it was booked 128 packets of the
  layer later and a frame nobody heard was only counted by the decoder.
- **Re-send requests** name packets anywhere in a dead frame; before, only
  within the newest 64 packets of the layer, so a large frame's early
  packets were never asked for.
- **`streams[*].abandoned`, `fec.log` rows** are still the decoder's: they
  now land when the frame leaves the loss record (64 frames later), not 128
  packets later. The op stamped on a `fec.log` row is the op at that time.
- **GS config.** `link.decide_on_loss` is removed (a file that carries it
  still starts): a newly lost frame is decided on at once whenever
  `link.exact_loss` is on.
- **`events.log`.** The header is `eventlog 4`, without `decide_on_loss`.
- Compare step-down timing and counts across this date with that in mind.

Same date, the ladder's small-sample rules (with `link.exact_loss`):

- **No settle wait after a change of MCS.** The 150 ms residual blank and
  the 300 ms `enh_settle_ms` gate apply only to a change that keeps the MCS.
  A step down right after a promote (`enh_residual`, `residual` within
  300 ms of the promote) is new in recordings from here on.
- **Util is read over at least 100 packets.** `link.ctl.pre_fec_loss`,
  `link.ctl.u`/`util_enh` and the `S` line's util columns are lower than the raw
  ratio whenever the 500 ms window holds fewer than 100 packets of the
  layer (low rungs, low frame rates, the first packets after a rung
  change). `link.pre_fec_loss` (the OSD LOSS row) is still the raw ratio.

Same date, the hop verdict (`scanlog 10`):

- **The `V` row drops `<recovered>`.** The verdict no longer reads FEC
  repairs (`hop.verdict.recovered_x` and `recovered_min` are removed; a
  file that carries them still starts). `flightreport.py` reads both
  shapes by marker; `recovered` is `None` on `scanlog 10` rows.
- **`impaired` (0x01) is rarer.** It was also set by a window whose repairs
  ran above 3x their 5 s mean at under 3 % loss. A `scanlog <= 9`
  recording shows more `unknown 01` windows than a `scanlog 10` one of the
  same air.
- **`link_loss_pct` in the `V` row** is the loss record's with
  `link.exact_loss`: all settled packets of the worse layer, repairs
  included, over at least 100 packets, booked as the packets are settled.
  Before, it was sources only, 48 packets of the layer late, with no
  minimum sample: low rungs read higher and later than now.

Same date, the drone's bitrate formula and queue shed:

- **`encoder.airtime_budget` changes meaning.** It was a factor on
  bytes × (1 + overhead) over the delivered rate; it is the share of the
  air the video takes with its packet headers, per-packet cost, repair
  rounding and probe (`docs/airtime-model.md` §1). The default moves from
  0.65 to 0.70. A drone file that sets the key keeps its number and gets
  the new meaning: 0.70 now commands about what 0.65 did at MCS 3-5.
- **`enc.cmd_kbps` per rung differs across this date.** At 60 fps and
  overheads 0.5 / 0.25, 20 MHz: MCS 5 about +2 %, MCS 2 −3 %, MCS 1 −6 %,
  MCS 0 −12 %; lower still at 90 and 120 fps, where the old formula did
  not read the frame rate at all. Air and latency numbers at low rungs are
  not comparable across the break.
- **`drone.congestion_shed` at low rungs.** The shed also fires when the
  queue holds 50 ms of air, not only at half the queue in packets: below
  about 29 Mb/s delivered it fires earlier than in older recordings.

Same date, the repair floor:

- **Frames carry at least 6 repairs at rungs that aggregate** (MCS 4+ at
  20 MHz, MCS 2+ at 40 MHz by default). Recordings from here on show more
  repairs per frame there whenever frames are small (low bitrate for the
  rung, high frame rate, a still scene): `fec.log` `r` and the repair share
  of `link.air_pct` rise, and dead enh frames (`events.log` `X` rows) after
  a short hit are rarer than before at the same rung.

Same date, the layer names (GS only, no wire change):

- **"s1" and "s3" are "base" and "enh".** The old names were the stream
  ids the two layers had before 2026-08-29.
- **GS config.** `link.s3_demote`, `link.s3_down_util` and
  `link.s3_settle_ms` are `link.enh_demote`, `link.enh_down_util` and
  `link.enh_settle_ms`. A file that carries an old name still starts, and
  the old key's value is not read: the new key takes its default.
- **`ctl.log`.** The header is `ctllog 14`. The `E` reasons `s3_residual`
  and `s3_util` are `enh_residual` and `enh_util`; no column moved.
  `flightreport.py` shows the new names for older recordings too.
- **Sideport.** `link.ctl.util3` is `link.ctl.util_enh`;
  `link.ctl.counters.demotes_s3_residual` and `demotes_s3_util` are
  `demotes_enh_residual` and `demotes_enh_util`; `link.rungs[]`'s `u3` and
  `resid3` are `u_enh` and `resid_enh`; the last event's reason strings
  follow `ctl.log`.
- The per-card `classes.s0` and `classes.s1` keep their names: those are
  the stream ids of today (0 base, 1 enh).
