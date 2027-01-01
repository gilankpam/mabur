# Per-frame FEC: one block per packet, repairs inside their own frame

**Status:** built, then changed before release: the block-count setting described here (`fec.blocks_per_packet`) never shipped. Current behaviour: `docs/rc-protocol.md`, `docs/fec-nack.md`, `docs/airtime-model.md`.

Question: does one 1376 B block per packet, with repairs that cover only
their own video frame, lose fewer frames than v0.4.1 (four 332 B blocks,
repairs reaching across frames), at high rate and at the edge of the range?

## Method

RTL8812EU drone, two-card GS, channel 144, 40 MHz unless noted, 1080p60, 1:1
base/enhance, overheads 0.5 / 0.25. The GS dropped received packets on a
fixed, seeded schedule. The encoder was padded with filler so the link ran
at its full bitrate. Old arm: v0.4.1. New arm: this change on both ends. Both
carried the same bench-only patches (loss injection, filler). Three rounds,
the order swapped each round.

## High rate

3.6 minutes of loss per arm: 60 % ramped, 25 % and 45 % sudden fades of 2 s,
and 8 ms hits.

| per minute | v0.4.1 | new |
|---|---|---|
| base frames late or broken | 102.2 | 74.7 |
| freezes > 40 ms | 36.9 | 35.0 |
| freezes > 67 ms | 10.6 | 10.8 |
| freezes > 100 ms | 4.7 | 0 |

- Late or broken base frames were lower in all three rounds
  (107 / 88 / 113 against 72 / 70 / 83).
- Freezes over 67 ms are level overall but not alike: more with 8 ms hits
  (30 against 20) and the ramp (9 against 5), fewer in 45 % fades (6 against
  16). A few events per round, so read these as a direction only.
- Time frozen 2.5 % against 3.0 %. Damaged frames shown 0.16 % against 0.64 %.
- `maburd` CPU 27 % lower. The longest single frame in the encode thread rose
  from 6.6 to 9.0 ms: at one block per packet its repairs are built there and
  not in the FEC workers.

## Edge of the range

Ladder cut to MCS 0. Share of frames complete within 20 ms of the clean-link
median, base / enhance:

| | v0.4.1 | new |
|---|---|---|
| 10 % loss | 89.5 / 86.0 % | 95.4 / 93.1 % |
| + 60 ms dropouts | 82.7 / 77.2 % | 87.2 / 82.3 % |
| + 130 ms dropouts | 76.9 / 73.1 % | 83.5 / 80.7 % |
| + 270 ms dropouts | 72.4 / 67.3 % | 77.8 / 74.3 % |

The new arm was ahead in every row of all three rounds.

## Other checks

Unpatched builds, one run of 15-25 s each, no loss injected:

- Every access unit whole (1515 of 1515); base/enhance completion offset
  0.11 ms, against -0.24 ms on v0.4.1.
- `fec.blocks_per_packet` 1, 2 and 4, a 20 MHz ladder and disarmed low power:
  all climbed to the top rung with no probe lost.
- The drone restarted at 1, then 4, then 2 blocks under one running GS: video
  returned each time and `probe.log` carried the new count.
- Resident memory of `maburd`: 21 MB at 1 block, 16 MB at 2, 12 MB at 4.
- Update: GS on the new build with its v0.4.1 settings file, drone on the
  released v0.4.1. The GS logged the version mismatch and one line naming six
  ignored keys, sent the new `maburd` over the air, and video returned.

Not checked: the web GS, 100-120 fps at 40 MHz, and the goggles' `UPD?` text
by eye.

## Open: small frames overfill a 20 MHz link

MCS 0, 20 MHz, full bitrate, no loss. Base frame delay above the run's
fastest frame, p50 / max:

| fps | v0.4.1 | new |
|---|---|---|
| 60 | not run | 2.2 / 9 ms |
| 90 | 2.5 / 15 ms | 2.5 / 23 ms |
| 100 | 210 / 572 ms | 309 / 620 ms |
| 120 (two runs) | 3.7 / 16, 3.9 / 15 ms | 313 / 623, 353 / 622 ms |

At 120 fps the new arm also shed about 9 % of its enhance frames. Video and
repairs are each rounded up to whole packets, about one packet per frame
together, and the bitrate formula does not count it. At 100 fps the encoder
also overshot its target on v0.4.1 (3.5 against 3.1 Mb/s), so both arms fail.

Two ways out, neither built: count the rounding in the bitrate formula, or
split each frame evenly over shorter packets, which needs a scan for packet
lengths the radio drops.
