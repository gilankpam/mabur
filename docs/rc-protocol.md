# RC protocol: how the drone and the GS talk

This page is the drone ↔ GS contract on one page: every frame on the air,
its bytes, who sends it and when, how a session forms, and which versions
can talk to each other. It is the map; each topic's detail lives on the page
it links to. A GS implementation that follows this page and the pages it
links can link with `maburd`.

The bytes are defined in `common/` (both sides build against it) and pinned
by the goldens in `tests/test_rc.cpp`. When this page and the code disagree,
the code is right and this page is the bug.

## Two kinds of traffic

| | Control (RC) frames | Data packets |
|---|---|---|
| What | discovery, the session, link feedback, telemetry, NACK, MAVLink | video (H.265, two SVC layers), the probe stream, MSP OSD |
| Direction | both | drone → GS only |
| 802.11 header | 24 B probe request, frame control `0x40 0x00` | 26 B QoS-Data, frame control `0x88 0x00`, No-Ack, TID 0 |
| Body magic | u16 `0x5243` ("RC") | u16 `0xF5C1` |
| PHY | HT MCS0, 20 MHz, on the primary of the channel | the ladder rung's MCS and width (`docs/link-adaptation.md`, `docs/bw40.md`) |
| Integrity | one CRC16-CCITT over the frame | the radio's own frame check (FCS), then FEC (`docs/airtime-model.md`) |
| Auth | SipHash-2-4 tag on most types (below) | none |

Both headers use broadcast addr1 `ff:ff:ff:ff:ff:ff` and addr2 = addr3 =
`57:42:75:05:d6:00`. A receiver drops a CRC-clean frame from any other
source address as foreign, takes the body at byte 24 for `0x40` and at
byte 26 for `0x88`, and ignores the trailing 4-byte 802.11 FCS. All
multi-byte fields are little-endian, so the RC magic is `43 52` on the air
and the data magic is `c1 f5`.

Code: the control header is built in `drone/src/control_frame.h` (drone) and
[`gs/src/dot11.cpp`](https://github.com/gilankpam/mabur-ground/blob/master/gs/src/dot11.cpp)
(GS); the QoS-Data header in `drone/src/radio_tx.cpp`.

## RC frames

Every RC frame starts with the same 4-byte prefix and ends with a u16
CRC16-CCITT (`mabur::crc16_ccitt`) over every byte before it:

```
u16 magic 0x5243 | u8 version (the sender's RC_VERSION) | u8 type | ... | u16 crc
```

| Type | Name | Direction | Size (B) | Tagged | Frozen | Cadence | Detail |
|---|---|---|---|---|---|---|---|
| 1 | RCF | GS → drone | 27 | session | no | every `link.feedback_ms` (code 100, bundle 50) in SESSION | `docs/link-adaptation.md`, `docs/tx-rx-timing.md` |
| 2 | DISC | GS → drone | 20 | key | **yes** | 20 ms while searching; 1 s keep-alive otherwise | `docs/link-pairing.md` |
| 3 | DISC_ACK | drone → GS | 26 | key | **yes** | one per DISC heard | `docs/link-pairing.md` |
| 4 | Telem | drone → GS | 60 | no | no | 1 Hz, plus one on session promote | below |
| 5, 6 | — | | | | | deleted (old calibration frames), never reused | |
| 7 | NACK | GS → drone | 21 + 8·n | session | no | on demand, at most one per poll | `docs/fec-nack.md` |
| 8 | `T_MAV` | GS → drone | 20 + len | session | **envelope** | on demand | `docs/mavlink.md` |
| 9 | `T_MAV_UP` | drone → GS | 20 + len | session | **envelope** | ≤ 1 per 50 ms with a published session; calibration replies and the update-only session unpaced | `docs/mavlink.md` |

Sizes are the RC body: prefix through CRC, without the 802.11 header or FCS.

### Version gating

- `rc::frame_type()` returns a frame's type only when its version byte is
  our `RC_VERSION` (21), else -1. Every **non-frozen** type is read through
  it, so an RCF, NACK or Telem from another version is dropped.
- `rc::frozen_type()` returns the type of DISC, DISC_ACK, `T_MAV` and
  `T_MAV_UP` at **any** version byte. Their parsers never read the version.
  The drone hands a `T_MAV` of another version to the MAV thread, which
  accepts it only under an update-only session ("Update-only session"
  below).
- `rc::is_foreign_rc_version()` lets an ingest path keep another version's
  RC frames off the video path and log that the peer is there.

### The tag

Tagged frames carry 8 bytes right before the CRC:

```
tag = SipHash-2-4(key, frame_bytes_before_tag ‖ u32 vrx_nonce ‖ u32 vtx_nonce ‖ u32 seq32)
```

The output is a u64, written little-endian. The key is the 128-bit link key
from `/etc/mabur.key` on both ends (`docs/link-pairing.md` "The key").

- **Key-tagged** (DISC, DISC_ACK): the context is all zero, because no
  session exists yet.
- **Session-tagged**: the context is the session pair plus a 32-bit
  sequence. For RCF that is its u16 `seq` widened by a locally kept wrap
  count; for NACK and MAV it is the frame's own u32 `counter`.

The tag sits at the frame's **structural** offset, worked out from its type
and length fields, never at `len - 10`. The type byte is inside the tagged
bytes, so a frame cannot verify as the other direction. `rc::verify_control`
is the only place a tag is checked.

Replay rules:

| Frame | Receiver accepts |
|---|---|
| RCF | `seq32` strictly above the session's last accepted |
| NACK, `T_MAV` | `counter` strictly above the last accepted under this pair |
| `T_MAV_UP` | each `counter` once, inside a 64-wide window per pair (the drone's two sending threads share one counter and can reach the air out of order) |
| DISC_ACK | its `seq` must echo a DISC the GS sent in the last 2 s |

### Byte layouts

Offsets in bytes. `tag` is 8 bytes; `crc` is u16.

**DISC** (frozen), 20 B
```
0 magic | 2 ver | 3 type=2 | 4 u32 vrx_nonce | 8 u16 seq | 10 tag | 18 crc
```

**DISC_ACK** (frozen), 26 B
```
0 magic | 2 ver | 3 type=3 | 4 u32 vrx_nonce | 8 u32 vtx_nonce | 12 u8 flags |
13 u8 channel | 14 u16 seq | 16 tag | 24 crc
```

- `flags`: bit0 = key mismatch. With it set, `vtx_nonce` is 0 and the tag
  is all zero. Other bits are reserved zero.
- `channel`: the channel the drone is tuned to (the primary of its pair).
- `seq`: an echo of the DISC's `seq`.

**RCF**, 27 B
```
0 magic | 2 ver | 3 type=1 | 4 u8 flags (0) | 5 u16 seq | 7 u8 profile |
8 u8 fec_overhead_base ×100 | 9 u8 fec_overhead_enh ×100 | 10 u8 probe_profile |
11 u8 hop_ch | 12 u8 hop_epoch | 13 u8 rec | 14 u8 idr_epoch | 15 i16 snr_off |
17 tag | 25 crc
```

**Telem**, 60 B (untagged)
```
0 magic | 2 ver | 3 type=4 | 4 u8 flags | 5 u16 tlm_seq | 7 u8 state |
8 u16 rcf_age_ms | 10 u16 rcf_seq_echo | 12 u64 pts_at_build | 20 u32 rcf_rx |
24 u16 cmd_kbps | 26 u32 txq_drops | 30 u16 txq_wait_max_ms | 32 u16 usb_fail |
34 u8 up_rssi[2] | 36 i8 up_snr[2] | 38 i8 soc_temp_c | 39 u16 cpu_busy_x100 |
41 u16 rx_own | 43 u16 rx_foreign | 45 u16 rx_crcfail | 47 u8 rec_status |
48 u16 nack_rx | 50 u16 retx_syms | 52 u16 retx_refused | 54 u16 chip_caps |
56 u8 width | 57 u8 igi_floor | 58 crc
```

- `state` is the drone's `RcAgent::State`: 0 BOOT, 1 RENDEZVOUS, 2 LINKED,
  3 FAILSAFE.
- `flags`:
  - bit0: failsafe shed;
  - bit1: auth reject (at least one GS → drone frame failed verification
    this period);
  - bit2: FC arm state known (an `MSP_STATUS` reply within 1.5 s);
  - bit3: `rcf_seq_echo` is valid;
  - bit4: congestion shed;
  - bit5: FC armed (never set without bit2). A change of either arm bit
    sends a Telem at once, outside the telemetry period;
  - bit7: low-power (disarmed) mode.
- `up_rssi` is raw: dBm = v − 110. `soc_temp_c` −128 and `cpu_busy_x100`
  65535 mean unavailable.
- `igi_floor` is the 40 MHz IGI floor the drone's radio holds now, the raw
  register value: the image's start (0x22 on the 8812EU, 0x26 on the
  8812CU) or the level the IGI floor watchdog raised it to, up to 0x35.
  A higher floor makes the drone hear a weak uplink less well.

**NACK**, 21 + 8·n B
```
0 magic | 2 ver | 3 type=7 | 4 u8 flags | 5 u32 counter | 9 u8 sid | 10 u8 n (1..4) |
11 n × { u32 first_seq | u32 bitmap (bit0 always set) } | tag | crc
```

**`T_MAV` / `T_MAV_UP`** (frozen envelope), 20 + len B
```
0 magic | 2 ver | 3 type (8 or 9) | 4 u32 counter | 8 u16 len (≤ 600) |
10 payload: one or more MAVLink 2 packets | tag | crc
```

The envelope is frozen; the MAVLink messages inside are not. The mabur
dialect (calibration, ids 60000–60005) and the parameter table are in
`docs/mavlink.md` and `docs/vtx-config-mavlink.md`.

### What RCF fields mean

An RCF is the GS's whole wish, repeated: every field is the standing
truth, sent in every RCF. Losing one costs nothing; the next carries the
same values. Events ride an **epoch** that changes once per event, so a
repeat is idempotent.

| Field | Meaning |
|---|---|
| `seq` | the GS's RCF counter (the tag's `seq32` and the link-RTT echo) |
| `profile` | the encode profile (rung) to run |
| `fec_overhead_base` / `_enh` | the FEC overhead per stream, ×100, clamped to 5–200 |
| `probe_profile` | the rung to probe; `0xFF` = no probe stream |
| `hop_ch` / `hop_epoch` | the channel the drone must be on; 0 = no order. A new epoch is a new order, and the drone checks it lands within `link.move_confirm_ms`. This is the **only** way a linked drone changes channel. |
| `rec` | the VTX recorder wish: bit1 "known", bit0 "on"; 0 = leave the recorder alone |
| `idr_epoch` | a GS-requested IDR: one paced IDR per change |
| `snr_off` | phase-lock steering in milli-fps, clamped to ±500 (`docs/phase-lock.md`) |

## Data packets (drone → GS)

Video, the probe stream and the MSP OSD share one packet: a 21-byte header,
then one FEC symbol of `symbol_size` bytes.

```
0 u16 magic 0xF5C1 | 2 u16 q_ms | 4 u16 enc_us | 6 u16 air_ms |
8 u8 stream id | 9 u8 flags | 10 u16 symbol_size | 12 u32 seq |
16 u8 window_len | 17 u32 repair_key | 21 symbol (symbol_size bytes)
```

- **Integrity.** The packet carries no checksum. The radio's frame check is
  the only one, so a receiver must not parse a packet its radio flagged as
  damaged. `symbol_size` ends the packet: a radio may hand it over with
  bytes after it.
- **Durations.** `q_ms` (queue wait), `enc_us` (encoder latency) and
  `air_ms` (air backlog when the frame arrived) are stamped at send time. 0
  means unknown.
- **Stream id**, low 7 bits:

| Value | Stream |
|---|---|
| 0 | video base layer |
| 1 | video enhancement layer |
| 4 | MSP DisplayPort OSD |
| 5 | probe stream |

Bit 7 (`kRetxMark`) marks a packet re-sent for a NACK.

- **Flags.** bit0 `kFlagRepair`: the symbol is a repair, not a source. bit1
  `kFlagFrame`: the packet describes its frame. A packet with any other bit
  set is refused.

`seq` is a source's own number, counted per stream, or the number of the
first source a repair covers. The last two fields depend on `kFlagFrame`:

| | `window_len` | `repair_key` |
|---|---|---|
| with `kFlagFrame` | `n`, the frame's source count, on sources and repairs alike | bits 16-31 the frame number, bits 8-15 this packet's index among the frame's sources (or among its repairs), bits 0-7 `r`, the frame's repair count |
| without, a source | 0 | 0 |
| without, a repair | how many sources it covers | the seed of its coefficients |

**Video** sets `kFlagFrame`, unless the layer's overhead is 0. The drone
(`common/include/mabur/uep_encoder.h`) sends a frame like this:

1. The frame unit is an 8-byte `FrameHdr` (`u16 frame_id | u8 flags | u8
   slice_rows | u32 pts_us`) followed by the Annex-B access unit.
2. It is cut into the fewest packets that hold it, all of one size. The
   largest symbol is 1384 B (`kVideoSymbolSize`), a 1405 B packet.
3. A frame of more than 128 packets goes out in parts of at most 128. On the
   wire each part is a frame of its own, with its own frame number and
   repairs.
4. The `n` sources leave in order, then the `r` repairs. One frame number
   counts across both layers, so numbers and indexes give the exact send
   order.

A source symbol is a `u16` length, a 6-byte FRAG header (`u16 seq | u16 idx |
u16 count`) and a chunk of the frame unit, padded with zeros to `symbol_size`.
A video repair covers its own frame only. The repairs are a Reed-Solomon code
over GF(256): any `n` of the `n + r` packets rebuild the frame. `n`, `r` and
the repair's index select its weights (`common/include/mabur/rs_fft.h`).

**MSP OSD** packets use a sliding window: a repair is a GF(256) combination of
the last `window_len` sources, its coefficients drawn from `repair_key` by a
frozen rule (`common/include/mabur/sw_wire.h`).

**Probe** packets carry the same header with no flag set, then a 9-byte probe
header and a fill computed from its `seq`
(`common/include/mabur/probe_wire.h`).

Detail: FEC overhead and packet sizes in `docs/airtime-model.md`; slices in
`docs/slices.md`; NACK and re-sends in `docs/fec-nack.md`.

## The session

A session is the pair (`vrx_nonce`, `vtx_nonce`):

- `vrx_nonce` is random for each GS process.
- `vtx_nonce` is picked by the drone for each new `vrx_nonce` it hears. A
  repeated DISC with the same `vrx_nonce` gets the same answer back.

Nothing is persisted on either end.

```
GS (BEACONING)                                   drone (RENDEZVOUS / FAILSAFE)
  DISC every 20 ms, on every searched channel ──►  verify tag (key)
                                              ◄──  DISC_ACK: vtx_nonce, channel, tagged
  verify tag + seq echo;
  same version  → SESSION, move cards to ack.channel
  other version → VERSION_MISMATCH (stop here)
  RCF every feedback_ms, session-tagged        ──►  first verified RCF promotes the pair
                                                    → LINKED, on the channel it already holds
                                              ◄──  video, Telem 1 Hz, T_MAV_UP
  keep-alive DISC every 1 s (same vrx_nonce)   ──►  same vtx_nonce back
```

The rules:

- **A DISC never moves the drone or links it.** It only gets an ack. The
  first RCF that verifies under the acked pair does the linking.
- **A channel change is always an RCF hop order.** The GS links wherever
  the drone is found, then relocates it with a hop order. The GS side is in
  [`docs/channel-select.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/channel-select.md).
- **Loss on the drone.** No verified RCF for `link.failsafe_ms` (3000)
  puts it in FAILSAFE and clears both sessions. Its next keep-alive DISC
  re-pairs it with a fresh `vtx_nonce`.
- **Loss on the GS.** No video for `link_lost_ms` (1000) drops SESSION
  back to BEACONING.
- **A restarted GS** brings a new `vrx_nonce`. A linked drone promotes the
  new pair on its first verified RCF without touching the current
  operating point, so a GS crash mid-flight keeps the rung.

### Update-only session

A GS at another `RC_VERSION` cannot link, but it can update the drone
(`docs/mavlink.md` "Over-the-air update"). The drone opens a separate
**update-only pair** for it:

- **Open.** A DISC whose tag verifies and whose version byte is not the
  drone's `RC_VERSION` is answered as always, and its acked pair
  (`vrx_nonce`, `vtx_nonce`) is also stored as the update pair. Every
  such DISC refreshes it; the GS repeats one every second.
- **Allowlist.** Under the update pair the drone accepts only the update
  lane's messages: `MABUR_IDENT_REQ`, `MABUR_UPDATE` and
  `FILE_TRANSFER_PROTOCOL` (the GS-to-drone ids; replies are
  `MABUR_IDENT`, `MABUR_UPDATE_STATUS` and the FTP ACK/NAK). A tagged
  frame carrying anything else is dropped whole and counted as
  `update_dropped=`; it is not an `auth_reject`, since it proves the GS
  holds the key. The counter rule is the `T_MAV` one (strictly above the
  last accepted under this pair).
- **Uplink.** Replies go out as `T_MAV_UP` tagged under the update pair,
  unpaced (no video to protect) when no session is published, and paced at
  `kMavUplinkMinMs` like the rest of the tunnel while one is.
- **Expiry.** The pair lapses 10 s (`RcAgent::kUpdateSessionMs`) after
  the last verified other-version DISC. The drone's other state is
  untouched: no op change, no retune, no LINKED entry.
- **Cleared** by the next normal promotion (the first RCF that verifies
  under a pair at our version), so a GS that is then updated and links
  leaves nothing behind.

GS states (`VrxState`):

| State | Meaning |
|---|---|
| BEACONING | searching |
| SESSION | linked |
| KEY_MISMATCH | a drone in range answers with flagged acks (another key) |
| VERSION_MISMATCH | a verified ack at another `RC_VERSION`; no RCF, NACK, MAV or video |

All four, with their entry and exit rules, are in `docs/link-pairing.md`
("Rendezvous, as built", "The GS's side of the handshake").

## Capabilities

Telem's `chip_caps` tells the GS what this drone build does. `maburd` sets
all four bits today.

| Bit | Name | GS use |
|---|---|---|
| `0x0001` | `CAP_FRAME_WIRE` | video bodies use the frame wire (`FrameHdr` + 6-byte FRAG); no GS reads it |
| `0x0002` | `CAP_TELEMETRY` | the drone sends Telem; display only |
| `0x0004` | `CAP_CALIBRATE` | calibration over the MAVLink cal lane; the GS refuses `maburcal start` without it |
| `0x0008` | `CAP_MAVLINK` | the MAVLink tunnel; logged once per session if missing, gates nothing |

The GS treats caps as unknown until the first Telem of a session
(`peer_caps_known()`).

## Versions: who can talk to whom

`RC_VERSION` (`common/include/mabur/rc_proto.h`, currently 21) is the wire
version. It is not the release version (`v0.MINOR.PATCH`,
`docs/releases.md`). Any `RC_VERSION` bump or `CAP_*` change is a minor
release.

Version 21 replaced the data packet: one header and one FEC symbol per
packet, with no checksum of its own ("Data packets" above). It also added
`igi_floor` to Telem.

| Drone \ GS | Same `RC_VERSION` | Different, both ≥ 19 | One side < 19 |
|---|---|---|---|
| Result | full link | the handshake completes; the GS shows `UPD?` / `version_mismatch` naming the side to update; no control link and no video | silence: before 19, DISC and DISC_ACK had other layouts |

**The frozen handshake** is the one compatibility promise. It covers:

- the 802.11 header of control frames;
- the RC prefix;
- DISC and DISC_ACK;
- the tag construction;
- the MAV envelope;
- the four mabur update messages (ids 60006-60009);
- the CRC.

These never change under any `RC_VERSION`, not even by appending; a new
need is a new frame type. `docs/link-pairing.md` "Frozen handshake" owns
the rule, and the goldens in `tests/test_rc.cpp` enforce it. Everything
else may change in any release.

## Changing the protocol

1. Change `common/`, and bump `RC_VERSION` with a one-line reason in the
   history comment in `rc_proto.h`. Retired type numbers are never reused.
2. Update the goldens and layout cases in `tests/test_rc.cpp`. A frozen
   golden failing means you broke the frozen handshake: undo it and add a
   new type instead.
3. Update this page and the topic page.
4. Open the mabur PR, saying "contract change: the next release is a minor
   bump". Then open the mabur-ground PR built against it with
   `-DMABUR_DIR`. mabur merges first; mabur-ground then moves its pin.
5. Deploy both ends (`docs/deploy.md`). Until both are swapped, the pair
   shows a version mismatch.

## Where the code lives

| Piece | mabur | mabur-ground |
|---|---|---|
| RC frames, tag, version gates | `common/include/mabur/rc_proto.h`, `common/src/rc_proto.cpp`, `siphash.*`, `link_key.*` | — |
| Data packet / FEC / fragments / frame header / probe | `common/include/mabur/sw_wire.h`, `rs_fft.h`, `frag.h`, `frame_wire.h`, `probe_wire.h`, `uep_encoder.h`, `uep_decoder.h` | — |
| MAVLink | `common/include/mabur/mav.h`, `third_party/mavlink/` | `gs/src/mav_tunnel.*` |
| Drone side | `drone/src/rc_agent.*` (session, RCF apply), `drone/src/maburd/rx_path.cpp` (RX callback), `agent_thread.cpp` (Telem), `real_actuator.cpp` (control TX), `drone/src/radio_tx.cpp` (data TX) | — |
| GS side | — | `gs/src/rendezvous.*`, `vrx_controller.*`, `aggregator.cpp`, `dot11.cpp`, `channel_core.*` |
