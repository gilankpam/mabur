# Link pairing: the authenticated control plane

Spec: `docs/superpowers/specs/2026-10-01-link-pairing-design.md`
(gitignored; this page is the committed, as-built record). Hardware gate:
`docs/findings/2026-10-01-link-pairing-bench.md`.

The drone applies control only from a ground end that holds the shared
link key, and a recorded session cannot be replayed to it. Video, the MSP
OSD stream and drone telemetry stay in the clear and unchanged, so the
passive web spotter keeps working with no key at all.

## The key

Sixteen random bytes, kept in a **key file**, never in the TOML. One file
is the pairing: the same bytes on the drone, the GS, and (loaded into
local storage) the web page.

**File format** (`/etc/mabur.key`, same name on both ends):

```
# mabur link key, generated 2026-10-01
3f9a1c77e04b5d2290ab6ef1c8d34e5a
```

Exactly one token of 32 hex characters (case-insensitive); blank lines,
surrounding whitespace and lines starting with `#` are ignored. Anything
else (two tokens, wrong length, non-hex) is a boot failure naming the
file — never a silent fallback. One parser in `common/`
(`mabur::load_key_file`, `mabur::parse_key_text`, `mabur::parse_key_hex`
in `common/src/link_key.cpp`) serves the drone, the GS and the web core
alike.

**Config:**

```toml
[link]
key_file = "/etc/mabur.key"   # the pairing key; same file on the ground station
```

on both the drone (`bundle/mabur.default.toml`) and the GS
([`gs/bundle/maburgs.default.toml`](https://github.com/gilankpam/mabur-ground/blob/master/gs/bundle/maburgs.default.toml)). The GS alone also accepts an inline `[link] key = "<32 hex>"` — the web page's
overlay path ([`web/ui/src/lib/config.js`](https://github.com/gilankpam/mabur-ground/blob/master/web/ui/src/lib/config.js) builds it, [`web/src/web_main.cpp`](https://github.com/gilankpam/mabur-ground/blob/master/web/src/web_main.cpp)
`load_cfg` merges it into `link.key`). That parser is [`gs/src/config.cpp`](https://github.com/gilankpam/mabur-ground/blob/master/gs/src/config.cpp),
shared by the web core and `maburgs`, so `maburgs` itself also accepts
`[link] key` in its TOML (it overrides `key_file`); the daemons are meant
to use `key_file` and keep the key out of the config. `maburd` accepts
only `key_file`.

**Default key.** `mabur::kDefaultLinkKey` — ASCII `mabur-default-00` — is
compiled into all three builds. A daemon whose key file does **not
exist** (`ENOENT` only — an empty file fails the format above, and an
unreadable path, e.g. no permission or a directory, is a boot failure
`<path>: <strerror>`) uses it and logs one boot line; a
web page with no key loaded does the same. A fresh or wiped install links
out of the box; pairing is strictly opt-in. The default offers no security: every default install
pairs with every other.

**Fingerprint.** `mabur::key_fingerprint(key)`: `"default"` for the
compiled-in key, else the first two bytes of `SipHash(key, "mabur.key")`
as 4 lowercase hex characters. Never the key itself. Shown:

- in each daemon's boot log: `link: key <fp> (<source>)`, `<source>` the
  file path, `"default"`, or `"link.key"` (the GS's inline overlay);
- on the sideport as `link.key_fp`;
- in [`tools/maburtop.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/maburtop.py)'s link panel (`key <fp>` / `KEY MISMATCH`);
- beside the web page's Load/Clear buttons, with a `Key mismatch` status
  tag and `Drone rejects our link key (<fp>) — load the same mabur.key on
  both ends` when the drone is rejecting it.

Not on the OSD (no room, and the fingerprint alone doesn't help a pilot
mid-flight — see "Known edges").

## The wire

No frame carries a VTX id: the key is the identity. Every GS-to-drone
control frame carries an 8-byte SipHash-2-4 tag (`kTagLen`) right before
its CRC; of the drone-to-GS frames, DISC_ACK and `T_MAV_UP` are tagged,
Telem, video and MSP are not. DISC, DISC_ACK and the MAV envelope are
frozen ("Frozen handshake" below):

- **DISC** (GS to drone): `vrx_nonce` and `seq`, tagged over the frame
  bytes alone (no session exists yet — tagged with the key only).
- **DISC_ACK** (drone to GS): echoes `vrx_nonce` and `seq`, carries u32
  `vtx_nonce`, u8 `flags` (bit0 = `kAckKeyMismatch`, `0x01`) and u8
  `channel` (the channel the drone is tuned to), tagged with the key only.
  A key-mismatch-flagged ack carries `vtx_nonce` 0 and an all-zero tag:
  the drone cannot tag with a key it does not have.
- **RCF** (GS to drone): tagged over the frame bytes
  plus `vrx_nonce ‖ vtx_nonce ‖ seq32` (`TagCtx`) — session-bound, not
  just key-bound.
- **NACK** (GS to drone, `docs/fec-nack.md`): same session-bound tag, with
  the request's own `counter` as `seq32`. The drone accepts only a counter
  greater than the last one it accepted under the current pair
  (`RcAgent::check_nack` → `verify_session_tagged` +
  `accept_nack_counter`, on the RX thread); a tag or counter failure sets
  `auth_reject`, a parse failure does not.
- **MAV** (carries one or more opaque MAVLink packets): `T_MAV` (8) GS to
  drone, `T_MAV_UP` (9) drone to GS, one frozen envelope, always tagged.
  GS to drone uses the same session-bound `TagCtx` as NACK, with the request's own
  `counter` as `seq32` under the same accept-only-greater rule, on its own
  counter state (`RcAgent::check_mav` → `verify_session_tagged` +
  `accept_mav_counter`, on the MAV thread); a tag or counter failure sets
  `auth_reject`, a parse failure does not. Calibration rides MAV too (`docs/calibration.md`): a frame made
  entirely of calibration messages counts in a counter domain of its own
  (`cal_last_`) and may verify under the calibration run's pair after the
  session lapses ("Session and the nonces"). Drone to GS uses the same
  `TagCtx` with the drone's uplink counter as `seq32`; the GS takes each
  counter once inside a 64-wide anti-replay window per pair (`MavTunnel`,
  `docs/mavlink.md`).
- **Telem** (drone to GS): carries the drone's `chip_caps` (`CAP_*`) and
  `width` (the drone's live radio width) every period. Flags bit1 is `kTelemAuthReject`
  (`0x02`) — at least one control frame failed verification this
  telemetry period. (Bit1 was `radio_rx_ok` before the 2026-09-30 telem
  diet; a recording from before that date reads bit1 as the old meaning —
  `docs/data-provenance.md`.)

`rc::verify_control(buf, len, key, ctx)` is the one place a tag is
checked — on the drone, for DISC/RCF on the agent thread, for NACK on
the RX thread and for MAV on the MAV thread. It finds the tag at the frame's
**structural** offset, derived from the type (`DISC_LEN`, `DISC_ACK_LEN`,
`RCF_HEAD_LEN`, `kNackFixedLen + n * kNackEntryLen`, or
`kMavFixedLen + len16`), and recognises the frozen types at any version
byte (`rc::frozen_type`), the others only at ours (`rc::frame_type`). Never at
`len - 10`: on hardware the drone's RC body still carries devourer's
trailing 4-byte 802.11 FCS
(`Packet.Data`), and bytes past the CRC are ignored exactly as `parse_*`
ignores them. `common/include/mabur/siphash.h` + `common/src/siphash.cpp`
are the primitive — SipHash-2-4, 128-bit key, 64-bit output, no library,
builds unchanged for armv7/aarch64/WASM.

## Frozen handshake

A GS and a drone at different `RC_VERSION`s still find each other,
authenticate each other and see that their versions differ. For that, a
small part of the RC protocol is **frozen**: from `RC_VERSION` 19 on it is
parsed the same way under every version. It is the one exception to
mabur's "no compatibility policy" (`CLAUDE.md`) and sits outside the
release version rule (`docs/releases.md`). A frozen layout is changed
never — not by appending, not under a new version; a future need is a new
frame type. `tests/test_rc.cpp` pins it: the layout cases check every
offset by hand, `frozen_goldens` holds the bytes under a fixed key, and
`frozen_frames_parse_at_any_version` parses each frame with the version
byte at 0, 19 and 255. A failing golden is a broken peer, not a stale
golden.

### What is frozen

1. **Air framing of GS ↔ drone control frames.** A 24-byte 802.11 header
   with frame control `0x40 0x00` (probe request), addr1
   `ff:ff:ff:ff:ff:ff`, addr2 = addr3 = `57:42:75:05:d6:00`; duration and
   seq_ctl are free. The RC body starts at byte 24. Sent as HT MCS0,
   20 MHz, long GI, STBC, LDPC per config, on the 20 MHz primary of the
   channel. The header values are frozen because receivers read them: the
   GS drops any CRC-clean frame whose source is not that address as
   foreign, and moves the body to byte 26 for frame control `0x88` (QoS
   data, the video header)
   ([`gs/src/dot11.cpp`](https://github.com/gilankpam/mabur-ground/blob/master/gs/src/dot11.cpp)).
   The drone skips the 24 bytes unread. devourer's receive path filters in
   hardware only (`RXFLTMAP*` frame-type map and the `RCR` address-class
   bits, set at bring-up): by frame control type/subtype and receiver
   address class, both covered by the frozen probe-request / broadcast
   header; it does not filter on addr2/addr3.
2. **The RC prefix:** `u16 magic 0x5243 "RC" | u8 version | u8 type`. The
   version byte is the sender's `RC_VERSION`; for frozen types it is
   information, never a parse gate.
3. **DISC and DISC_ACK bytes**, at types `T_DISC = 2`, `T_DISC_ACK = 3`.
4. **The tag construction**, including which bytes and which context
   words are hashed.
5. **The MAV envelope:** type 8 (`T_MAV`) GS → drone, type 9 (`T_MAV_UP`)
   drone → GS.
6. **The CRC:** CRC16-CCITT (`mabur::crc16_ccitt`) over every byte before
   it; bytes after it (the 802.11 FCS) ignored.
7. **The four mabur update messages**, ids 60006-60009 (`MABUR_IDENT_REQ`,
   `MABUR_IDENT`, `MABUR_UPDATE`, `MABUR_UPDATE_STATUS`): id, name, field
   names and base fields. New fields come only as MAVLink 2 extensions;
   new enum values are allowed. `frozen_ota_goldens` in
   `tests/test_ota_mav.cpp` holds the bytes. They are what lets a GS
   update a drone of another `RC_VERSION` (`docs/rc-protocol.md` "Update-only session");
   the update FTP subset in `docs/mavlink.md` rides the standard
   `FILE_TRANSFER_PROTOCOL` message.

Not frozen: every other frame type and its contents (RCF, NACK, Telem,
video, probe, MSP), every other MAVLink message, and the timing and behaviour
around the frozen frames (beacon periods, keep-alive, the stranger rule,
the calibration lane).

### DISC and DISC_ACK

All fields little-endian.

```
DISC (GS -> drone), 20 bytes
  u16 magic "RC" | u8 ver | u8 type=2 |
  u32 vrx_nonce | u16 seq |
  u8[8] tag  = tag(key, bytes[0..10), ctx{0, 0, 0}) |
  u16 crc

DISC_ACK (drone -> GS), 26 bytes
  u16 magic "RC" | u8 ver | u8 type=3 |
  u32 vrx_nonce | u32 vtx_nonce | u8 flags | u8 channel | u16 seq |
  u8[8] tag  = tag(key, bytes[0..16), ctx{0, 0, 0}); all zero when flags bit0 |
  u16 crc
```

- `seq`: the GS's DISC counter; the ack echoes it.
- `flags` bit0 `kAckKeyMismatch`: the DISC's tag failed under the drone's
  key; `vtx_nonce` is 0 and the tag is zero. Other bits are reserved zero;
  a receiver ignores them.
- `channel`: the channel the drone is tuned to (the primary of its pair).
- No release version (`v0.M.P`) in either frame: a pair at the same
  `RC_VERSION` but different minors links normally. Release identity
  comes over MAVLink.
- The DISC_ACK's tag covers `vrx_nonce` (fresh per GS process) and
  `vtx_nonce`, so it is bound to one GS process without a session context.

### The tag

`tag(key, m, ctx) = SipHash-2-4(key, m ‖ u32 vrx ‖ u32 vtx ‖ u32 seq32)`,
output u64 little-endian, where `m` is every frame byte before the tag. Its
position is structural (by type and length fields), never `len - 10`.

Direction is structural, not hashed: every tagged type travels one way
only, and the type byte is inside the tagged bytes, so a frame of one
direction never verifies as the other. A keyless reader tells them apart
by type alone.

| Frame | Direction | Tag context |
|---|---|---|
| DISC | GS → drone | key only `{0, 0, 0}` |
| DISC_ACK | drone → GS | key only `{0, 0, 0}`; zero tag when key-mismatch flagged |
| RCF | GS → drone | session `{vrx, vtx, seq32}` (not frozen) |
| NACK | GS → drone | session `{vrx, vtx, counter}` (not frozen) |
| `T_MAV` (8) | GS → drone | session `{vrx, vtx, counter}` |
| `T_MAV_UP` (9) | drone → GS | session `{vrx, vtx, counter}` |
| Telem, video, probe, MSP | drone → GS | untagged |

### The MAV envelope

```
u16 "RC" | u8 ver | u8 type (8 = T_MAV, GS -> drone; 9 = T_MAV_UP, drone -> GS) |
u32 counter | u16 len | u8[len] MAVLink 2 packets (len <= 600) | u8[8] tag | u16 crc
```

Same layout both ways; only the type differs. The layout is frozen; the
MAVLink messages inside are not.

### In code

`rc::frozen_type(buf, len)` returns the type of a buffer carrying the RC
magic and one of the four frozen types, whatever its version byte, else
-1. `parse_disc`, `parse_disc_ack` and `parse_mav` never read the version
byte (`DiscAck::version` reports it), and `verify_control` verifies the
frozen types at any version. Every other type stays gated on our version
by `rc::frame_type()`, which returns -1 for any other version. The drone also takes a
`T_MAV` of another version, but only under an update-only session
(`docs/rc-protocol.md` "Update-only session"); `T_MAV_UP` goes out at our version.

## Session and the nonces

A session is the pair (`vrx_nonce`, `vtx_nonce`):

- `vrx_nonce` — the GS's own nonce, random per process start
  (`std::random_device` in `VrxRendezvous`'s constructor). Fixed for the
  life of the process; a restart is a new `vrx_nonce`, deliberately, so a
  restarted GS never inherits a stale session's seq position.
- `vtx_nonce` — picked by the drone, fresh per **new** `vrx_nonce` it
  hears (`RcAgent::fresh_vtx_nonce_`). A repeated DISC with the same
  `vrx_nonce` gets back the same `vtx_nonce` (keep-alive / lost-ack
  retry, harmless either way).

`seq32` is the RCF's 16-bit wire `seq` extended with a wrap count each
end keeps locally (the GS beside its own counter, the drone per session,
`RcAgent::Session::last_seq32`). A frame verifies only if its `seq32` is
strictly greater than the session's last accepted — the only surviving
replay is an RCF the GS sent moments ago that the drone missed on air and
an attacker resends before the next one lands.

**Session rules on the drone:**

- **Every exit from LINKED clears both sessions** (`current_` and
  `pending_`) — failsafe entry and the move-unconfirmed fallback alike
  (`RcAgent::clear_sessions_()`). A kept pair would leave every RCF the
  GS sent during an uplink fade replayable for the life of the process.
  Recovery is the GS's next keep-alive DISC: same `vrx_nonce`, so the
  drone issues a fresh `vtx_nonce`; the GS adopts it (newest wins) and
  re-tags. Until then its RCFs set `auth_reject` — at most one
  `beacon_keepalive_ms` (1 s); the loopback test measured 190 ms.
- **A calibration run keeps its pair.** Every calibration sweep outlasts
  `failsafe_ms`, so the drone clears its sessions inside every run. While
  a run is open, `RcAgent::check_mav` re-verifies a MAV frame that fails
  the published session under the **run pair** — the pair of the last
  accepted calibration-only frame — with a counter above that pair's
  calibration high-water mark. Only frames made entirely of calibration
  messages take that path; any other frame (a parameter set) is rejected
  whole and sets `auth_reject`, so the latch cannot change config outside
  a run. A run opens only from a SWEEP verified under the published
  session; a SWEEP that verifies only under the run pair and names another
  run is dropped. The GS tags a run's frames under the pair frozen when
  the run first commanded the drone. After the run closes, a
  calibration-only frame that still verifies under the run pair (the
  repeats of the GS's closing Abort) is dropped as `cal_late`, not an
  `auth_reject`: it proves the GS holds the key. Any other frame under the
  old pair, or one under no known pair, still sets `auth_reject`. Detail:
  `docs/mavlink.md` "Two counter domains and the run-pair latch".

## Rendezvous, as built

A DISC only ever elicits an ack — **no op, no retune, no LINKED entry**,
and the DISC proposes no channel, so the drone never moves on one: the ack
names the channel the drone is on and the GS follows it. DISC is a frozen
type: the drone answers it at any `RC_VERSION` byte (`rc::frozen_type`, in
`rx_callback` and `RcAgent::on_rc_frame`), so a GS of another version still
gets an ack carrying the drone's version. A foreign-version RCF is still
dropped by `rc::frame_type`, so such a GS is answered but never linked.
The first RCF that verifies under the acked pair is what actually links
the drone (`RcAgent::on_rc_frame` T_RCF: verify against `current_`, then
`pending_`; a `pending_` pass promotes it to `current_`, resets its
`seq32` tracker, calls `take_session_promoted()` true once).

Cold start:

1. GS beacons a tagged DISC every `beacon_period_ms` (20 ms) until the
   first accepted ack; in SESSION it sends one keep-alive DISC every
   `beacon_keepalive_ms` (1000 ms) in place of an RCF.
2. Drone verifies the tag (`rc::verify_control(..., cfg_.link.key,
   TagCtx{})`):
   - pass: pick or reuse a `vtx_nonce` for this `vrx_nonce`, store it as
     `pending_`, ack unflagged (`kAckKeyMismatch` clear), tagged under
     `link.key` with `TagCtx{}`;
   - fail: ack with `kAckKeyMismatch` set, `vtx_nonce` zero and an
     all-zero tag, set `auth_reject`. Nothing else changes.
3. GS (`VrxRendezvous::feed_disc_ack`): `vrx_nonce` must match ours.
   - unflagged: it must verify and answer a recent DISC ("The GS's side of
     the handshake" below); then, at our version, adopt the `vtx_nonce`
     (**newest verified ack for our `vrx_nonce` wins**), enter `SESSION`,
     start tagging and sending RCFs; at another version, `VERSION_MISMATCH`;
   - flagged: the stranger rule below.
4. Drone's first RCF under `pending_` verifies: promotes to `current_`,
   enters `LINKED` on the channel the drone already holds
   (`RcAgent::take_session_promoted()` still tells main to send its
   promote Telem). A channel change after that is a hop order in an RCF
   ([`docs/channel-select.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/channel-select.md)),
   which `link.move_confirm_ms` still guards.

Keep-alive DISC while LINKED: verified like any DISC, acked with the
*same* `vtx_nonce` already issued for that `vrx_nonce` — nothing else
changes. A *different* `vrx_nonce` while the drone is LINKED means a
restarted GS: a fresh `pending_` pair, promoted on its first verified
RCF without touching the current op (the existing op-thrash rule — a GS
crash mid-flight must not drop the drone to the bottom rung).

### The stranger rule, as implemented

The GS enters `VrxState::KEY_MISMATCH` when a flagged ack
arrives and the current flagged-only run (no unflagged ack since its first
flagged ack) satisfies BOTH:

- it is at least `VrxRendezvous::kKeyMismatchMs = 1000` old, and
- at least `VrxRendezvous::kKeyMismatchBeacons = 3` DISCs have gone out
  since its first flagged ack (`beacons_since_flagged_`, counted in
  `beacon()`).

In BEACONING (20 ms DISCs) the time term dominates: ~1 s. In SESSION the
DISCs are the 1 s keep-alives, so the beacon term does: ~3 s, the ack to
the third keep-alive after the first flagged one. That is what keeps a
foreign-key drone in range (it answers every DISC flagged, since with no
VTX id in the frames every drone answers) from tripping the state when one or two of
our own drone's acks are lost. Any unflagged ack resets both terms and,
if already in `KEY_MISMATCH`, leaves it immediately. In `KEY_MISMATCH` the
GS sends no RCFs (no cal either) and keeps beaconing, so a corrected
config on either end recovers without a restart on the other.

The held `vtx_nonce_` is **kept across `KEY_MISMATCH`**, not dropped.
Clearing it would
make our own drone's next same-`vrx_nonce` ack read as a brand-new
session, resetting the GS's `seq32` counter — and the still-LINKED drone
(`seq32` strictly increasing) would then reject every RCF under the
"old" `seq32` until failsafe tore the session down and rebuilt it. That
is worse than the stranger's few flagged acks `KEY_MISMATCH` exists to
flag in the first place.

### The GS's side of the handshake

The GS ([`gs/src/rendezvous.cpp`](https://github.com/gilankpam/mabur-ground/blob/master/gs/src/rendezvous.cpp),
[`gs/src/vrx_controller.cpp`](https://github.com/gilankpam/mabur-ground/blob/master/gs/src/vrx_controller.cpp))
reads every DISC_ACK through `rc::frozen_type`, so an ack from a drone at
any `RC_VERSION` reaches the rendezvous. Every RC frame, at any version,
is kept off the video path: another version's Telem or video never
refreshes the video-silence timer and never feeds the decoder.

**Ack verification.** An unflagged ack is acted on only if both hold:

- its tag verifies under our key (`verify_control(..., TagCtx{})`), and
- its `seq` echoes a DISC this process sent within the last
  `VrxRendezvous::kAckWindowMs` (2000 ms; the GS keeps the send time of
  its last 128 DISCs by `seq % 128`).

Anything else is dropped, never adopted. The seq window is what stops an
ack recorded earlier in the same GS process from rolling the GS back to a
stale `vtx_nonce` after the drone re-paired. Left open: a replay inside
the 2 s window, and one landing on the same `seq` after the u16 wraps
(about 22 min of 20 ms beacons) — both make the GS adopt a dead pair
until the next keep-alive re-pairs it ("Not defended").

**Version mismatch.** A verified unflagged ack whose version byte is not
ours puts the GS in `VrxState::VERSION_MISMATCH` and records the drone's
`RC_VERSION`:

- no RCF, NACK or `T_MAV` goes out and no session is adopted: the held
  `vtx_nonce` is not used and video does not re-enter `SESSION` from this
  state; the drone's video does not reach the decoder;
- the drone counts as found on the ack's `channel`: the channel search
  stops there; DISCs go out at the 1 s keep-alive cadence;
- the first verified ack at our version (an updated drone, or this GS
  restarted at the drone's version) leaves it for `SESSION`;
- with no verified other-version ack for three keep-alive periods
  (`VrxRendezvous::kMismatchKeepalives` × `keepalive_ms`, 3 s), it falls back to
  `BEACONING` and the channel search resumes: the mismatched drone has
  gone;
- an other-version ack is ignored (and counted, `VrxRendezvous::ignored_version_acks()`) while
  the GS has same-version proof of its own drone — a verified same-version
  ack or a same-version Telem within the last
  `VrxRendezvous::kPeerAliveMs` (2000 ms). A same-key spare drone at
  another version in range cannot take down a live session; a drone
  reflashed mid-session shows the mismatch up to ~2 s late.

Key mismatch outranks it: a flagged ack carries no tag, so it never
reaches the version check, and the stranger rule leaves
`VERSION_MISMATCH` for `KEY_MISMATCH` like any other state. The GS
surfaces it as `link.state = "version_mismatch"` and
`link.drone_rc_version` on the sideport, an amber `UPD?` in the OSD's
channel slot, `version_mismatch` / `drone_rc_version` in the web GS state,
and one `maburgs` line per entry naming the older end
(`drone RC <n>, GS RC <m>: update the drone` / `…: update the ground
station`).

### Restart cases (all RAM, nothing persisted)

- **Drone restart, GS running** (battery swap). Drone boots with no
  session; the GS's RCFs fail verification (`auth_reject` for about one
  Telem period). The keep-alive DISC (same `vrx_nonce`) arrives within
  `beacon_keepalive_ms`; the drone issues a fresh `vtx_nonce` and acks;
  the GS adopts it (newest wins) and re-tags; the next RCF verifies and
  links. ~1.1 s worst case — measured 990 ms in the loopback test below.
- **GS restart, drone running.** New process, new `vrx_nonce`, beacons;
  the LINKED drone acks with a new `vtx_nonce` as `pending_`; the new
  GS's first RCF promotes it, op untouched, video never pauses. Control
  resumes about a second after the GS restart, because the new GS sends
  no RCFs until it holds a `vtx_nonce`. The old session's tags are dead.
- **Both restart.** Cold start.
- **maburgs to phone takeover.** The second controller's first verified
  RCF steals the session. Running both controllers at once makes the
  drone flip between sessions and ladders and is unsupported (two GSs
  with different seq positions fight over the op point). Signature:
  sustained `auth_reject`.

## Not defended

Out of scope by design (the spec's threat model): jamming/DoS; a captured drone or a stolen
GS config leaking the key (change it); the browser's key storage, whose
security is the phone's lock screen; spoofed telemetry toward the GS
(Telem is untagged — can confuse a display, never move the aircraft);
confidentiality of anything (video/OSD/telemetry stay clear). A
key-mismatch-flagged DISC_ACK carries no tag, so anyone can forge one: a
forger can push the GS into `KEY_MISMATCH` (DoS), never into a session. **Same-key strangers**: with no VTX id in the frames, a nearby
default-key GS beaconing on the
same channel is answered exactly like our own GS — it only fails to win
a session because our GS's unflagged acks keep winning "newest wins",
not because the drone refuses it. It can thrash the drone's single
`pending_` slot (wasted work, not a session loss as long as our own
keep-alives keep landing). **A replayed unflagged DISC_ACK.** An unflagged
ack is tagged and must echo a DISC of the last 2 s, so a forged one is
dropped; a genuine one replayed inside that window, or on the same `seq`
after the u16 DISC counter wraps (~22 min), makes the GS adopt a dead
`vtx_nonce`: the drone rejects the RCFs tagged under it until
`failsafe_ms` (the drone's `[link] failsafe_ms`, 3000 ms in
`bundle/mabur.default.toml`) drops it out of LINKED, and the next
keep-alive DISC re-pairs — DoS, out of scope.

## Known edges

All self-healing.

- **Stranger + three lost acks.** A foreign-key drone in range plus
  three consecutive lost acks from our own drone (~3 s of keep-alives in
  SESSION) still makes the GS's flagged-only run look like a real
  mismatch and enter `KEY_MISMATCH` mid-session; it leaves on the next
  unflagged ack, same as any entry. One or two lost acks do not.
- **Promote Telem drains counters out of cadence.** The immediate Telem
  a session promotion sends is extra and off the regular period — it
  drains the drone's per-period counters early, shortening the next
  regular Telem's window. One short sideport sample per link-up, not a
  sustained effect.

## Observability

- Sideport: `link.key_fp` (`"default"` or 4 hex), `link.state` =
  `key_mismatch` / `version_mismatch` (else `session` / `beaconing`),
  `link.drone_rc_version` (the drone's `RC_VERSION` in `version_mismatch`,
  else null), `drone.auth_reject` (bool, this period). Three causes
  set `auth_reject`: a drone/GS restart or failsafe re-pair (one period,
  expected); two controllers fighting over the session (sustained); and a
  foreign-key GS in range — its DISCs fail the tag and set the bit every
  period while it beacons on our channel, even though our own link is
  fine.
- [`tools/maburtop.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/maburtop.py): `key <fp>` in the link panel; `KEY MISMATCH` in
  place of the link state when flagged; `AUTH!` beside the drone panel
  on `drone.auth_reject`.
- [`tools/flightreport.py`](https://github.com/gilankpam/mabur-ground/blob/master/tools/flightreport.py): `auth reject: N periods` — one period around
  a drone/GS restart is the expected transient; sustained means a bug,
  two controllers fighting over the session, or a foreign-key GS in range.
- Player OSD ([`gs/player/src/gs_compact.cpp`](https://github.com/gilankpam/mabur-ground/blob/master/gs/player/src/gs_compact.cpp)): `KEY?` in the `ch:` slot
  that otherwise shows the stale/searching channel state, and `UPD?` there
  in `VERSION_MISMATCH` — the two failures that would otherwise look like
  plain silence.
- `maburgs` stderr: one line on the `KEY_MISMATCH` edge (entry and
  exit) — `link KEY MISMATCH -- the drone rejects our tag; both ends
  need the same /etc/mabur.key (our key <fp>)` / `link key accepted
  (our key <fp>)`. `ctl.log` does not record it: KEY_MISMATCH is a
  rendezvous state, not a ladder-controller event.
- Web page: `Key mismatch` status tag, `Drone rejects our link key
  (<fp>) — load the same mabur.key on both ends` text. Spotter mode
  hides the key row and writes no overlay.
- Boot log, both daemons: `link: key <fp> (<source>)`, plus a
  `link: DEFAULT key in use ...; see docs/deploy.md 'Pairing'` line
  when `key_is_default`.

## The replay harness's session

`maburd --dry-run` (the host e2e scripts, `tests/integration/*.sh`) calls
`RcAgent::install_session_for_replay(1, 1)` so a file of RCFs built by
`tests/integration/mabur_rc.py`'s `pack_rcf(..., vrx=1, vtx=1)` verifies
without running a DISC exchange first. `mabur_rc.py` reads `RC_VERSION`
out of `common/include/mabur/rc_proto.h` itself, so a wire bump can't
half-land against a stale copy, and ships the same SipHash-2-4
implementation pinned against the reference test vectors
(`python3 tests/integration/mabur_rc.py` prints `ok`).

## In-process pair test

[`tests/test_link_auth_e2e.cpp`](https://github.com/gilankpam/mabur-ground/blob/master/tests/test_link_auth_e2e.cpp) is the only place both ends of the
rendezvous — a real `RcAgent` and a real `VrxController` — run against
each other on the host, stepped in 10 ms increments with a perfect air
link (no loss, no reorder, except where a case drops frames on purpose).
Five cases:

1. **Matching keys link within a second.**
2. **Mismatched keys** end in `KEY_MISMATCH`, zero RCFs, the drone never
   reaches `LINKED`, no operating point beyond the automatic BOOT
   default is ever applied, no retune, and `auth_reject` is set.
3. **A foreign-key stranger drone beside ours** never trips
   `KEY_MISMATCH`, not even for one ack — run with the stranger's ack
   first and with ours first, each with one of our drone's keep-alive
   acks dropped. Our drone stays linked; the stranger never links.
4. **A drone restart relinks through the GS's keep-alive DISC** — a
   fresh `RcAgent` against the same, still-running `VrxController`
   reaches `LINKED` within one keep-alive interval plus one RCF
   (measured 990 ms).
5. **An uplink fade past failsafe relinks through the keep-alive DISC**
   — GS-to-drone frames dropped for `failsafe_ms` + 300 ms while video
   keeps the GS in SESSION; an RCF captured during the fade and replayed
   after failsafe is rejected (`auth_reject`, still FAILSAFE); once the
   uplink returns the next keep-alive re-pairs under a new `vtx_nonce`
   (measured 190 ms after restore; bound one keep-alive + one RCF).
