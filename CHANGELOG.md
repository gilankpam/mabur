# Changelog

Each `## vX.Y.Z` section is written before that version is tagged and
becomes the top of its GitHub release. The `**Changes**` lines inside it, up
to the first blank line, are what the goggles menu shows for the drone
release: keep them short, `- ` bullets, no blank line inside the block. Use
`###` headings inside a section. Releases before this file:
https://github.com/gilankpam/mabur/releases

## v0.4.0

A minor release: the GS now sets the drone's radio width. **Contract
change** (a new drone parameter, `RADIO_WIDTH`): pair it with GS v0.4.x.

### Highlights

- **Radio width follows the GS's ladder.** The drone's `[radio] width` is
  now the MAVLink parameter `RADIO_WIDTH`. The GS sets it to the width its
  ladder needs, and the drone retunes in place (about 250 ms). With an
  all-20 ladder the drone now sits at 20 MHz instead of 40, so its uplink
  (RCF, NACK, MAVLink) is no longer exposed to a busy secondary channel.
  (#157)
  - `radio.width` defaults to 20. A set to 40 is refused when the drone's
    channel set can't fly 40.
  - A 40 rung on a 20-tuned drone flies that MCS at 20.
  - The set is written to `/etc/mabur.toml`, so the drone boots at its
    last width.

### Upgrading

- Upgrade the drone and the GS together: Firmware › Drone, then
  Firmware › Ground station. A v0.3.x GS can't set the width.

**Changes**
- Radio width set by the GS from its ladder
- Default width 20 MHz

## v0.3.1

A patch release: the drone reports the flight controller's arm state, for
the GS's record on arm. Drop-in for any GS v0.3.x.

### Highlights

- **FC arm state in telemetry.** With `msp.enable` on, the drone polls the
  FC's `MSP_STATUS` at 2 Hz and sends the arm state to the GS; an arm or
  disarm goes out at once. GS v0.3.1 uses it to start and stop recording.
  (#151, thanks @mikecarr)
  - The state reads "unknown" when the FC hasn't answered for 1.5 s, so the
    GS never takes a silent FC for a disarm.

### Upgrading

- From the goggles: Firmware › Drone.

**Changes**
- FC arm state for record on arm (needs msp.enable)
