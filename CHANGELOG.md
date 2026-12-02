# Changelog

Each `## vX.Y.Z` section is written before that version is tagged and
becomes the top of its GitHub release. The `**Changes**` lines inside it, up
to the first blank line, are what the goggles menu shows for the drone
release: keep them short, `- ` bullets, no blank line inside the block. Use
`###` headings inside a section. Releases before this file:
https://github.com/gilankpam/mabur/releases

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
