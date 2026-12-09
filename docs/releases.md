# Releases, snapshots and PR builds

The drone firmware is built in this repo (`firmware/`) by
`.github/workflows/firmware.yml`, for both boards:
`ssc338q_fpv_openipc-urllc-aio` (RTL8812EU) and
`ssc338q_fpv_emax-wyvern-link-alpha` (RTL8812CU). One mabur commit gives
both images; each image's `maburd` is built from that commit.

## Three levels

| | built on | lands in | who can download | kept |
|---|---|---|---|---|
| **PR build** | labelling the PR `build-images` (each labelling is one build; a push does not rebuild) | the run's artifacts, listed by one bot comment on the PR (edited per build; same-repo PRs only, a fork PR's token cannot comment) | anyone logged in to GitHub | 14 days |
| **Snapshot** | a push to master that touches `drone/`, `common/`, `bundle/`, `firmware/`, `tools/release.py` or the workflow | the `snapshot` pre-release, replaced each time | anyone | until the next build |
| **Release** | a pushed `v*` tag | a permanent GitHub release, marked Latest | anyone | forever |

A newer labelling cancels the older build of the same PR, and a newer push the older build of master; a tag
build is never cancelled.

Files: `mabur-<version>-<board>-nor.tgz` (the sysupgrade image) and
`mabur-<version>-u-boot-ssc338q-nor-padded.bin` (`docs/flash-uboot.md`),
and, per board, the drone binary `mabur-<version>-<board>-maburd` with its
`.sha256` (the same stripped `maburd` the image carries, with the release and
board compiled in; the ground station pushes it to the drone over the radio),
where `<version>` is the tag, `snapshot-<sha8>` or `pr<N>-<sha8>`. Every
file name carries the version; there are no unversioned copies. Snapshots
are pre-releases and never Latest.

The drone updates over the radio (`docs/deploy.md` "Over-the-air update"),
not by `sysupgrade`. Each board's `customizer.sh` still sets the drone's
`upgrade` URL to `releases/latest/download/<board>-nor.tgz`, a file no
release carries: a plain `sysupgrade` then fails before writing anything,
where an unset `upgrade` would fetch upstream OpenIPC's image, which has no
`maburd`. To reflash from a release, pass the versioned image:
`sysupgrade -n --url=https://github.com/gilankpam/mabur/releases/download/<tag>/mabur-<tag>-<board>-nor.tgz`.

## Version rule

Releases are `v0.MINOR.PATCH`, starting at `v0.1.0`.

- **MINOR** when the drone↔GS contract changes: `RC_VERSION`, any `CAP_*`
  constant in `common/include/mabur/rc_proto.h`, the drone parameter table
  in `common/include/mabur/config_params.h` (rows added, removed,
  renamed or reordered), or a removed or renamed drone config key. It
  means "update the ground station with this drone".
- **PATCH** otherwise. It means "drop-in, no GS change".

The frozen handshake (`docs/link-pairing.md` "Frozen handshake") is
outside this rule: it never changes, so no release moves it.

`tools/release.py check <tag>` enforces the first three: it reads them at
the tag and at the previous `v*` tag and fails when only the patch number
moved over a change. The tag's workflow run runs it before building, so a
mislabelled tag publishes nothing. A removed config key leaves no constant
behind, so the check cannot see it: the PR that removes one says so, and
whoever tags reads the PRs since the last tag.

GS images are released from mabur-ground with the same minor: GS `v0.M.x`
pairs with drone `v0.M.x`, and a GS tag is refused until this repo has a
`v0.M.*` release with the same contract
([mabur-ground `docs/releases.md`](https://github.com/gilankpam/mabur-ground/blob/master/docs/releases.md)).

## Cutting a release

First write the release's section in `CHANGELOG.md` at the repo root, newest
on top:

```markdown
## v0.4.0

Full notes for the release page, with `###` headings inside the section.

**Changes**
- Short line the goggles menu shows
- Another short line
```

The section runs from its `## v0.4.0` heading (a space and a date may
follow) to the next `## ` line. Its `**Changes**` block is what the goggles
menu shows for this drone release: the `- ` lines after `**Changes**`, up to
the first blank line, so keep them short and put no blank line inside the
block. Commit the section to master, then tag that commit: CI reads
`CHANGELOG.md` from the tagged commit, so a section committed after the tag
is not seen.

```sh
git tag v0.4.0 <master-sha>
python3 tools/release.py check v0.4.0        # the same check the workflow runs
git push origin v0.4.0
```

If the check fails on GitHub: `git push origin :refs/tags/v0.4.0`, delete
the local tag, and tag the next minor instead. A published release is
never re-tagged; a mistake is fixed by the next number.

`check` refuses a section that is empty (a `## ` heading inside it ends it)
or has a `**Changes**` line without a `- ` line right under it: the online
menu would show an empty list. It warns (and still passes) when the tag has no
`CHANGELOG.md` section or the section has no `**Changes**` line at all; without a block the GS menu shows
no changes for the release.

The release notes are the `CHANGELOG.md` section, a `---` rule, then what
`tools/release.py notes` generates: the wire
contract (`RC_VERSION`, the caps, the parameter row count) and what changed
since the previous tag, the mabur, OpenIPC, kernel, devourer and U-Boot commits,
the sha256 of the kernel source, the toolchain and `ipctool` tarballs the
build downloaded, and each file's md5.

A published release's notes may be corrected with `gh release edit`, with the
same fix in `CHANGELOG.md` on master. Its `**Changes**` block is never edited
once a GS may have read it.

## What goes into an image

- **OpenIPC/firmware** at the commit in `firmware/openipc.ref`.
- **The kernel** at the `openipc/linux` commit each board's defconfig pins
  (`BR2_LINUX_KERNEL_CUSTOM_TARBALL_LOCATION`), not OpenIPC's moving
  `sigmastar-infinity6e` branch: that branch's next commit (an infinity6e
  device-tree change to i2c2's pad mux) loses video on about a third of
  boots on these boards.
- Moving either pin is a PR, flown on the bench (ten reboots, each with
  video) before it merges.
- The toolchain and `ipctool` are OpenIPC's rolling downloads, not pinned;
  their sha256 in the notes shows when they moved.
- **devourer** at the `third_party/devourer` pin (recorded in the notes);
  the GS builds the same commit through its mabur pin.
- **U-Boot** from `gilankpam/u-boot-sigmastar`, ref `mabur-fastboot`.
- **maburd** from the mabur tree the build runs in
  (`firmware/package/mabur/mabur.mk`, Buildroot `local` site), plus the
  overlay under `firmware/devices/`.

## Building locally

```sh
firmware/builder.sh ssc338q_fpv_openipc-urllc-aio      # on a FHS host
echo 'firmware/builder.sh ssc338q_fpv_openipc-urllc-aio' | nix-shell firmware/shell.nix   # NixOS
```

The image lands in `firmware/openipc/output/images/` with `build-info.txt`
naming what went in. The toolchain the build leaves in
`firmware/openipc/output/host/` is the one `tools/build-arm.sh` uses.
