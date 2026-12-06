# MD Classic Controller firmware (MDCC)

Firmware for the MDCC adapter, connecting Mega Drive controllers to
Wii / NES/SNES Mini via the Wii extension protocol.

## Supported build

**Type S/C only.** Type L is not needed for the current MDCC release
process. Its existing conditional source remains in `src/main.cpp`,
but the build environment does not enable `TYPE_L`.

The last published firmware release is [2.0](https://github.com/iodumdev/mdcc-fw/releases/tag/2.0).
The build configuration on this branch does **not** itself constitute
a new tested firmware release.

## Build from source

Requirements: Python 3.11+, Git, and PlatformIO Core 6.2.0. The Atmel AVR platform is pinned to 5.3.0 in
`platformio.ini`. Install
PlatformIO Core and build from the repository root:

```sh
python -m pip install platformio==6.2.0
pio run -e mdcc
pio run -e mdcc -t size
```

The build produces `.pio/build/mdcc/firmware.hex` for **Type S/C**.

`WMExtention` is fetched automatically from its separately maintained
repository, pinned to the stable **2.0.1** tag in `platformio.ini`.
No local Arduino libraries directory is needed. The experimental
`WMExtention` TWI reliability branch is not used.

The AVR board is `ATmega8` with an explicitly configured **16 MHz**
clock, matching the Q1 crystal value shown in the MDCC schematic.
The historical fuse values **LFUSE = `0xDF`, HFUSE = `0xCB`** are stored
in `platformio.ini` and explained in [docs/fuses.md](docs/fuses.md).
These values have not been independently verified by hardware readback.
Normal builds and GitHub Actions do **not** write fuses.
A successful build alone does not establish hardware compatibility.

## Automated build

`.github/workflows/firmware-build.yml` builds exactly one environment:
`mdcc`. It uploads `mdcc-fw-type-sc.hex` as a GitHub Actions artifact
and reports memory usage. It does not program any hardware.

## Programming (Arduino as ISP)

The existing local AVRDUDE programming approach is preserved in
`platformio.ini`. Adjust `upload_port = COM3` and `upload_speed`
for your system and programmer before running:

```sh
pio run -e mdcc -t upload
```

**Flashing is not automated by CI.** The custom `avrdude.conf` and
the connected programmer are still required for local upload. Fuse
programming is a distinct, potentially disruptive operation and is **not**
performed by a regular build or upload; follow [docs/fuses.md](docs/fuses.md)
for precautions before intentionally programming fuse bits.

## Draft release workflow

After a firmware version has been tested on the intended hardware,
tag the approved commit using a tag beginning with `v` (for example
`v2.1.0`) and push the tag to GitHub. The
`.github/workflows/draft-release.yml` workflow will:

1. Build the **Type S/C** HEX from the tagged commit.
2. Package `mdcc-fw-<tag>-type-sc.hex` and `SHA256SUMS.txt`.
3. Create a **draft** GitHub Release, never automatically publishing it.

Review the generated HEX, release notes, license obligations and actual
device test results before manually publishing any release. The
`version 2.0` comment in `src/main.cpp` has deliberately not been
changed by this build-configuration update.

## Hardware status

- Build support is specific to the Type S/C firmware variant.
- The latest PCB revision from February 2024 has **not** been hardware
  tested; do not describe it as supported based on CI alone.
- Watchdog behavior, turbo functionality and the button scanning logic
  are unchanged. Any behavioral changes should be developed and tested
  separately from the build-and-release configuration.
