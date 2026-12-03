# ARIES V3 hardware validation record

Copy this file for each board/test session. Do not fill in measurements from datasheets or expected values; record observed values and cite the source for limits.

## Session identity

| Field | Recorded value |
|---|---|
| Date/time and timezone | |
| Operator / independent reviewer | |
| Board model, revision, serial/lot markings | |
| Matching board-manual title/revision | |
| VEGA Tools repository commit and versions | |
| VEGA SDK repository branch/commit | |
| Host OS/distribution/release | |
| Compiler/linker/debugger versions | |
| Test project source revision | |
| Build command and full log location | |
| ELF/BIN/HEX hashes and link/map/size artifacts | |
| Power source, adapter, instruments and IDs | |
| Wiring drawing and revision | |

## Gate and test record

Status: `NOT RUN`, `BLOCKED`, `PASS`, `FAIL`.

| ID | Test | Status | Verified setup/source | Observed results | Evidence links | Reviewer |
|---|---|---|---|---|---|---|
| G1 | Official toolchain and SDK reference build (Phase 28) | BLOCKED | | | | |
| G2 | Board revision/manual match | NOT RUN | | | | |
| G3 | Electrical compatibility and wiring review | NOT RUN | | | | |
| G4 | Test image review and hash | NOT RUN | | | | |
| 1 | Unpowered inspection | NOT RUN | | | | |
| 2 | Power-on, bootloader output and reset repeatability | NOT RUN | | | | |
| 3 | Official SDK sample execution | NOT RUN | | | | |
| 4 | Portable VEGAPilot probe, ELF/link/map inspection | NOT RUN | | | | |
| 5 | Verified peripheral API tests | NOT RUN | | | | |
| 6 | NIDAR sensor/receiver integration | NOT RUN | | | | |
| 7 | ESC/actuator test with propellers removed | NOT RUN | | | | |
| 8 | Memory/timing baseline and measurement review | NOT RUN | | | | |

## Measurements and deviations

| Time | Test ID | Measurement or event | Instrument/method and applicable limit source | Evidence | Deviation/issue |
|---|---|---|---|---|---|
| | | | | | |

## Disposition

- Overall status: `NOT RUN` / `BLOCKED` / `PASS` / `FAIL`
- Failed, blocked, and not-run cases:
- Issues and retest links:
- Evidence bundle location:
- Operator sign-off:
- Independent reviewer sign-off:
- Flight authorization: **Not granted by this record.**
