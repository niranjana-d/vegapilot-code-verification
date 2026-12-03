# ARIES V3 toolchain integration status

## Phase 28 disposition

**Status: blocked before local toolchain installation and build verification.** This workspace is running under Windows. No VEGA compiler, VEGA Tools, VEGA SDK, or `make` executable was found in the current shell or in the checked standard install locations. A read-only WSL distribution query was denied by the environment, so the presence of a supported Linux environment could not be determined. No SDK source, compiler, BSP, startup code, linker script, peripheral API, or board pin definition has been copied into this project.

This phase has verified the official setup/build documentation and defined the evidence required to proceed. It has not verified any local toolchain artifact and does not claim an ARIES build.

## Officially documented setup path

C-DAC's VEGA SDK guide currently documents Linux hosts, specifically Ubuntu 18.04 and Ubuntu 20.04, and notes that VEGA GitLab access is required before cloning. The THEJAS32/ARIES path is:

1. Obtain access to the official `cdac-vega` GitLab group.
2. On a supported Linux host, clone `vega-tools-rv32` and run its documented `setup-env.sh`.
3. Clone `vega-sdk`, check out the `aries` branch, and run its documented `setup.sh`.
4. Build the untouched official `examples/uart/hello_world` project using its supplied Makefile. The SDK guide says a successful build emits ELF, BIN, HEX, and DUMP files in the sample's `build/` directory.
5. Record the source commit IDs, tool versions, host OS, full build log, and artifact hashes before integrating project code.

Follow the current official guide if its instructions change. Do not treat Windows, WSL, another Ubuntu release, or a third-party IDE/project generator as supported until the official requirements and a reproducible build verify it.

## Verified toolchain facts

- The official SDK repository has a documented `aries` branch for THEJAS32/ARIES.
- The official tools repository is the RV32 toolchain package; do not use the RV64 package for this target.
- The documented SDK is Makefile-based for sample builds and produces inspectable ELF/BIN/HEX/DUMP artifacts.
- C-DAC describes the ecosystem as including a RISC-V compiler/linker/assembler, BSP startup files and peripheral drivers/APIs, and GDB/OpenOCD debugging support.
- Official documentation describes VEGA ET1031 as RV32IM. Use the exact official sample build configuration as the reference; do not invent `-march`, `-mabi`, linker, memory, startup, or section flags for VEGAPilot.

These facts establish a documented upstream path; they do not establish that a particular downloaded commit, SDK package, ARIES V3 board revision, debugger, or peripheral mapping has been validated here.

## Verification record required to unblock

Fill and review this record before creating an ARIES build target:

| Item | Required evidence | Result |
|---|---|---|
| Host | Exact Linux distribution/release and architecture | Not verified |
| VEGA Tools | Official repository URL, commit ID, setup log, compiler/linker/assembler/debugger versions | Not installed |
| VEGA SDK | Official repository URL, `aries` branch commit ID, setup log and license | Not installed |
| Reference build | Untouched official `hello_world` sample, command, full log, ELF/BIN/HEX/DUMP artifacts and hashes | Not run |
| Debug/upload | Exact ARIES V3 board revision and official procedure; successful proof only after board is available | Not verified |
| BSP inventory | Startup files, linker script, supported peripherals, APIs, build variables, examples, and applicable board mappings from the checked-out SDK | Not inspected |
| Portable probe | After reference build passes, compile a minimal VEGAPilot portable module without including SDK headers | Not run |
| Memory/ABI | ELF architecture/ABI, section report and memory limits based on official board/SDK evidence | Not verified |

Preserve generated build outputs outside source control unless project policy explicitly requires otherwise. Do not commit vendor toolchains or SDK trees. Record SDK/toolchain licenses and pinned revisions before any redistribution or CI setup.

## VEGAPilot integration boundary

Until the verification record is complete:

- Keep `firmware/platform/aries_v3` as documentation only.
- Keep application/control headers and source free of VEGA SDK includes and symbols.
- Do not add a linker script, startup implementation, peripheral adapter, guessed compiler command, or `configs/aries_v3` values.
- Do not infer ARIES V3 pin mappings from ARIES V2 or another board revision.
- Keep all NIDAR flight-critical computation assigned to ARIES; any development host may build or inspect artifacts only, not participate in runtime flight control.

After the official sample builds, add a reproducible, SDK-native target integration in a separate step: first compile portable modules, then add board support/startup, then one verified HAL service at a time. Require a build log and link/map inspection at each step. Hardware drivers and flight-control activation remain later validation work.

## Official sources

- [VEGA SDK installation guide](https://cdac-vega.gitlab.io/sdkuserguide/installing.html)
- [VEGA SDK project build guide](https://cdac-vega.gitlab.io/sdkuserguide/building.html)
- [VEGA SDK target run guide](https://cdac-vega.gitlab.io/sdkuserguide/running.html)
- [C-DAC VEGA ecosystem overview](https://vegaprocessors.in/ecosystem.php)
- [VEGA processor documentation index](https://cdac-vega.gitlab.io/)
