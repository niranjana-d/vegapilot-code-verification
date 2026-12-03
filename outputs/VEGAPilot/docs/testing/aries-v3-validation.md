# ARIES V3 hardware validation plan

## Status and scope

**Phase 29 status: planned; hardware execution is blocked.** Phase 28 has not yet produced a verified local VEGA toolchain or official SDK build. There is no recorded ARIES V3 board identity, bench session, or hardware evidence in this workspace. This document defines the validation sequence; it is not evidence of a tested board or flight-ready autopilot.

The master brief requires ARIES V3 / VEGA ET1031 to be the sole processor for all flight-critical computation in the final NIDAR system. This plan validates the board and its verified software boundary. It does not authorize a flight test or activate the VEGAPilot control stack.

## Entry gates

Do not connect peripherals or load a test image until each applicable gate is recorded as `PASS`:

1. **Phase 28 toolchain gate:** official VEGA RV32 Tools and the `aries` VEGA SDK branch are installed on a supported Linux environment; their commit IDs and versions are recorded; the unmodified official sample build passes with full output and artifact hashes.
2. **Board identity gate:** exact board model/revision/serial markings are recorded and match the applicable official ARIES V3 product reference manual. Do not infer a V3 connector pin from a V2 document.
3. **Electrical gate:** the exact board manual and verified carrier/module datasheets establish the selected power source, voltage/current constraints, I/O levels, connector pins, reset/boot controls, and wiring. Any unresolved value blocks that connection.
4. **Image gate:** the test binary is identified by source revision and hash, and its behavior is bounded and non-flight-critical. Automatic arming and actuator commands are absent.
5. **Safety gate:** propellers are removed before any ESC or motor testing; the independent power disconnect is identified and checked before the actuator stage.

Use the official product reference manual for the exact ARIES V3 revision and the official SDK/board setup documentation. Where documents disagree or the board revision is unclear, stop and resolve it with C-DAC documentation/support; do not choose a convenient value.

## Staged board validation

Record each stage in the [results template](aries-v3-results-template.md). Keep the test image, wiring drawing, raw UART log, measurements, and photographs in an evidence bundle linked from the record.

### 0. Artifact and setup review

- Capture board identity and manual revision.
- Capture toolchain/SDK commit IDs, host distribution, compiler/linker versions, build command and log, and test ELF/BIN hashes.
- Review the exact sample/test image source and its observable behavior before programming.
- Record the serial adapter/cable and host serial device; use only settings established by the official documentation for the exact board setup.
- Keep ESCs, motors, and vehicle sensors disconnected for initial board bring-up.

**Pass:** the board, image, setup instructions, and operator are independently identifiable from the record.

### 1. Unpowered inspection

- Photograph both sides of the board and record silkscreen, revision, and serial/lot markings.
- Inspect connectors, jumpers, soldering, and visible damage with power disconnected.
- Confirm the intended board setup against the matching product manual. Do not probe unknown nets or short header pins.

**Pass:** board identity matches the selected documentation; no unresolved damage or setup discrepancy exists.

### 2. Power-on and boot observation

- Apply power only through a source and connector allowed by the exact board manual. Record source settings and measured board input current.
- Leave all external modules and actuators disconnected.
- Capture power/reset indications and the complete bootloader output through the verified serial connection.
- Repeat the documented reset sequence and check for consistent boot output.

**Pass:** no unexplained heating, reset loop, or unexpected output activity; bootloader is observable and repeatable. Compare measurements only with limits established by the applicable manual.

### 3. Official reference sample

- Build the official unmodified THEJAS32/ARIES sample in the checked-out SDK using its supplied build procedure.
- Confirm expected ELF/BIN/HEX/DUMP artifacts and preserve the link/map or size report available from that build.
- Load and run the sample only using the programming method documented for the exact board revision and boot-selection state.
- Capture the serial output and prove the sample's expected behavior. Then reset and confirm the documented recovery/boot behavior.

**Pass:** the official sample builds from recorded source revisions and executes with its expected observable output. Do not flash persistent storage unless the test specifically requires it and the exact manual procedure has been reviewed.

### 4. Minimal VEGAPilot portable probe

Only after Stage 3 passes, build a minimal program that calls a portable, non-hardware VEGAPilot module through the official SDK project structure. Keep SDK includes and startup code within the platform boundary. Inspect the ELF architecture, linked sections, memory report, and undefined symbols.

**Pass:** portable source compiles without SDK types leaking into its public interfaces; the SDK owns startup/linking; no unexpected undefined symbols or memory overflow appears. Record the exact target flags sourced from the official example, not reconstructed from memory.

### 5. Board peripherals

Test a peripheral only after its driver/API and the connector mapping have been verified against the exact checked-out BSP and exact ARIES V3 board documentation. Begin with a disconnected or current-limited load and a test image that cannot control motors.

For each supported, required interface, record:

- source example/API and BSP revision;
- connector and signal pins from the matching board manual;
- electrical levels and attached test fixture;
- operation, timeout/error, and reset results;
- measured timing or throughput and instrument setup where relevant.

Do not transfer a V2 pinout, general SoC peripheral list, or Arduino board menu setting into the VEGA SDK backend without verifying that it applies to this exact board and target software path.

### 6. NIDAR sensor and receiver wiring

This stage requires exact NIDAR component model/revision, verified electrical compatibility, an approved wiring drawing, and implemented drivers bound to the official BSP. The brief names the board and vehicle components but does not prove their electrical compatibility, wiring, pin assignment, bus configuration, or sensor orientation.

Keep actuators disconnected. Bring up one device at a time, recording identity/configuration response, raw and decoded samples, timestamps, health state, reset behavior, and response to disconnected/invalid data. Do not proceed with any device while its interface or input limits are unknown.

### 7. Actuator output — propellers removed

This is a separate powered test and remains blocked until the exact ESC/motor interface, board output pins, electrical levels, signal protocol/range, safe command bounds, power path, actuator mapping, and emergency disconnect are established from applicable hardware documentation and reviewed. Remove and verify removal of all propellers before connecting ESCs or motors.

Start from reset/disarmed state and verify safe output at boot, explicit arm, disarm, command loss, and emergency stop using appropriate isolated measurement equipment. Keep the flight-control path disabled. Never infer ESC or motor behavior from an SoC PWM capability listing. Stop immediately on unexpected output; disconnect power.

### 8. Resource and timing baseline

After stable reference and portable probes exist, record linker memory usage, stack allocation/observed margin using a verified method, execution time, scheduling behavior, and interrupt load for each included module. Test in the intended optimization/configuration and document the measurement method. Do not extrapolate host timing or datasheet clock speed into real-time readiness.

**Pass:** each reported metric has a method, artifact/log, target configuration, and reviewer. An unmeasured limit remains open.

## Exit criteria and boundary

Close each case with `PASS`, `FAIL`, `BLOCKED`, or `NOT RUN`, an evidence reference, and reviewer. A board-level pass does not establish sensor/actuator compatibility, closed-loop control, safety behavior, or flight readiness. Those require later end-to-end integration and controlled validation.

No processor other than ARIES may perform flight-critical work in the final NIDAR design. Host machines and debug tools are development instruments only. This project currently has no ARIES hardware results and does not claim a flight-capable target.

## Official references

- [ARIES V3 product reference manual (C-DAC)](https://vegaprocessors.in/files/ARIESv3%200_Datasheet_14-10-24.pdf)
- [ARIES V3 product page (C-DAC)](https://vegaprocessors.in/ariesv3.php)
- [General ARIES board setup guide (C-DAC VEGA documentation)](https://cdac-vega.gitlab.io/boardsetup/setup.html)
- [VEGA SDK installation guide](https://cdac-vega.gitlab.io/sdkuserguide/installing.html)
- [VEGA SDK build guide](https://cdac-vega.gitlab.io/sdkuserguide/building.html)
- [VEGA SDK target run guide](https://cdac-vega.gitlab.io/sdkuserguide/running.html)
