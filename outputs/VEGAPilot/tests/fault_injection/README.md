# Deterministic fault injection

Build and run with a host C toolchain:

```powershell
cmake -S tests/fault_injection -B build/fault_injection
cmake --build build/fault_injection
.\build\fault_injection\vegapilot_fault_injection.exe
```

The runner injects the Phase 26 fault list at portable module boundaries and checks deterministic policy results:

| Fault | Injected boundary | Expected observed response |
|---|---|---|
| GNSS loss / delay | Sensor-health timestamps and `NOT_READY` | Stale status or fault on out-of-order sample |
| GNSS jump | Navigation local-radius limit | Reject as invalid data |
| Invalid GNSS | Sensor-health driver error | Fault after configured failure threshold |
| IMU timeout / invalid timestamp | Sensor-health freshness and timestamp validation | Stale or fault status |
| Estimator corruption | NaN IMU sample to EKF | Reject sample, increment rejection count, mark degraded |
| RC loss | Failsafe receiver-health input | Request RTL when guidance is available |
| Telemetry loss | AUTO-mode heartbeat/age inputs | Abort mission and request RTL |
| Battery warning / critical | Failsafe battery state | Report warning or latch critical RTL response |
| Actuator failure | Mode-exit readiness and actuator-health input | Latch no-safe-guidance response if guidance prerequisites fail |
| Actuator driver write failure | Mock actuator callback through the actuator-output owner | Return the write error, immediately request safe output, and retain the owner FAULT state; failed safe retry remains FAULT |
| Motor failure | Aggregated critical-control failure input | Latch critical response |
| Timing overrun | Scheduler completion timestamps | Escalate isolated → repeated → severe |
| Malformed MAVLink | Corrupted checksum byte | Reject frame and increment invalid-frame counter |
| Invalid mission / interrupted replacement upload | Mission transaction APIs | Discard candidate; preserve the previously committed plan, and keep empty when no valid plan exists |
| Parameter corruption | Invalid persisted snapshot | Flag storage fault and retain validated default |

These are policy-boundary injections, not hardware fault tests. Motor failure is represented through the existing aggregated critical-control flag because no motor-failure detector exists. The failsafe engine returns decisions; actuator output execution is not wired. The EKF currently rejects corruption and degrades, but has no aiding update or recovery validation. The runner does not demonstrate ESP32 timing, hardware behavior, or flight safety. A host compiler is required to execute it; the current environment has no discoverable CMake/compiler.
