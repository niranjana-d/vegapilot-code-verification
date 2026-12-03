# ESP32 bench results record

Copy this file for each test session. Keep the original blank template unchanged.

## Session identity

| Field | Recorded value |
|---|---|
| Date/time and timezone | |
| Operator / reviewer | |
| ESP32 board model and revision | |
| IMU / barometer / GNSS / compass exact module revisions | |
| RC receiver / telemetry / ESC exact models | |
| Wiring drawing revision and evidence | |
| Firmware source commit or snapshot ID | |
| ESP-IDF / compiler versions | |
| Build configuration and image hash | |
| Power source and test equipment IDs | |
| Ambient conditions (if relevant) | |

## Case record

Status values: `NOT RUN`, `BLOCKED`, `PASS`, `FAIL`.

| ID | Test | Status | Setup and verified configuration | Observed result / measured values | Evidence link(s) | Issue / retest reference | Reviewer |
|---|---|---|---|---|---|---|---|
| A1 | Unpowered wiring and short inspection | NOT RUN | | | | | |
| A2 | Logic-only boot and startup readiness | NOT RUN | | | | | |
| A3 | Reset, startup-failure, disarmed/safe output | NOT RUN | | | | | |
| B1 | IMU identity, sample validity, units and orientation | NOT RUN | | | | | |
| B2 | IMU timestamp, freshness, timeout and invalid data | NOT RUN | | | | | |
| B3 | Estimator initialization and finite attitude response | NOT RUN | | | | | |
| B4 | Barometer samples, timestamps and altitude response | NOT RUN | | | | | |
| C1 | GNSS/compass protocol, validity, fix and sample age | NOT RUN | | | | | |
| C2 | GNSS health, home eligibility and invalid/jump handling | NOT RUN | | | | | |
| D1 | RC channel mapping and range | NOT RUN | | | | | |
| D2 | RC loss, stale input, recovery and failsafe behavior | NOT RUN | | | | | |
| D3 | Telemetry framing, authorization, age and loss handling | NOT RUN | | | | | |
| E1 | Integrated health, estimator, logging and timestamp path | NOT RUN | | | | | |
| E2 | Controlled sensor/estimator fault response and recovery | NOT RUN | | | | | |
| E3 | Battery indication and scheduler-overrun response | NOT RUN | | | | | |
| F1 | ESC initialization with propellers removed | NOT RUN | | | | | |
| F2 | Mapping, direction, bounded signal, arm/disarm | NOT RUN | | | | | |
| F3 | Loss-of-command failsafe and emergency disconnect | NOT RUN | | | | | |

## Stop events and deviations

| Time | Event / unexpected behavior | Power disconnect action | Firmware/configuration state preserved | Investigation / retest |
|---|---|---|---|---|
| | | | | |

## Disposition

- Overall status: `NOT RUN` / `BLOCKED` / `PASS` / `FAIL`
- Open blockers and deviations:
- Evidence bundle location:
- Operator sign-off:
- Independent reviewer sign-off:
- Explicit statement: this record does not by itself authorize flight.
