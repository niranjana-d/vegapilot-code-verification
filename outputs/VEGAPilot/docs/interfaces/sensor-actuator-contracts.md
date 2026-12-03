# Sensor and actuator contracts

## Sensor samples

Each sample carries its acquisition timestamp and an explicit `timestamp_valid` marker. A time value of zero is permitted; it is not a missing-value sentinel. Sample timestamps must come from the sensor/protocol acquisition event, never the scheduler invocation time.

Per-field `valid_fields` flags distinguish valid data from unavailable optional values. A successful read has at least one valid field; `VP_RESULT_NOT_READY` means no new sample is available and `VP_RESULT_DATA_INVALID` means no field is usable. The portable body convention is FRD (forward, right, down); IMU and compass drivers must apply a verified mounting transform before marking those vectors valid. Navigation vectors use local NED as required by the project brief. Drivers must not invent GNSS accuracy, fix-quality data, compass values, or other fields their verified hardware/protocol does not provide. GNSS position and velocity validity are independent. When marking GNSS horizontal or vertical accuracy valid, drivers must provide a finite positive estimate in metres according to the verified device contract; the portable fusion gate treats these as quality bounds only and does not assume they are standard deviations. If both GNSS accuracy fields are absent, the GNSS-to-EKF binding accepts the fix only when configured fallback variance is explicitly enabled; one-sided accuracy reports are invalid. Barometer altitude samples are positive-up for MSL, ellipsoid, or home-relative references; vertical EKF aiding converts only a reference compatible with the captured home. GNSS and barometer altitude carry explicit references so MSL, ellipsoid, home-relative, and local-NED values cannot be silently mixed. The portable sensor-health tracker enforces configured freshness and timestamp-order policy, records rejected-read status, and exposes a snapshot; platform drivers and the application still need to supply validated samples and a monotonic clock.

Each sensor has its own initialize/read vtable so compass, barometer, GNSS, receiver, and battery sources can be absent or replaced by deterministic test fakes independently. Callbacks are bounded, do not allocate dynamically, and readers clear the output structure before filling it. A successful read marks at least one usable field; unavailable optional values remain unmarked. An initialize result means only that initialization completed; it does not establish ongoing sensor health.

## Receiver samples

The receiver interface exposes normalized semantic axes after the driver applies configured channel mapping. A portable byte-level SBUS decoder is available; its caller supplies channel assignment, endpoint calibration, and the acquisition timestamp. UART framing, polarity/inversion, logic voltage, pin mapping, and live-driver wiring remain hardware-specific verification/configuration items.

## Battery samples

Voltage/current/consumed capacity and battery-state fields are independently optional. Driver-specific ADC scaling and configured low/critical thresholds are not encoded as guessed constants in this interface. `firmware/health/battery_health` requires caller-supplied pack-voltage bounds, warning/critical thresholds, recovery hysteresis, and freshness limits; it validates optional current/capacity values and maps stale or invalid measurements to unknown battery status for failsafe binding.

## Actuator commands

The portable motor command carries four finite normalized demands in `[0, 1]`. This range is an application contract only; it does not specify ESC signaling or idle/minimum behavior. The verified driver performs the conversion. Initialization must establish safe outputs; a disabled command and `force_safe()` request safe output. Invalid commands are rejected and reported, and must not be partially applied.

Only the authoritative actuator path may call the interface. `firmware/system/actuator_output` supplies a portable owner that gates enabled commands on the armed state, requests safe output while disarmed, and reasserts safe output after command, driver, or explicit failsafe arm-inhibit/disarm events. The owner must be zero-initialized; latched faults can be cleared only through its recovery API while an initialized mode runtime reports DISARMED. Controllers and other modules do not write motor outputs directly. Invalid commands return an error to the caller and never partially update an output frame. This owner is not bound to a verified driver, and no physical output implementation exists yet.
