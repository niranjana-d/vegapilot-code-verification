# Manual control mapping

`firmware/control/manual_control` converts one matching, fresh, healthy receiver snapshot and sample into bounded roll/pitch angle, yaw-rate, and normalized-throttle setpoints. The mapper applies caller-configured axis signs, deadband, expo, angle/rate limits, and throttle endpoints. It rejects missing fields, mismatched timestamps, unhealthy or stale snapshots, receiver failsafe, and out-of-range stick values.

This is a portable command mapper. Receiver channel assignment, endpoint calibration, mode selection, setpoint routing through attitude/altitude controllers, and actuator output remain application/platform integration work. No aircraft limits or throttle calibration are selected by this module. Host test source covers mapping bounds and invalid/stale inputs; it remains uncompiled and unrun because a C host toolchain is unavailable.
