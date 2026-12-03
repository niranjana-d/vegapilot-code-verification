# Attitude controller

Phase 11 adds a quaternion-based proportional attitude loop. Desired and estimated attitudes are scalar-first body-FRD-to-NED quaternions. The controller normalizes both, aligns their signs to select the shortest equivalent rotation, forms the relative attitude error, and converts its vector part into desired body rates using configured per-axis gains. Per-axis rate bounds are applied before the output reaches the Phase 10 rate controller.

Gains are in `(rad/s)/rad`; desired rates are rad/s. The controller does not subtract Euler angles. It starts disabled, has explicit hold/reset controls, reports per-axis limiting, and rejects invalid or near-zero quaternions. Callers remain responsible for requiring valid estimator attitude before enabling or using the output.

This module is not wired into a flight-mode manager or rate controller and is not flight-tested. No gains, max rates, or vehicle limits are selected here.
