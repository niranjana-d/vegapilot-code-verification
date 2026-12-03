# Flight stability monitor

`firmware/health/flight_stability` evaluates a fresh healthy EKF attitude together with a matching timestamped gyro sample. Caller-supplied tilt and angular-rate limits must be exceeded continuously for a configured duration before the monitor reports instability. A separate recovery duration clears the monitor state only after valid measurements return within limits. Duplicate/out-of-order samples, stale data, invalid quaternions, and unhealthy estimator outputs do not advance the timers.

`vp_flight_stability_apply_failsafe()` raises the existing `critical_control_failure` input only for a confirmed unstable result. It never clears a pre-existing failsafe input. The application must call it before centralized failsafe evaluation and preserve the existing critical-latch recovery rules.

No attitude or rate limit is selected for either aircraft. This module is portable policy code, not a validated flight envelope or a live `app_main` integration. Host test source covers debounce, recovery hysteresis, duplicate/stale/unhealthy samples, and failsafe mapping; it remains uncompiled and unrun because a host C toolchain is unavailable.
