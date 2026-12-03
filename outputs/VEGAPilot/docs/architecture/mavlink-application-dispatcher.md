# MAVLink application dispatcher

The application dispatcher is the typed message handler for `vp_mavlink_router_config_t`. The router remains responsible for checksum-verified parsing, configured source identity, target/payload policy and monotonic receive-time checks. Only messages accepted by that boundary reach the dispatcher.

Mission protocol messages route to the mission upload service, command messages route to the command protocol, and parameter read/list/set messages route to the parameter protocol. Other message IDs return `VP_RESULT_UNSUPPORTED`. Each service retains its own structural validation and reply policy.

The runtime owner must call `vp_mavlink_application_dispatcher_set_time` with the same monotonic time passed to `vp_mavlink_runtime_pump` before pumping input. Mission transfers use this timestamp for request retry/timeout bookkeeping. The dispatcher is synchronous, fixed-storage and performs no transport I/O; protocol replies enter the shared MAVLink TX queue.

This module makes the service routing available but does not install it in `app_main`. The application still must initialize the service instances, install router authorization policy, refresh flight-command policy snapshots and schedule mission/parameter service polling.
