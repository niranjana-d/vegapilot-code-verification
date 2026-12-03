# Mission progress event outbox

`vp_mission_progress_outbox_t` holds committed waypoint-reached and mission-complete events until the MAVLink mission publisher accepts each event into its TX queue. It ignores duplicate/old completed counts, rejects skipped or inconsistent sequence counts, validates ring metadata before array access, and retains the head event when encode/queue admission fails so the caller can retry `publish_one()` later. The fixed capacity matches the mission waypoint maximum.

Initialize the outbox at mission start with the number of already completed waypoints (normally zero), then observe each committed mission update result once. A reset is required when beginning a new mission sequence. `MISSION_CURRENT` remains caller-scheduled through the existing publisher API; the outbox handles only event delivery into the local TX queue and does not prove GCS receipt.

`vp_mission_progress_runtime_binding_step()` composes mission-control advancement and event retention transactionally. If the progress outbox is invalid or cannot retain a newly reached waypoint event, mission state and both controller states remain unchanged so the caller can correct/retry. Successful control output and its progress event commit together.

Regression source exercises duplicate suppression and retry after a full TX queue. It is registered but has not been built or run in this environment.
