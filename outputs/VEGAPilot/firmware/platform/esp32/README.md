# ESP32 platform backend

ESP-IDF implementation belongs here. Add a peripheral implementation only after the exact board/module wiring and electrical/protocol requirements are verified. Do not add Arduino calls to portable code.

`vp_nvs_store` adapts ESP-IDF NVS blobs to the portable parameter, mission, and calibration storage callbacks. It uses the default NVS partition and a `vegapilot` namespace; calibration records use a stable key derived from record kind and instance ID. Initialize its state with `vp_esp32_nvs_store_init()`, open once during startup, and serialize calls through one store instance. Storage work is synchronous and belongs in startup or a non-flight-control service context, never in a control tick.

The adapter does not explicitly erase or reformat a failed partition, though ESP-IDF NVS may perform its documented internal recovery during initialization. It does not store MAVLink signing keys. NVS encryption and partition provisioning are not configured here. The adapter has not been built or run on ESP-IDF hardware; app startup still does not select parameter definitions, restore a mission, load calibrations, report storage faults, or schedule safe persistence.
