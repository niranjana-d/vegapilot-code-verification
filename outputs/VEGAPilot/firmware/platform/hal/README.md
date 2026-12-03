# Portable HAL boundary

Portable contracts currently live in `firmware/interfaces/` and `firmware/common/`. This directory will hold platform-neutral service boundaries (time, storage, communications, health) as their contracts become necessary. It intentionally contains no MCU calls.
