# ARIES V3 platform backend

No backend implementation is present. Phase 28 verified the official setup instructions, but the current workspace has no installed VEGA Tools/SDK/compiler and could not access WSL to check for a Linux installation. The SDK is documented for Linux; see [toolchain integration status](../../../docs/architecture/aries-v3-toolchain.md) for the official setup path, verification record, and migration boundary.

Do not add guessed registers, startup symbols, linker sections, peripheral APIs, compiler/linker flags, or pin mappings. Do not infer ARIES V3 mappings from another ARIES revision. Implement this backend only after the official RV32 toolchain and `aries` SDK build have been verified and the checked-out BSP has been inspected.
