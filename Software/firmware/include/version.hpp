#ifndef ADE_FIRMWARE_VERSION_HPP
#define ADE_FIRMWARE_VERSION_HPP

// Kept in sync with CHANGELOG.md (semantic versioning).
#define ADE_FIRMWARE_VERSION_MAJOR 0
#define ADE_FIRMWARE_VERSION_MINOR 1
#define ADE_FIRMWARE_VERSION_PATCH 0
#define ADE_FIRMWARE_VERSION_STRING "0.1.0"

// Build metadata normally injected by CI (-D), e.g. "g9f2c1ab".
#ifndef ADE_FIRMWARE_BUILD_ID
#define ADE_FIRMWARE_BUILD_ID "dev"
#endif

#endif  // ADE_FIRMWARE_VERSION_HPP
