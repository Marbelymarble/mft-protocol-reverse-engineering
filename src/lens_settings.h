#pragma once

#include <cstdint>

namespace lens {

enum class FocusMode { Manual, Autofocus };

constexpr char name[] = "Porst 28mm";
constexpr bool useCustomMetadata = true;
// Use the donor startup profile and aperture by default.
constexpr bool useCustomStartupProfile = false;
constexpr bool useCustomApertureAtBoot = false;
constexpr uint16_t focalLengthMm = 28;
constexpr float widestAperture = 2.8f;
constexpr float narrowestAperture = 16.0f;
constexpr float initialAperture = 2.8f;

// Local lens description. The G1 capability bits are still undocumented.
constexpr FocusMode focusMode = FocusMode::Manual;
constexpr bool opticalStabilization = false;

// Call from the Arduino loop when a future aperture sensor has a new reading.
// Returns false for a reading outside the configured physical range.
bool setAperture(float fNumber);

} // namespace lens
