#pragma once
// Estimated battery percentage from a telemetry voltage, for display only.
//
// The robot sends only the battery voltage (v1 Telemetry has no level field). This applies the
// linear scale of the CodeCell 2.0.4 library's BatteryLevelRead() (`mV / 8 - 408`, so 3264 mV
// is 0 % and 4064 mV is 100 %), clamped to 0-100 %. It is the vendor's scale, not a measured
// discharge curve of the pack, and it is stateless: the firmware's own level (USB serial only)
// additionally filters rises and reports charging, which this estimate cannot know. Nothing
// may act on it; it is a label next to the voltage.
#include <cmath>
#include <optional>

namespace micro_robot {

inline constexpr int codeCellLevelMillivoltsPerPercent = 8;
inline constexpr int codeCellLevelOffsetPercent = 408;

[[nodiscard]] inline std::optional<int> estimatedBatteryPercent(double volts) noexcept
{
    if (!std::isfinite(volts) || volts <= 0.0 || volts > 65.535) return std::nullopt;
    const auto millivolts = static_cast<int>(std::lround(volts * 1000.0));
    const int level = millivolts / codeCellLevelMillivoltsPerPercent - codeCellLevelOffsetPercent;
    return level < 0 ? 0 : level > 100 ? 100 : level;
}

} // namespace micro_robot
