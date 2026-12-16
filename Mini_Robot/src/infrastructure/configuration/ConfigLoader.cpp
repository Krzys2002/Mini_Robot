#include "infrastructure/configuration/ConfigLoader.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cstdint>
#include <cmath>
#include <locale>
#include <fstream>
#include <map>
#include <numbers>
#include <optional>
#include <sstream>
#include <system_error>
#include <utility>

namespace micro_robot {
namespace {

using std::chrono::milliseconds;

std::string_view trim(std::string_view text)
{
    constexpr std::string_view whitespace = " \t\r\f\v";
    const auto first = text.find_first_not_of(whitespace);
    if (first == std::string_view::npos) return {};
    const auto last = text.find_last_not_of(whitespace);
    return text.substr(first, last - first + 1);
}

std::string toLower(std::string_view text)
{
    std::string lower{text};
    std::transform(lower.begin(), lower.end(), lower.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return lower;
}

template <typename Integer>
std::optional<Integer> parseInteger(std::string_view text)
{
    Integer value{};
    const auto* end = text.data() + text.size();
    const auto [parsedTo, error] = std::from_chars(text.data(), end, value);
    if (text.empty() || error != std::errc{} || parsedTo != end) return std::nullopt;
    return value;
}

std::optional<double> parseDouble(std::string_view text)
{
    double value{};
    std::istringstream stream{std::string{text}};
    stream.imbue(std::locale::classic());
    stream >> std::noskipws >> value;
    if (!stream || !stream.eof() || !std::isfinite(value)) return std::nullopt;
    return value;
}

bool applyPositiveDouble(std::string_view text, double& destination)
{
    const auto value = parseDouble(text);
    if (!value || *value <= 0.0) return false;
    destination = *value;
    return true;
}

bool applyNonNegativeDouble(std::string_view text, double& destination)
{
    const auto value = parseDouble(text);
    if (!value || *value < 0.0) return false;
    destination = *value;
    return true;
}

bool applyPositiveCount(std::string_view text, std::uint32_t& destination)
{
    const auto value = parseInteger<std::uint32_t>(text);
    if (!value || *value == 0) return false;
    destination = *value;
    return true;
}

std::optional<milliseconds> parseMilliseconds(std::string_view text, milliseconds min, milliseconds max)
{
    const auto value = parseInteger<std::int64_t>(text);
    if (!value || *value < min.count() || *value > max.count()) return std::nullopt;
    return milliseconds{*value};
}

std::optional<bool> parseBool(std::string_view text)
{
    const auto lower = toLower(text);
    if (lower == "true" || lower == "yes" || lower == "on" || lower == "1") return true;
    if (lower == "false" || lower == "no" || lower == "off" || lower == "0") return false;
    return std::nullopt;
}

constexpr std::array logLevels{LogLevel::Debug, LogLevel::Info, LogLevel::Warning, LogLevel::Error};

std::optional<LogLevel> parseLogLevel(std::string_view text)
{
    const auto lower = toLower(text);
    for (const auto level : logLevels) {
        if (lower == toLower(toString(level))) return level;
    }
    return std::nullopt;
}

void logAtLevel(const LogChannel& log, LogLevel level, std::string_view message)
{
    switch (level) {
    case LogLevel::Debug: log.debug(message); return;
    case LogLevel::Info: log.info(message); return;
    case LogLevel::Warning: log.warning(message); return;
    case LogLevel::Error: log.error(message); return;
    }
}

std::string pathToUtf8(const std::filesystem::path& path)
{
    const auto utf8 = path.u8string();
    return {utf8.begin(), utf8.end()};
}

// Accepts "auto" (device default) or "<width>x<height>" in pixels.
std::optional<std::optional<CameraResolution>> parseResolution(std::string_view text)
{
    if (toLower(text) == "auto") return std::optional<CameraResolution>{};
    const auto separator = text.find_first_of("xX");
    if (separator == std::string_view::npos) return std::nullopt;
    const auto width = parseInteger<std::uint32_t>(trim(text.substr(0, separator)));
    const auto height = parseInteger<std::uint32_t>(trim(text.substr(separator + 1)));
    constexpr std::uint32_t maxDimension = 8192;
    if (!width || !height || *width == 0 || *height == 0 || *width > maxDimension
        || *height > maxDimension) return std::nullopt;
    return CameraResolution{*width, *height};
}

std::string optionalLimitText(const std::optional<double>& limit)
{
    return limit ? std::to_string(*limit) : std::string{"unset (robot-advertised)"};
}

// Bounds keep the demo timer responsive without allowing a busy loop.
constexpr milliseconds minInterval{1};
constexpr milliseconds maxInterval{10'000};
// Robot mask limits (#320); they match the masker's own validation.
constexpr milliseconds maxMaskPoseSkew{10'000};
constexpr milliseconds maxLostRobotHold{600'000};

// The single table of recognised settings: file keys are mapped to typed fields
// here and nowhere else.
struct Setting {
    std::string_view key; // "section.name"
    std::string_view expected;
    bool (*apply)(std::string_view value, ApplicationConfig& config);
    std::string (*current)(const ApplicationConfig& config);
};

const std::array settings{
    Setting{"manual.maximum_linear_m_per_s", "a finite positive SI speed limit",
        [](std::string_view text, ApplicationConfig& config) {
            std::istringstream stream{std::string{text}};
            stream.imbue(std::locale::classic());
            double value{};
            if (!(stream >> value) || !stream.eof() || !std::isfinite(value) || value <= 0) return false;
            config.manual.maximumLinearMetersPerSecond = value;
            return true;
        },
        [](const ApplicationConfig& config) { return optionalLimitText(config.manual.maximumLinearMetersPerSecond); }},
    Setting{"manual.maximum_angular_rad_per_s", "a finite positive SI speed limit",
        [](std::string_view text, ApplicationConfig& config) {
            std::istringstream stream{std::string{text}};
            stream.imbue(std::locale::classic());
            double value{};
            if (!(stream >> value) || !stream.eof() || !std::isfinite(value) || value <= 0) return false;
            config.manual.maximumAngularRadiansPerSecond = value;
            return true;
        },
        [](const ApplicationConfig& config) { return optionalLimitText(config.manual.maximumAngularRadiansPerSecond); }},
    Setting{"visual_control.position_gain_per_s", "a finite positive gain",
        [](std::string_view text, ApplicationConfig& config) { return applyPositiveDouble(text, config.visualControl.positionGainPerSecond); },
        [](const ApplicationConfig& config) { return std::to_string(config.visualControl.positionGainPerSecond); }},
    Setting{"visual_control.bearing_gain_per_s", "a finite positive gain above the position gain",
        [](std::string_view text, ApplicationConfig& config) { return applyPositiveDouble(text, config.visualControl.bearingGainPerSecond); },
        [](const ApplicationConfig& config) { return std::to_string(config.visualControl.bearingGainPerSecond); }},
    Setting{"visual_control.final_heading_gain_per_s", "a finite positive gain",
        [](std::string_view text, ApplicationConfig& config) { return applyPositiveDouble(text, config.visualControl.finalHeadingGainPerSecond); },
        [](const ApplicationConfig& config) { return std::to_string(config.visualControl.finalHeadingGainPerSecond); }},
    Setting{"visual_control.position_tolerance_m", "a finite positive distance tolerance",
        [](std::string_view text, ApplicationConfig& config) { return applyPositiveDouble(text, config.visualControl.positionToleranceMeters); },
        [](const ApplicationConfig& config) { return std::to_string(config.visualControl.positionToleranceMeters); }},
    Setting{"visual_control.position_exit_tolerance_m", "a finite distance tolerance above the position tolerance",
        [](std::string_view text, ApplicationConfig& config) { return applyPositiveDouble(text, config.visualControl.positionExitToleranceMeters); },
        [](const ApplicationConfig& config) { return std::to_string(config.visualControl.positionExitToleranceMeters); }},
    Setting{"visual_control.heading_tolerance_rad", "a finite positive angle no greater than pi",
        [](std::string_view text, ApplicationConfig& config) { return applyPositiveDouble(text, config.visualControl.headingToleranceRadians); },
        [](const ApplicationConfig& config) { return std::to_string(config.visualControl.headingToleranceRadians); }},
    Setting{"visual_control.turn_in_place_rad", "a finite positive angle no greater than pi/2",
        [](std::string_view text, ApplicationConfig& config) { return applyPositiveDouble(text, config.visualControl.turnInPlaceRadians); },
        [](const ApplicationConfig& config) { return std::to_string(config.visualControl.turnInPlaceRadians); }},
    Setting{"visual_control.align_final_heading", "true or false",
        [](std::string_view text, ApplicationConfig& config) {
            const auto value = parseBool(text);
            if (value) config.visualControl.alignFinalHeading = *value;
            return value.has_value();
        },
        [](const ApplicationConfig& config) { return std::string{config.visualControl.alignFinalHeading ? "true" : "false"}; }},
    Setting{"visual_control.actuation_lag_s", "a finite duration from 0 to 1 second",
        [](std::string_view text, ApplicationConfig& config) {
            double value{};
            if (!applyNonNegativeDouble(text, value) || value > 1.0) return false;
            config.visualControl.actuationLagSeconds = value;
            return true;
        },
        [](const ApplicationConfig& config) { return std::to_string(config.visualControl.actuationLagSeconds); }},
    Setting{"robot_footprint.radius_m", "a finite positive distance",
        [](std::string_view text, ApplicationConfig& config) { return applyPositiveDouble(text, config.robotFootprint.radiusMeters); },
        [](const ApplicationConfig& config) { return std::to_string(config.robotFootprint.radiusMeters); }},
    Setting{"robot_footprint.safety_margin_m", "a finite non-negative distance",
        [](std::string_view text, ApplicationConfig& config) { return applyNonNegativeDouble(text, config.robotFootprint.safetyMarginMeters); },
        [](const ApplicationConfig& config) { return std::to_string(config.robotFootprint.safetyMarginMeters); }},
    Setting{"robot_footprint.height_m", "a finite non-negative distance",
        [](std::string_view text, ApplicationConfig& config) { return applyNonNegativeDouble(text, config.robotFootprint.heightMeters); },
        [](const ApplicationConfig& config) { return std::to_string(config.robotFootprint.heightMeters); }},
    Setting{"robot_footprint.localization_uncertainty_m", "a finite non-negative distance",
        [](std::string_view text, ApplicationConfig& config) { return applyNonNegativeDouble(text, config.robotFootprint.localizationUncertaintyMeters); },
        [](const ApplicationConfig& config) { return std::to_string(config.robotFootprint.localizationUncertaintyMeters); }},
    Setting{"robot_footprint.max_speed_m_per_s", "a finite positive SI speed",
        [](std::string_view text, ApplicationConfig& config) { return applyPositiveDouble(text, config.robotFootprint.maxSpeedMetersPerSecond); },
        [](const ApplicationConfig& config) { return std::to_string(config.robotFootprint.maxSpeedMetersPerSecond); }},
    Setting{"robot_footprint.keepout_max_growth_m", "a finite non-negative distance",
        [](std::string_view text, ApplicationConfig& config) { return applyNonNegativeDouble(text, config.robotFootprint.keepOutMaxGrowthMeters); },
        [](const ApplicationConfig& config) { return std::to_string(config.robotFootprint.keepOutMaxGrowthMeters); }},
    Setting{"obstacle_detection.enabled", "true or false",
        [](std::string_view text, ApplicationConfig& config) {
            const auto value = parseBool(text);
            if (value) config.obstacleDetection.enabled = *value;
            return value.has_value();
        },
        [](const ApplicationConfig& config) { return std::string{config.obstacleDetection.enabled ? "true" : "false"}; }},
    Setting{"obstacle_detection.period_ms", "an integer from 1 to 10000",
        [](std::string_view text, ApplicationConfig& config) {
            const auto period = parseMilliseconds(text, minInterval, maxInterval);
            if (period) config.obstacleDetection.period = *period;
            return period.has_value();
        },
        [](const ApplicationConfig& config) { return std::to_string(config.obstacleDetection.period.count()); }},
    Setting{"obstacle_detection.luma_threshold", "a finite positive 8-bit difference",
        [](std::string_view text, ApplicationConfig& config) { return applyPositiveDouble(text, config.obstacleDetection.lumaThreshold); },
        [](const ApplicationConfig& config) { return std::to_string(config.obstacleDetection.lumaThreshold); }},
    Setting{"obstacle_detection.chroma_threshold", "a finite positive 8-bit difference",
        [](std::string_view text, ApplicationConfig& config) { return applyPositiveDouble(text, config.obstacleDetection.chromaThreshold); },
        [](const ApplicationConfig& config) { return std::to_string(config.obstacleDetection.chromaThreshold); }},
    Setting{"obstacle_detection.min_blob_pixels", "an integer from 1 to 4294967295",
        [](std::string_view text, ApplicationConfig& config) { return applyPositiveCount(text, config.obstacleDetection.minBlobPixels); },
        [](const ApplicationConfig& config) { return std::to_string(config.obstacleDetection.minBlobPixels); }},
    Setting{"obstacle_detection.min_pixels_per_cell", "an integer from 1 to 4294967295",
        [](std::string_view text, ApplicationConfig& config) { return applyPositiveCount(text, config.obstacleDetection.minPixelsPerCell); },
        [](const ApplicationConfig& config) { return std::to_string(config.obstacleDetection.minPixelsPerCell); }},
    Setting{"obstacle_detection.min_hit_pixels", "an integer from 1 to 4294967295",
        [](std::string_view text, ApplicationConfig& config) { return applyPositiveCount(text, config.obstacleDetection.minHitPixels); },
        [](const ApplicationConfig& config) { return std::to_string(config.obstacleDetection.minHitPixels); }},
    Setting{"obstacle_detection.hit_fraction", "a finite number in (0,1]",
        [](std::string_view text, ApplicationConfig& config) {
            const auto value = parseDouble(text);
            if (!value || *value <= 0 || *value > 1) return false;
            config.obstacleDetection.hitFraction = *value;
            return true;
        },
        [](const ApplicationConfig& config) { return std::to_string(config.obstacleDetection.hitFraction); }},
    Setting{"obstacle_detection.free_fraction", "a finite number in [0,1)",
        [](std::string_view text, ApplicationConfig& config) {
            const auto value = parseDouble(text);
            if (!value || *value < 0 || *value >= 1) return false;
            config.obstacleDetection.freeFraction = *value;
            return true;
        },
        [](const ApplicationConfig& config) { return std::to_string(config.obstacleDetection.freeFraction); }},
    Setting{"obstacle_detection.robot_mask_margin_m", "a finite non-negative distance",
        [](std::string_view text, ApplicationConfig& config) { return applyNonNegativeDouble(text, config.obstacleDetection.robotMaskMarginMeters); },
        [](const ApplicationConfig& config) { return std::to_string(config.obstacleDetection.robotMaskMarginMeters); }},
    Setting{"obstacle_detection.max_mask_pose_skew_ms", "an integer from 0 to 10000",
        [](std::string_view text, ApplicationConfig& config) {
            const auto skew = parseMilliseconds(text, milliseconds{0}, maxMaskPoseSkew);
            if (skew) config.obstacleDetection.maxMaskPoseSkew = *skew;
            return skew.has_value();
        },
        [](const ApplicationConfig& config) { return std::to_string(config.obstacleDetection.maxMaskPoseSkew.count()); }},
    Setting{"obstacle_detection.max_mask_motion_growth_m", "a finite non-negative distance",
        [](std::string_view text, ApplicationConfig& config) { return applyNonNegativeDouble(text, config.obstacleDetection.maxMaskMotionGrowthMeters); },
        [](const ApplicationConfig& config) { return std::to_string(config.obstacleDetection.maxMaskMotionGrowthMeters); }},
    Setting{"obstacle_detection.lost_robot_hold_ms", "an integer from 0 to 600000",
        [](std::string_view text, ApplicationConfig& config) {
            const auto hold = parseMilliseconds(text, milliseconds{0}, maxLostRobotHold);
            if (hold) config.obstacleDetection.lostRobotHold = *hold;
            return hold.has_value();
        },
        [](const ApplicationConfig& config) { return std::to_string(config.obstacleDetection.lostRobotHold.count()); }},
    Setting{"logging.level", "one of debug, info, warning, error",
        [](std::string_view value, ApplicationConfig& config) {
            const auto level = parseLogLevel(value);
            if (level) config.logging.minimumLevel = *level;
            return level.has_value();
        },
        [](const ApplicationConfig& config) { return toLower(toString(config.logging.minimumLevel)); }},
    Setting{"logging.file_enabled", "true or false",
        [](std::string_view value, ApplicationConfig& config) {
            const auto enabled = parseBool(value);
            if (enabled) config.logging.fileEnabled = *enabled;
            return enabled.has_value();
        },
        [](const ApplicationConfig& config) {
            return std::string{config.logging.fileEnabled ? "true" : "false"};
        }},
    Setting{"logging.file_path", "a file path, or empty for the default location",
        [](std::string_view value, ApplicationConfig& config) {
            config.logging.filePath = std::string{value};
            return true;
        },
        [](const ApplicationConfig& config) { return "'" + config.logging.filePath + "'"; }},
    Setting{"logging.control_run_directory", "a directory path, or empty for the per-user default location",
        [](std::string_view value, ApplicationConfig& config) {
            config.logging.controlRunDirectory = std::string{value};
            return true;
        },
        [](const ApplicationConfig& config) { return "'" + config.logging.controlRunDirectory + "'"; }},
    Setting{"robot.id", "an integer from 0 to 4294967295",
        [](std::string_view value, ApplicationConfig& config) {
            const auto id = parseInteger<std::uint32_t>(value);
            if (id) config.robot.id = RobotId{*id};
            return id.has_value();
        },
        [](const ApplicationConfig& config) { return std::to_string(config.robot.id.value()); }},
    Setting{"camera.resolution", "auto or <width>x<height> with each from 1 to 8192, e.g. 1280x720",
        [](std::string_view value, ApplicationConfig& config) {
            const auto resolution = parseResolution(value);
            if (resolution) config.camera.capture.resolution = *resolution;
            return resolution.has_value();
        },
        [](const ApplicationConfig& config) {
            const auto& resolution = config.camera.capture.resolution;
            return resolution ? std::to_string(resolution->width) + "x" + std::to_string(resolution->height)
                              : std::string{"auto"};
        }},
    Setting{"tracking.position_alpha", "a finite number in (0,1]",
        [](std::string_view value, ApplicationConfig& config) {
            const auto alpha = parseDouble(value);
            if (!alpha || *alpha <= 0 || *alpha > 1) return false;
            config.tracking.positionAlpha = *alpha;
            return true;
        },
        [](const ApplicationConfig& config) { return std::to_string(config.tracking.positionAlpha); }},
    Setting{"tracking.heading_alpha", "a finite number in (0,1]",
        [](std::string_view value, ApplicationConfig& config) {
            const auto alpha = parseDouble(value);
            if (!alpha || *alpha <= 0 || *alpha > 1) return false;
            config.tracking.headingAlpha = *alpha;
            return true;
        },
        [](const ApplicationConfig& config) { return std::to_string(config.tracking.headingAlpha); }},
    Setting{"tracking.stale_after_ms", "an integer from 1 to 10000",
        [](std::string_view value, ApplicationConfig& config) {
            const auto duration = parseMilliseconds(value, minInterval, maxInterval);
            if (duration) config.tracking.staleAfter = *duration;
            return duration.has_value();
        },
        [](const ApplicationConfig& config) { return std::to_string(config.tracking.staleAfter.count()); }},
    Setting{"tracking.lost_after_ms", "an integer from 1 to 10000",
        [](std::string_view value, ApplicationConfig& config) {
            const auto duration = parseMilliseconds(value, minInterval, maxInterval);
            if (duration) config.tracking.lostAfter = *duration;
            return duration.has_value();
        },
        [](const ApplicationConfig& config) { return std::to_string(config.tracking.lostAfter.count()); }},
    Setting{"simulation.update_interval_ms", "an integer from 1 to 10000",
        [](std::string_view value, ApplicationConfig& config) {
            const auto interval = parseMilliseconds(value, minInterval, maxInterval);
            if (interval) config.simulation.updateInterval = *interval;
            return interval.has_value();
        },
        [](const ApplicationConfig& config) {
            return std::to_string(config.simulation.updateInterval.count());
        }},
    Setting{"simulation.camera_frame_interval_ms", "an integer from 1 to 10000",
        [](std::string_view value, ApplicationConfig& config) {
            const auto interval = parseMilliseconds(value, minInterval, maxInterval);
            if (interval) config.simulation.cameraFrameInterval = *interval;
            return interval.has_value();
        },
        [](const ApplicationConfig& config) {
            return std::to_string(config.simulation.cameraFrameInterval.count());
        }},
    Setting{"simulation.telemetry_interval_ms", "an integer from 0 to 10000",
        [](std::string_view value, ApplicationConfig& config) {
            const auto interval = parseMilliseconds(value, milliseconds{0}, maxInterval);
            if (interval) config.simulation.telemetryInterval = *interval;
            return interval.has_value();
        },
        [](const ApplicationConfig& config) {
            return std::to_string(config.simulation.telemetryInterval.count());
        }},
};

const Setting* findSetting(std::string_view key)
{
    const auto found = std::find_if(settings.begin(), settings.end(),
                                    [key](const Setting& setting) { return setting.key == key; });
    return found == settings.end() ? nullptr : &*found;
}

bool isKnownSection(std::string_view section)
{
    return std::any_of(settings.begin(), settings.end(), [section](const Setting& setting) {
        return setting.key.substr(0, setting.key.find('.')) == section;
    });
}

class Parser {
public:
    explicit Parser(std::string_view sourceName) : sourceName_(sourceName) {}

    ConfigParseResult parse(std::string_view text)
    {
        constexpr std::string_view utf8Bom = "\xEF\xBB\xBF";
        if (text.substr(0, utf8Bom.size()) == utf8Bom) text.remove_prefix(utf8Bom.size());

        while (!text.empty()) {
            ++lineNumber_;
            const auto end = text.find('\n');
            parseLine(trim(text.substr(0, end)));
            text.remove_prefix(end == std::string_view::npos ? text.size() : end + 1);
        }
        if (result_.config.tracking.staleAfter >= result_.config.tracking.lostAfter) {
            warn("tracking stale_after_ms must be less than lost_after_ms; using both defaults");
            result_.config.tracking = TrackingConfig{};
        }
        const auto& visual = result_.config.visualControl;
        if (visual.bearingGainPerSecond <= visual.positionGainPerSecond
            || visual.positionExitToleranceMeters <= visual.positionToleranceMeters
            || visual.headingToleranceRadians > std::numbers::pi
            || visual.turnInPlaceRadians > std::numbers::pi / 2.0) {
            warn("visual_control gains/tolerances are inconsistent; using all visual-control defaults");
            result_.config.visualControl = VisualControlConfig{};
        }
        return std::move(result_);
    }

private:
    void parseLine(std::string_view line)
    {
        if (line.empty() || line.front() == '#' || line.front() == ';') return;

        if (line.front() == '[') {
            const auto name = line.back() == ']' ? trim(line.substr(1, line.size() - 2))
                                                 : std::string_view{};
            if (name.empty()) {
                warn("expected '[section]', got '" + std::string{line} + "'; line ignored");
                section_.reset();
                return;
            }
            section_ = std::string{name};
            sectionKnown_ = isKnownSection(name);
            if (!sectionKnown_) {
                warn("unknown section [" + *section_ + "]; its entries are ignored");
            }
            return;
        }

        const auto separator = line.find('=');
        if (separator == std::string_view::npos) {
            warn("expected 'key = value', got '" + std::string{line} + "'; line ignored");
            return;
        }
        const auto name = trim(line.substr(0, separator));
        const auto value = trim(line.substr(separator + 1));
        if (!section_) {
            warn("setting '" + std::string{name} + "' is not inside a [section]; entry ignored");
            return;
        }
        if (!sectionKnown_) return; // Already reported once for the whole section.

        const auto key = *section_ + "." + std::string{name};
        const auto* setting = findSetting(key);
        if (!setting) {
            warn("unknown setting '" + key + "'; entry ignored");
            return;
        }
        if (const auto [previous, inserted] = firstLines_.try_emplace(key, lineNumber_); !inserted) {
            warn("duplicate setting '" + key + "' (first set on line "
                 + std::to_string(previous->second) + "); the later value is used if valid");
        }
        if (!setting->apply(value, result_.config)) {
            warn("invalid value '" + std::string{value} + "' for '" + key + "' (expected "
                 + std::string{setting->expected} + "); keeping " + setting->current(result_.config));
        }
    }

    void warn(const std::string& message)
    {
        result_.diagnostics.push_back({LogLevel::Warning, std::string{sourceName_} + ":"
            + std::to_string(lineNumber_) + ": " + message});
    }

    std::string_view sourceName_;
    ConfigParseResult result_;
    std::map<std::string, int> firstLines_;
    std::optional<std::string> section_;
    bool sectionKnown_{};
    int lineNumber_{};
};

} // namespace

ConfigParseResult parseConfig(std::string_view text, std::string_view sourceName)
{
    return Parser{sourceName}.parse(text);
}

ConfigLoadResult loadConfigFile(const std::filesystem::path& path, ConfigFilePolicy policy)
{
    ConfigLoadResult result;
    result.path = path;
    const auto displayPath = pathToUtf8(path);
    const auto fail = [&](ConfigFileStatus status, LogLevel level, const std::string& reason) {
        result.status = status;
        result.diagnostics.push_back({level, reason + "; using built-in defaults"});
        return std::move(result);
    };

    std::error_code error;
    const auto fileStatus = std::filesystem::status(path, error);
    if (fileStatus.type() == std::filesystem::file_type::not_found) {
        if (policy == ConfigFilePolicy::Optional) {
            result.status = ConfigFileStatus::NotFound;
            return result;
        }
        return fail(ConfigFileStatus::NotFound, LogLevel::Error,
                    "Configuration file " + displayPath + " does not exist");
    }
    if (error) {
        return fail(ConfigFileStatus::Unreadable, LogLevel::Error,
                    "Cannot access configuration file " + displayPath + ": " + error.message());
    }
    if (fileStatus.type() != std::filesystem::file_type::regular) {
        return fail(ConfigFileStatus::Unreadable, LogLevel::Error,
                    "Configuration path " + displayPath + " is not a regular file");
    }

    std::ifstream file{path, std::ios::binary};
    if (!file) {
        return fail(ConfigFileStatus::Unreadable, LogLevel::Error,
                    "Cannot open configuration file " + displayPath);
    }
    std::ostringstream contents;
    contents << file.rdbuf();

    auto parsed = parseConfig(contents.str(), displayPath);
    result.config = parsed.config;
    result.diagnostics = std::move(parsed.diagnostics);
    result.status = ConfigFileStatus::Loaded;
    return result;
}

void logConfigLoadResult(const ConfigLoadResult& result, const LogChannel& log)
{
    const auto displayPath = pathToUtf8(result.path);
    if (result.status == ConfigFileStatus::Loaded) {
        if (result.diagnostics.empty()) {
            log.info("Configuration loaded from " + displayPath);
        } else {
            log.warning("Configuration loaded from " + displayPath + " with "
                        + std::to_string(result.diagnostics.size())
                        + " problem(s); affected settings keep their defaults");
        }
    } else if (result.status == ConfigFileStatus::NotFound && result.diagnostics.empty()) {
        log.info("No configuration file at " + displayPath + "; using built-in defaults");
    }
    for (const auto& diagnostic : result.diagnostics) {
        logAtLevel(log, diagnostic.level, diagnostic.message);
    }
}

} // namespace micro_robot
