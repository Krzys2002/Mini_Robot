#pragma once

#include "common/RobotId.hpp"
#include "transport/TransportTypes.hpp"
#include "transport/ble/BleWire.hpp"

#include <chrono>
#include <array>
#include <optional>
#include <span>
#include <string>

namespace micro_robot {
// A scan-local opaque identifier, never an application RobotId. Addresses can be
// absent on macOS; advertised IDs are only hints until Robot Info is validated.
struct BleDevice {
    std::string id;
    std::string name;
    std::optional<std::string> address;
    std::optional<RobotId> advertisedId;
};
enum class BlePhase {
    Disconnected, Scanning, Connecting, DiscoveringServices,
    DiscoveringCharacteristics, ReadingIdentity, EnablingNotifications,
    Ready, Disconnecting, Fault
};
// Which session-security policy the adapter must run with (#157). SecureRequired rejects
// the restricted-lab pass-through and fails closed; no secure policy exists yet, so the
// restricted-lab mode must be selected explicitly by the composition root.
enum class BleSecurityMode { SecureRequired, RestrictedLabPassThrough };
struct BleTransportConfig {
    std::chrono::milliseconds scanTimeout{10000};
    std::chrono::milliseconds phaseTimeout{10000};
    std::chrono::milliseconds disconnectTimeout{3000};
    std::size_t maximumDevices{128};
    std::chrono::milliseconds emergencyStopRetry{100};
    std::chrono::milliseconds minimumVelocityInterval{100};
    std::size_t maximumTrackedCommands{128};
    std::size_t maximumInvalidNotifications{3};
    BleSecurityMode securityMode{BleSecurityMode::SecureRequired};
};
struct BleRobotInfo {
    RobotId robotId{0};
    std::uint16_t maximumLinearMillimetersPerSecond{};
    std::uint16_t maximumAngularMilliradiansPerSecond{};
    std::uint16_t maximumValidityMilliseconds{};
    std::uint16_t telemetryPeriodMilliseconds{};
};
// Robot Info v1. On failure output is empty.
struct BleInfoResult {
    std::optional<BleRobotInfo> info;
    bool unsupportedVersion{};
    std::string error;
};
struct BleCharacteristicCapabilities {
    bool present{}, read{}, write{}, writeWithoutResponse{}, notify{}, cccd{};
};
// Robot Info, Command, Emergency Stop, Telemetry, Command Result, in UUID order.
[[nodiscard]] std::string validateBleGattLayout(
    const std::array<BleCharacteristicCapabilities, ble_gatt::characteristicCount>& layout);
[[nodiscard]] std::optional<RobotId> advertisedBleRobotId(const std::string& name);
[[nodiscard]] BleInfoResult validateBleRobotInfo(std::span<const std::uint8_t> bytes, RobotId expected);
// Domain view of validated Robot Info limits (#336): mm/s -> m/s, mrad/s -> rad/s.
[[nodiscard]] RobotMotionLimits toRobotMotionLimits(const BleRobotInfo& info) noexcept;
[[nodiscard]] const char* blePhaseName(BlePhase phase) noexcept;
} // namespace micro_robot
