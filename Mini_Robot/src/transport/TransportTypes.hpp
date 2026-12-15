#pragma once

#include "common/RobotId.hpp"
#include "common/Time.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <variant>

namespace micro_robot {

enum class ConnectionState { Disconnected, Connecting, Connected, Disconnecting, Fault };

// Version of these domain values, independent of any future wire protocol.
inline constexpr std::uint16_t currentTransportModelVersion{1};

struct TransportMessageMetadata {
    std::uint16_t modelVersion{currentTransportModelVersion};
    // Reserved message identifier, not an acknowledgement or ordering guarantee.
    // Empty means unassigned/unknown; zero is a valid assigned value. Future
    // protocol adapters define allocation, session scope, and wire mapping.
    std::optional<std::uint64_t> sequence;
};

[[nodiscard]] inline constexpr bool isSupportedTransportModelVersion(std::uint16_t version) noexcept
{
    return version == currentTransportModelVersion;
}

struct StopCommand {};

// Semantic setpoint only; no controller, motor mapping, or packet encoding.
struct VelocityCommand {
    double linearMetersPerSecond{}; // Positive forward in the robot frame.
    double angularRadiansPerSecond{}; // Positive counterclockwise.
};

struct RobotCommand {
    std::variant<StopCommand, VelocityCommand> payload{StopCommand{}};
    Timestamp issuedAt{};
    Duration validFor{}; // Must be set positive; local freshness, not a wire clock.
    TransportMessageMetadata metadata{};
};

enum class RobotOperatingState { Unknown, Idle, Moving, EmergencyStop, Fault };

struct RobotTelemetry {
    RobotId robotId;
    Timestamp receivedAt; // Desktop receipt time, not a remote device clock.
    std::optional<double> batteryVoltageVolts;
    std::optional<double> linearMetersPerSecond;
    std::optional<double> angularRadiansPerSecond;
    TransportMessageMetadata metadata{};
    RobotOperatingState operatingState{RobotOperatingState::Unknown};
};

enum class TransportOperation { Connect, Disconnect, SendCommand, ReceiveTelemetry };
// LinkLost is reserved for unexpected but recoverable link loss (#71); every other code
// on a Disconnect operation, including Unavailable, is a fault.
enum class TransportErrorCode {
    Unavailable, NotConnected, InvalidCommand, BackendFailure, UnsupportedVersion, InvalidTelemetry,
    RobotFault, EmergencyStopLatched, LinkLost
};

// What a transport can say about the protection of one robot session (#157). Adapters
// without a security layer report nothing. A restricted-lab pass-through reports
// bypassed=true and never authenticated or encrypted.
struct TransportSecurityStatus {
    std::string profile;     // For example "restricted-lab-pass-through".
    bool authenticated{false};
    bool encrypted{false};
    bool bypassed{true};      // No authentication or payload protection was performed.
};

// Body velocity limits a robot advertises for its current session (#336), in SI units.
// The robot rejects any velocity beyond them, so they bound every desktop command.
// They are provisioned values, not measured actuator capability (#167).
struct RobotMotionLimits {
    double maximumLinearMetersPerSecond{};
    double maximumAngularRadiansPerSecond{};
    std::chrono::milliseconds maximumCommandValidity{};
};

struct TransportError {
    RobotId robotId;
    TransportOperation operation;
    TransportErrorCode code;
    std::string message;
    Timestamp occurredAt;
};

// Transport contract (IRobotTransportEvents::onTransportError): the session already ended
// in Disconnected and only an explicit connect starts a new one. Not a fault; a fault
// while disconnecting keeps its own code and is never classified here.
[[nodiscard]] constexpr bool isRecoverableLinkLoss(const TransportError& error) noexcept
{
    return error.operation == TransportOperation::Disconnect && error.code == TransportErrorCode::LinkLost;
}

} // namespace micro_robot
