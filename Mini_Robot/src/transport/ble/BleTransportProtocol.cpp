#include "transport/ble/BleTransport.hpp"
#include "transport/ble/BleWire.hpp"

#include <QMetaObject>

#include <locale>
#include <algorithm>
#include <sstream>
#include <utility>

namespace micro_robot {
namespace {
RobotOperatingState operatingState(BleRobotState state)
{
    switch (state) {
    case BleRobotState::Idle: return RobotOperatingState::Idle;
    case BleRobotState::Moving: return RobotOperatingState::Moving;
    case BleRobotState::EmergencyStop: return RobotOperatingState::EmergencyStop;
    case BleRobotState::Fault: return RobotOperatingState::Fault;
    }
    return RobotOperatingState::Unknown;
}
auto steadyMicroseconds(Timestamp at)
{
    return std::chrono::duration_cast<std::chrono::microseconds>(at.time_since_epoch()).count();
}
bool blockedVelocity(const RobotCommand& command, bool emergencyRequested, BleRobotState state)
{
    return std::holds_alternative<VelocityCommand>(command.payload)
        && (emergencyRequested || state == BleRobotState::EmergencyStop || state == BleRobotState::Fault);
}
} // namespace
void BleTransport::clearIo(RobotId id, Session& session)
{
    // Session teardown and readiness loss end the security session with all pending intent.
    if (session.security) security_->endSession(id);
    session.security.reset();
    session.pending.reset();
    session.info.reset();
    session.writing.reset();
    session.emergencyWriting.reset();
    session.clearSequence.reset();
    session.clearRequest.reset();
    session.receiveSequence = {};
    session.transmitSequence = 0;
    session.lastVelocityAt.reset();
    session.pumpScheduled = session.nativeReady = session.emergencyConfirmed = false;
    session.robotState = BleRobotState::Idle;
    session.faultReported = false;
    session.invalidNotifications = 0;
    session.sent.clear();
    if (session.pumpTimer) session.pumpTimer->stop();
    if (session.emergencyTimer) session.emergencyTimer->stop();
    if (session.emergencyWriteTimer) session.emergencyWriteTimer->stop();
    if (session.clearResultTimer) session.clearResultTimer->stop();
    // emergencyRequested persists across connection generations; only an
    // explicit correlated clear result may release the adapter intent latch.
}
void BleTransport::schedulePump(RobotId id)
{
    auto& session = sessions_.at(id);
    if (session.pumpScheduled || !session.pending || session.writing) return;
    session.pumpScheduled = true;
    const auto token = session.token;
    QMetaObject::invokeMethod(this, [this, id, token] {
        auto& current = sessions_.at(id);
        if (current.token != token) return;
        current.pumpScheduled = false;
        pump(id);
    }, Qt::QueuedConnection);
}
void BleTransport::pump(RobotId id)
{
    auto& session = sessions_.at(id);
    if (session.state != ConnectionState::Connected || !session.info || !session.pending || session.writing) return;
    const auto now = MonotonicClock::now();
    const bool velocity = std::holds_alternative<VelocityCommand>(session.pending->payload);
    if (blockedVelocity(*session.pending, session.emergencyRequested, session.robotState)) {
        session.pending.reset();
        error(id, TransportOperation::SendCommand, TransportErrorCode::InvalidCommand,
            "Queued velocity blocked by emergency-stop or robot fault state");
        return;
    }
    if (velocity && session.lastVelocityAt && now - *session.lastVelocityAt < config_.minimumVelocityInterval) {
        if (!session.pumpTimer) {
            session.pumpTimer = std::make_unique<QTimer>();
            session.pumpTimer->setSingleShot(true);
            session.pumpTimer->setTimerType(Qt::PreciseTimer);
            QObject::connect(session.pumpTimer.get(), &QTimer::timeout, this, [this, id] { schedulePump(id); });
        }
        const auto remaining = config_.minimumVelocityInterval - (now - *session.lastVelocityAt);
        session.pumpTimer->start(static_cast<int>((std::chrono::duration_cast<std::chrono::milliseconds>(remaining)
            + PumpTimerRoundUp).count()));
        return;
    }
    const auto command = std::exchange(session.pending, {});
    // Velocity is authorized per frame; Stop is never gated (it only removes motion).
    if (velocity) {
        const auto decision = security_->authorize(id, BleSecuredOperation::Velocity);
        if (!decision.permitted) {
            error(id, TransportOperation::SendCommand, TransportErrorCode::InvalidCommand,
                "Velocity refused by session security: " + decision.reason);
            return;
        }
    }
    const auto sequence = session.transmitSequence;
    const auto encoded = encodeBleCommand(*command, *session.info, sequence, now);
    if (!encoded.frame) { error(id, TransportOperation::SendCommand, encoded.code, encoded.error); return; }
    const auto dispatched = backend_->write(session.token, {sequence, false, *command, false, outgoingProtection(id)});
    if (!dispatched.dispatched) {
        error(id, TransportOperation::SendCommand, dispatched.code, dispatched.error);
        return;
    }
    ++session.transmitSequence; // Increment only for actual native handoffs.
    session.writing = sequence;
    if (velocity) session.lastVelocityAt = dispatched.dispatchedAt;
    rememberSent(id, sequence, velocity ? ble_wire::velocity : ble_wire::stop, dispatched.dispatchedAt, command->metadata.sequence);
    armTimeout(id, config_.phaseTimeout);
}
void BleTransport::rememberSent(RobotId id, std::uint16_t sequence, std::uint8_t type, Timestamp at,
                               std::optional<std::uint64_t> domainSequence)
{
    auto& session = sessions_.at(id);
    session.sent.push_back({sequence, type, at});
    while (session.sent.size() > config_.maximumTrackedCommands) session.sent.pop_front();
    if (log_) log_->debug("BLE tx token=" + std::to_string(session.token) + " wire_sequence=" + std::to_string(sequence)
        + " type=" + std::to_string(type) + " steady_us=" + std::to_string(steadyMicroseconds(at))
        + " domain_sequence=" + (domainSequence ? std::to_string(*domainSequence) : "unassigned"), id);
}
void BleTransport::cancelPendingMotion(RobotId id)
{
    const auto found = sessions_.find(id);
    if (found != sessions_.end() && found->second.pending
        && std::holds_alternative<VelocityCommand>(found->second.pending->payload))
        found->second.pending.reset();
}
void BleTransport::requestEmergencyStop(RobotId id)
{
    auto& session = sessions_[id];
    session.emergencyRequested = true;
    session.clearRequest.reset();
    session.clearSequence.reset();
    if (session.clearResultTimer) session.clearResultTimer->stop();
    session.emergencyConfirmed = false;
    session.pending.reset(); // Takes priority over queued, not-yet-handed-off intent.
    QMetaObject::invokeMethod(this, [this, id] { sendEmergencyStop(id); }, Qt::QueuedConnection);
}
bool BleTransport::requestEmergencyClear(RobotId id, std::uint64_t request)
{
    const auto found = sessions_.find(id);
    if (found == sessions_.end()) return false;
    auto& session = found->second;
    if (session.state != ConnectionState::Connected || !session.nativeReady || !session.info
        || !session.emergencyRequested || !session.emergencyConfirmed || session.clearRequest
        || session.writing || session.emergencyWriting || !session.security) return false;
    if (const auto decision = security_->authorize(id, BleSecuredOperation::EmergencyClear); !decision.permitted) {
        if (log_) log_->warning("ClearEmergencyStop refused by session security: " + decision.reason, id);
        return false;
    }
    const auto sequence = session.transmitSequence;
    const auto outcome = backend_->write(session.token, {sequence, false, {}, true, outgoingProtection(id)});
    if (!outcome.dispatched) return false;
    ++session.transmitSequence;
    session.writing = sequence;
    session.clearSequence = sequence;
    session.clearRequest = request;
    if (!session.clearResultTimer) {
        session.clearResultTimer = std::make_unique<QTimer>();
        session.clearResultTimer->setSingleShot(true);
        QObject::connect(session.clearResultTimer.get(), &QTimer::timeout, this, [this, id] {
            auto& current = sessions_.at(id);
            if (!current.clearRequest) return;
            const auto expired = *current.clearRequest;
            current.clearRequest.reset();
            current.clearSequence.reset();
            current.emergencyConfirmed = false;
            sendEmergencyStop(id);
            if (auto sink = sink_.lock()) sink->onEmergencyClearResult(id, expired, false, MonotonicClock::now());
        });
    }
    session.clearResultTimer->start(static_cast<int>(config_.phaseTimeout.count()));
    rememberSent(id, sequence, ble_wire::emergencyClear, outcome.dispatchedAt);
    armTimeout(id, config_.phaseTimeout);
    return true;
}
void BleTransport::sendEmergencyStop(RobotId id)
{
    auto& session = sessions_.at(id);
    if (!session.nativeReady || !session.info
        || (session.state != ConnectionState::Connected && session.state != ConnectionState::Connecting)) return;
    if (!session.emergencyRequested || session.emergencyConfirmed) return;
    if (!session.emergencyTimer) {
        session.emergencyTimer = std::make_unique<QTimer>();
        QObject::connect(session.emergencyTimer.get(), &QTimer::timeout, this, [this, id] { sendEmergencyStop(id); });
    }
    if (!session.emergencyTimer->isActive()) session.emergencyTimer->start(static_cast<int>(config_.emergencyStopRetry.count()));
    const auto sequence = session.transmitSequence;
    // Dedicated E-stop: no authorization and no outgoing protection (v1 latches on any
    // write); the request deliberately carries no protection step.
    const auto outcome = backend_->write(session.token, {sequence, true, {}, false, {}});
    if (!outcome.dispatched) {
        // Backpressure cannot accumulate an unbounded native E-stop queue.
        if (outcome.code != TransportErrorCode::Unavailable)
            fault(id, outcome.code, outcome.error, TransportOperation::SendCommand);
        return;
    }
    ++session.transmitSequence;
    session.emergencyWriting = sequence;
    rememberSent(id, sequence, ble_wire::emergencyStop, outcome.dispatchedAt);
    if (!session.emergencyWriteTimer) {
        session.emergencyWriteTimer = std::make_unique<QTimer>();
        session.emergencyWriteTimer->setSingleShot(true);
        QObject::connect(session.emergencyWriteTimer.get(), &QTimer::timeout, this, [this, id] {
            fault(id, TransportErrorCode::BackendFailure, "Emergency-stop ATT confirmation timed out", TransportOperation::SendCommand);
        });
    }
    session.emergencyWriteTimer->start(static_cast<int>(config_.phaseTimeout.count()));
}
void BleTransport::confirmEmergencyStop(RobotId id)
{
    auto& session = sessions_.at(id);
    session.emergencyConfirmed = true;
    session.emergencyWriting.reset();
    if (session.emergencyWriteTimer) session.emergencyWriteTimer->stop();
    if (session.emergencyTimer) session.emergencyTimer->stop();
    if (session.state == ConnectionState::Connecting && session.nativeReady) {
        session.timer->stop();
        changePhase(id, BlePhase::Ready);
        changeState(id, ConnectionState::Connected);
    }
}
void BleTransport::receive(std::uint64_t token, BleEndpoint endpoint, const QByteArray& bytes, Timestamp at)
{
    const auto id = findToken(token);
    if (!id) return;
    auto& session = sessions_.at(*id);
    if (!session.nativeReady || (session.state != ConnectionState::Connected && session.state != ConnectionState::Connecting)) return;
    // Incoming verification before any decoding or state update. A refused notification is
    // never delivered and counts as invalid input (it never enables velocity).
    const auto verified = session.security
        ? security_->verifyIncoming(*id, endpoint,
              {reinterpret_cast<const std::uint8_t*>(bytes.constData()), static_cast<std::size_t>(bytes.size())})
        : BleProtectedPayload{std::nullopt, false, "no security session"};
    const auto decoded = verified.bytes ? decodeBleNotification(endpoint, *verified.bytes)
        : BleDecodeResult{std::nullopt, TransportErrorCode::InvalidTelemetry,
                          "BLE notification refused by session security: " + verified.reason};
    if (!decoded.frame) {
        session.robotState = BleRobotState::Fault; // Unknown input never enables velocity.
        if (session.pending && std::holds_alternative<VelocityCommand>(session.pending->payload)) session.pending.reset();
        if (++session.invalidNotifications >= config_.maximumInvalidNotifications)
            fault(*id, decoded.code, decoded.error, TransportOperation::ReceiveTelemetry);
        else error(*id, TransportOperation::ReceiveTelemetry, decoded.code, decoded.error);
        return;
    }
    session.invalidNotifications = 0;
    const auto accepted = session.receiveSequence.accept(decoded.frame->sequence);
    if (!accepted) {
        if (log_) log_->debug("BLE duplicate/old notification dropped token=" + std::to_string(token)
            + " wire_sequence=" + std::to_string(decoded.frame->sequence), *id);
        return;
    }
    if (log_) log_->debug("BLE rx token=" + std::to_string(token) + " wire_sequence=" + std::to_string(decoded.frame->sequence)
        + " unwrapped_sequence=" + std::to_string(accepted->unwrapped) + " gap=" + std::to_string(accepted->gap)
        + " steady_us=" + std::to_string(steadyMicroseconds(at)), *id);
    // Both notification forms carry authoritative robot safety state.
    const auto applySafetyState = [&](BleRobotState state, TransportOperation operation) {
        session.robotState = state;
        if (state == BleRobotState::EmergencyStop || state == BleRobotState::Fault) {
            session.emergencyRequested = true;
            if (session.pending && std::holds_alternative<VelocityCommand>(session.pending->payload))
                session.pending.reset();
            // Fault confirms inhibited motion and can finish connection setup.
            // The emergency latch continues to block Velocity.
            confirmEmergencyStop(*id);
            if (state == BleRobotState::Fault && !session.faultReported) {
                session.faultReported = true;
                error(*id, operation, TransportErrorCode::RobotFault, "Robot reports fault");
            }
            if (state == BleRobotState::Fault && session.clearRequest) {
                const auto request = *session.clearRequest;
                session.clearRequest.reset();
                session.clearSequence.reset();
                if (session.clearResultTimer) session.clearResultTimer->stop();
                if (auto sink = sink_.lock()) sink->onEmergencyClearResult(*id, request, false, at);
            }
        }
    };
    if (const auto* telemetry = std::get_if<BleTelemetryFrame>(&decoded.frame->payload)) {
        applySafetyState(telemetry->state, TransportOperation::ReceiveTelemetry);
        if (telemetry->state != BleRobotState::EmergencyStop && telemetry->state != BleRobotState::Fault && session.emergencyRequested && !session.clearRequest) {
            session.emergencyConfirmed = false;
            sendEmergencyStop(*id);
        }
        if (log_) {
            std::ostringstream message;
            message.imbue(std::locale::classic());
            message << "BLE telemetry state=" << static_cast<unsigned>(telemetry->state)
                << " command_expired=" << telemetry->commandExpired << " battery_low=" << telemetry->batteryLow
                << " robot_uptime_ms=" << telemetry->uptimeMilliseconds << " last_accepted_sequence=";
            if (telemetry->lastAcceptedSequence) message << *telemetry->lastAcceptedSequence;
            else message << "unknown";
            log_->debug(message.str(), *id);
        }
        if (auto sink = sink_.lock()) sink->onTelemetry({*id, at, telemetry->batteryVolts,
            telemetry->linearMetersPerSecond, telemetry->angularRadiansPerSecond,
            {currentTransportModelVersion, accepted->unwrapped},
            operatingState(telemetry->state)});
    } else {
        const auto& result = std::get<BleCommandResultFrame>(decoded.frame->payload);
        applySafetyState(result.result == ble_wire::robotFault || result.state == BleRobotState::Fault ? BleRobotState::Fault
            : result.result == ble_wire::emergencyStopLatched ? BleRobotState::EmergencyStop : result.state, TransportOperation::SendCommand);
        if (result.state != BleRobotState::Fault && result.result != ble_wire::robotFault
            && (result.state == BleRobotState::EmergencyStop || result.result == ble_wire::emergencyStopLatched))
            error(*id, TransportOperation::SendCommand, TransportErrorCode::EmergencyStopLatched, "Robot reports E-stop");
        const auto sent = std::find_if(session.sent.begin(), session.sent.end(), [&](const auto& entry) {
            return entry.sequence == result.commandSequence && entry.type == result.commandType;
        });
        if (log_) {
            std::string message = "BLE result command_sequence=" + std::to_string(result.commandSequence)
                + " command_type=" + std::to_string(result.commandType) + " result=" + bleResultName(result.result)
                + " state=" + std::to_string(static_cast<unsigned>(result.state));
            if (sent != session.sent.end() && at >= sent->at)
                message += " round_trip_us=" + std::to_string(std::chrono::duration_cast<std::chrono::microseconds>(at - sent->at).count());
            else message += " round_trip_us=unknown";
            log_->debug(message, *id);
        }
        if (session.emergencyRequested && result.commandType == ble_wire::emergencyStop && result.result == ble_wire::accepted && sent != session.sent.end())
            confirmEmergencyStop(*id);
        if (result.commandType == ble_wire::emergencyClear && session.clearSequence == result.commandSequence && session.clearRequest
            && sent != session.sent.end()) {
            const auto request = *session.clearRequest;
            session.clearSequence.reset();
            session.clearRequest.reset();
            if (session.clearResultTimer) session.clearResultTimer->stop();
            const bool accepted = result.result == ble_wire::accepted && result.state == BleRobotState::Idle;
            if (accepted) { session.emergencyRequested = false; session.emergencyConfirmed = false; }
            if (auto sink = sink_.lock()) sink->onEmergencyClearResult(*id, request, accepted, at);
        } else if (result.commandType == ble_wire::emergencyClear && session.emergencyRequested && sent != session.sent.end()) {
            // A late clear may follow a newer E-stop or clear attempt. Cancel
            // the newer attempt and reassert; no prior result can unlock it.
            const auto canceled = session.clearRequest;
            session.clearRequest.reset();
            session.clearSequence.reset();
            if (session.clearResultTimer) session.clearResultTimer->stop();
            session.emergencyConfirmed = false;
            sendEmergencyStop(*id);
            if (canceled) if (auto sink = sink_.lock()) sink->onEmergencyClearResult(*id, *canceled, false, at);
        }
        if (result.result != ble_wire::accepted && result.result != ble_wire::emergencyStopLatched && result.result != ble_wire::robotFault) error(*id, TransportOperation::SendCommand, bleRejectionCode(result.result),
            std::string{"Robot rejected command wire_sequence="} + std::to_string(result.commandSequence) + ": " + bleResultName(result.result));
    }
}
BleOutgoingProtection BleTransport::outgoingProtection(RobotId id)
{
    // The policy outlives the backend's synchronous write; the lambda is used only there.
    return [security = security_, id](BleEndpoint endpoint, std::span<const std::uint8_t> bytes) {
        return security->protectOutgoing(id, endpoint, bytes);
    };
}
std::optional<TransportSecurityStatus> BleTransport::securityStatus(RobotId id) const
{
    const auto found = sessions_.find(id);
    if (found == sessions_.end()) return std::nullopt;
    return found->second.security;
}
std::optional<RobotMotionLimits> BleTransport::motionLimits(RobotId id) const
{
    // Robot Info is kept from the identity read; expose it only for a Connected session.
    const auto found = sessions_.find(id);
    if (found == sessions_.end() || found->second.state != ConnectionState::Connected || !found->second.info)
        return std::nullopt;
    return toRobotMotionLimits(*found->second.info);
}
} // namespace micro_robot
