#pragma once
#include "transport/IRobotTransport.hpp"
#include "transport/ble/IBleBackend.hpp"
#include "infrastructure/logging/Logger.hpp"

#include <QTimer>

#include <map>
#include <deque>
#include <memory>
#include <vector>

namespace micro_robot {
// BLE Central adapter with bounded command handoff and validated notifications.
// No autonomous motion, high-level safety policy or simulated data is generated.
// Owning Qt event-loop thread only. Requests/events are deferred. Observe domain
// connections via IRobotTransport; scan/phase signals are optional diagnostics.
// Disconnect active robots and await terminal states before destruction.
// Session security (#157): `security` is called when a session becomes ready, before
// Velocity and ClearEmergencyStop, on every incoming notification and (through the
// backend) on every outgoing frame except the dedicated E-stop. It must suit
// config.securityMode; SecureRequired refuses the restricted-lab pass-through.
class BleTransport final : public QObject, public IRobotTransport {
    Q_OBJECT
public:
    BleTransport(std::unique_ptr<IBleBackend> backend, std::shared_ptr<IBleSessionSecurity> security,
                 BleTransportConfig config = {}, std::optional<LogChannel> log = std::nullopt);
    ~BleTransport() override;
    void setEventSink(std::weak_ptr<IRobotTransportEvents> sink) override;
    [[nodiscard]] ConnectionState connectionState(RobotId id) const override;
    void connect(RobotId id) override;
    void disconnect(RobotId id) override;
    void sendCommand(RobotId id, const RobotCommand& command) override;
    void cancelPendingMotion(RobotId id) override;
    // Latched dedicated E-stop retries and reasserts before reconnect. Explicit
    // clear requires a correlated accepted Idle result; ATT handoff is insufficient.
    [[nodiscard]] bool supportsEmergencyStop() const noexcept override { return true; }
    void requestEmergencyStop(RobotId id) override;
    [[nodiscard]] bool supportsEmergencyClear() const noexcept override { return true; }
    bool requestEmergencyClear(RobotId id, std::uint64_t request) override;
    [[nodiscard]] std::optional<TransportSecurityStatus> securityStatus(RobotId id) const override;
    [[nodiscard]] std::optional<RobotMotionLimits> motionLimits(RobotId id) const override;
    void startDiscovery();
    void cancelDiscovery(); // Cancels robots still awaiting this scan, not active links.
    [[nodiscard]] bool discovering() const noexcept { return scanning_; }
    [[nodiscard]] const std::vector<BleDevice>& devices() const noexcept { return devices_; }
    [[nodiscard]] BlePhase phase(RobotId id) const;
signals:
    void discoveryChanged();
    void discoveryError(QString message);
    void phaseChanged(micro_robot::RobotId id, micro_robot::BlePhase phase);
private:
    // Truncation to whole milliseconds must not fire the velocity pacing timer early.
    static constexpr std::chrono::milliseconds PumpTimerRoundUp{1};
    struct Session {
        std::uint64_t token{};
        ConnectionState state{ConnectionState::Disconnected};
        BlePhase phase{BlePhase::Disconnected};
        std::unique_ptr<QTimer> timer;
        std::optional<BleRobotInfo> info;
        std::optional<TransportSecurityStatus> security; // Set once the security session is established.
        BleReceiveSequence receiveSequence;
        std::uint16_t transmitSequence{};
        std::optional<RobotCommand> pending;
        std::optional<std::uint16_t> writing, emergencyWriting, clearSequence;
        std::optional<std::uint64_t> clearRequest;
        std::optional<Timestamp> lastVelocityAt;
        bool pumpScheduled{}, nativeReady{}, emergencyRequested{}, emergencyConfirmed{};
        bool faultReported{};
        BleRobotState robotState{BleRobotState::Idle};
        std::size_t invalidNotifications{};
        std::unique_ptr<QTimer> pumpTimer, emergencyTimer, emergencyWriteTimer, clearResultTimer;
        struct Sent { std::uint16_t sequence{}; std::uint8_t type{}; Timestamp at{}; };
        std::deque<Sent> sent;
    };
    void beginScan();
    void finishScan(bool cancelled, const QString& error = {});
    void beginConnect(RobotId id);
    void beginDisconnect(RobotId id);
    void changePhase(RobotId id, BlePhase phase);
    void changeState(RobotId id, ConnectionState state);
    void error(RobotId id, TransportOperation operation, TransportErrorCode code, const std::string& message);
    void fault(RobotId id, TransportErrorCode code, const std::string& message,
               std::optional<TransportOperation> operation = {});
    // Ends the session for a backend close/loss; unexpected ones report link loss.
    void endLink(std::uint64_t token, const std::string& diagnostic);
    [[nodiscard]] std::optional<RobotId> findToken(std::uint64_t token) const;
    void armTimeout(RobotId id, std::chrono::milliseconds duration);
    void clearIo(RobotId id, Session& session);
    [[nodiscard]] BleOutgoingProtection outgoingProtection(RobotId id);
    void schedulePump(RobotId id);
    void pump(RobotId id);
    void sendEmergencyStop(RobotId id);
    void confirmEmergencyStop(RobotId id);
    void rememberSent(RobotId id, std::uint16_t sequence, std::uint8_t type, Timestamp at,
                      std::optional<std::uint64_t> domainSequence = {});
    void receive(std::uint64_t token, BleEndpoint endpoint, const QByteArray& bytes, Timestamp at);
    std::unique_ptr<IBleBackend> backend_;
    std::shared_ptr<IBleSessionSecurity> security_;
    BleTransportConfig config_;
    std::optional<LogChannel> log_;
    std::weak_ptr<IRobotTransportEvents> sink_;
    std::map<RobotId, Session> sessions_;
    std::vector<BleDevice> devices_;
    QTimer scanTimer_;
    std::uint64_t nextToken_{};
    std::uint64_t scanToken_{};
    bool scanning_{};
};
} // namespace micro_robot
Q_DECLARE_METATYPE(micro_robot::RobotId)
