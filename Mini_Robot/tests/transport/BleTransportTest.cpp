#include "CommandPriorityScenarios.hpp"
#include "transport/ble/BleTransport.hpp"
#include "app/RobotManager.hpp"
#include "transport/ble/QtBleBackend.hpp"
#if defined(MICRO_ROBOT_BLE_WITH_DESKTOP)
#include "app/DesktopController.hpp"
#include "app/LiveVisualController.hpp"
#include "tracking/MetricTracking.hpp"
#endif

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QThread>
#include <gtest/gtest.h>

#include <functional>
#include <algorithm>
#include <set>

namespace {
using namespace micro_robot;
using namespace std::chrono_literals;
constexpr RobotId robot{7};
void drain()
{
    for (int i = 0; i < 10; ++i) QCoreApplication::processEvents();
}
bool until(const std::function<bool()>& predicate)
{
    QElapsedTimer timer;
    timer.start();
    while (!predicate() && timer.elapsed() < 2000) {
        QCoreApplication::processEvents();
        QThread::yieldCurrentThread();
    }
    return predicate();
}
class FakeBleBackend final : public IBleBackend {
public:
    void scan(std::uint64_t token, std::size_t limit) override { scanToken = token; maximumDevices = limit; ++scans; }
    void stopScan() override { ++stops; }
    void open(std::uint64_t token, const std::string& key, RobotId expected) override
    { links[expected] = token; lastKey = key; ++opens; }
    void close(std::uint64_t token) override { lastClosed = token; ++closes; }
    void release(std::uint64_t token) override { released.push_back(token); }
    void ready(std::uint64_t token)
    {
        BleRobotInfo info{robot, 300, 6000, 500, 100};
        for (const auto& [id, value] : links) if (value == token) info.robotId = id;
        emit IBleBackend::ready(token, info);
    }
    BleWriteOutcome write(std::uint64_t token, const BleWriteRequest& request) override
    {
        if (writeError) return {false, {}, *writeError, "Injected write failure"};
        const auto now = MonotonicClock::now() + dispatchDelay;
        const auto encoded = request.emergencyStop
            ? BleEncodeResult{encodeBleEmergencyStop(request.sequence), TransportErrorCode::InvalidCommand, {}}
            : request.emergencyClear
                ? BleEncodeResult{encodeBleEmergencyClear(request.sequence), TransportErrorCode::InvalidCommand, {}}
                : encodeBleCommand(request.command, BleRobotInfo{robot, 300, 6000, 500, 100}, request.sequence, now);
        if (!encoded.frame) return {false, {}, encoded.code, encoded.error};
        auto frame = *encoded.frame;
        if (auto refused = applyBleOutgoingProtection(request, frame)) return {false, {}, TransportErrorCode::InvalidCommand, *refused};
        writes.push_back({token, request, frame});
        if (completeWrites) emit written(token, request.sequence);
        return {true, now, TransportErrorCode::BackendFailure, {}};
    }
    void found(const std::string& key = "opaque-a", const std::string& name = "MR-7")
    { emit deviceFound(scanToken, {key, name, {}, {}}); }
    void finish() { emit scanFinished(scanToken); }
    std::uint64_t scanToken{}, lastClosed{};
    std::size_t maximumDevices{};
    std::map<RobotId, std::uint64_t> links;
    std::vector<std::uint64_t> released;
    std::string lastKey;
    int scans{}, stops{}, opens{}, closes{};
    struct Write { std::uint64_t token; BleWriteRequest request; EncodedBleCommand frame; };
    std::vector<Write> writes;
    bool completeWrites{true};
    Duration dispatchDelay{};
    std::optional<TransportErrorCode> writeError;
};
class Events final : public IRobotTransportEvents {
public:
    BleTransport* transport{};
    std::vector<ConnectionState> states;
    std::vector<TransportError> errors;
    std::function<void(ConnectionState)> onState;
    int telemetry{};
    std::vector<std::pair<std::uint64_t, bool>> clears;
    void onEmergencyClearResult(RobotId, std::uint64_t request, bool accepted, Timestamp) override
    { clears.emplace_back(request, accepted); }
    std::vector<RobotTelemetry> samples;
    void onConnectionStateChanged(RobotId id, ConnectionState state, Timestamp) override
    {
        EXPECT_EQ(transport->connectionState(id), state);
        states.push_back(state);
        if (onState) onState(state);
    }
    void onTelemetry(const RobotTelemetry& sample) override { ++telemetry; samples.push_back(sample); }
    void onTransportError(const TransportError& error) override { errors.push_back(error); }
};
class MemoryLog final : public ILogSink {
public:
    void write(const LogRecord& record) override { records.push_back(record); }
    std::vector<LogRecord> records;
    bool contains(const std::string& text) const
    {
        return std::any_of(records.begin(), records.end(), [&](const auto& r) { return r.message.find(text) != std::string::npos; });
    }
};
BleTransportConfig restrictedLab(BleTransportConfig config = {})
{
    config.securityMode = BleSecurityMode::RestrictedLabPassThrough;
    return config;
}
struct Fixture {
    Logger logger{LogLevel::Debug};
    std::shared_ptr<MemoryLog> logs = std::make_shared<MemoryLog>();
    FakeBleBackend* backend{};
    std::unique_ptr<BleTransport> transport;
    std::shared_ptr<Events> events = std::make_shared<Events>();
    // Default: the explicitly selected restricted-lab pass-through, as in the application.
    explicit Fixture(BleTransportConfig config = {}, std::shared_ptr<IBleSessionSecurity> security = {})
    {
        auto implementation = std::make_unique<FakeBleBackend>();
        backend = implementation.get();
        logger.addSink(logs);
        if (!security) {
            security = makeRestrictedLabPassThroughSecurity();
            config.securityMode = BleSecurityMode::RestrictedLabPassThrough;
        }
        transport = std::make_unique<BleTransport>(std::move(implementation), std::move(security), config,
                                                   logger.channel("ble"));
        events->transport = transport.get();
        transport->setEventSink(events);
    }
    void connecting()
    {
        transport->connect(robot);
        drain();
        backend->found(); backend->finish(); drain();
        ASSERT_EQ(transport->phase(robot), BlePhase::Connecting);
    }
    void ready()
    {
        connecting();
        emit backend->ready(backend->links.at(robot)); drain();
        ASSERT_EQ(transport->connectionState(robot), ConnectionState::Connected);
    }
};
RobotCommand freshVelocity(double value = 0.15, Duration validity = 250ms)
{
    return {VelocityCommand{value, -0.5}, MonotonicClock::now(), validity};
}
QByteArray telemetryBytes(std::uint16_t sequence, unsigned state = 1)
{
    auto bytes = QByteArray::fromHex("018007000104020140e20100480f94000080");
    bytes[2] = static_cast<char>(sequence); bytes[3] = static_cast<char>(sequence >> 8);
    bytes[4] = static_cast<char>(state);
    return bytes;
}
QByteArray resultBytes(std::uint16_t sequence, std::uint16_t commandSequence = 0,
                       unsigned code = 0, unsigned type = 2, unsigned state = 1)
{
    auto bytes = QByteArray::fromHex("018108000000020001");
    bytes[2] = static_cast<char>(sequence); bytes[3] = static_cast<char>(sequence >> 8);
    bytes[4] = static_cast<char>(commandSequence); bytes[5] = static_cast<char>(commandSequence >> 8);
    bytes[6] = static_cast<char>(type); bytes[7] = static_cast<char>(code); bytes[8] = static_cast<char>(state);
    return bytes;
}
TEST(BleTransportTest, DefersRequestsAndPublishesReadyOnlyAfterBackendSetup)
{
    Fixture f;
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Disconnected);
    f.transport->connect(robot);
    f.transport->connect(robot);
    EXPECT_TRUE(f.events->states.empty());
    drain();
    EXPECT_EQ(f.backend->scans, 1);
    EXPECT_EQ(f.transport->phase(robot), BlePhase::Scanning);
    f.backend->found(); f.backend->finish(); drain();
    EXPECT_EQ(f.backend->opens, 1);
    EXPECT_EQ(f.backend->lastKey, "opaque-a");
    for (const auto phase : {BlePhase::DiscoveringServices, BlePhase::DiscoveringCharacteristics,
                            BlePhase::ReadingIdentity, BlePhase::EnablingNotifications}) {
        emit f.backend->phaseChanged(f.backend->links.at(robot), phase); drain();
        EXPECT_EQ(f.transport->phase(robot), phase);
        EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Connecting);
    }
    emit f.backend->ready(f.backend->links.at(robot)); drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Connected);
    EXPECT_EQ(f.transport->phase(robot), BlePhase::Ready);
    EXPECT_EQ(f.events->telemetry, 0);
}
TEST(BleTransportTest, DiscoveryDeduplicatesUpdatesBoundsInventoryAndKeepsUnknownNames)
{
    BleTransportConfig config;
    config.maximumDevices = 2;
    Fixture f{config};
    f.transport->startDiscovery(); drain();
    f.backend->found("a", "MR-7");
    f.backend->found("a", "MR-8");
    f.backend->found("b", "anonymous");
    f.backend->found("c", "MR-9"); drain();
    ASSERT_EQ(f.transport->devices().size(), 2U);
    EXPECT_EQ(f.transport->devices()[0].advertisedId, RobotId{8});
    EXPECT_FALSE(f.transport->devices()[1].advertisedId);
    EXPECT_FALSE(f.transport->devices()[0].address); // No fabricated macOS address.
    EXPECT_EQ(f.backend->maximumDevices, 2U);
    f.transport->cancelDiscovery(); drain();
    EXPECT_FALSE(f.transport->discovering());
}
TEST(BleTransportTest, RejectsMissingAndAmbiguousIdentitiesWithoutOpeningALink)
{
    for (bool ambiguous : {false, true}) {
        Fixture f;
        f.transport->connect(robot); drain();
        if (ambiguous) { f.backend->found("a"); f.backend->found("b"); }
        f.backend->finish(); drain();
        EXPECT_EQ(f.backend->opens, 0);
        EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Fault);
        ASSERT_EQ(f.events->errors.size(), 1U);
        EXPECT_EQ(f.events->errors[0].code, TransportErrorCode::Unavailable);
        EXPECT_NE(f.events->errors[0].message.find(ambiguous ? "Ambiguous" : "not found"), std::string::npos);
    }
}
TEST(BleTransportTest, CancelPendingScanAndConnectionIgnoresLateResults)
{
    Fixture f;
    f.transport->connect(robot); drain();
    f.transport->disconnect(robot); drain();
    f.backend->found(); f.backend->finish(); drain();
    EXPECT_EQ(f.backend->opens, 0);
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Disconnected);
    f.connecting();
    const auto token = f.backend->links.at(robot);
    f.transport->disconnect(robot); drain();
    emit f.backend->ready(token); drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Disconnecting);
    emit f.backend->closed(token); drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Disconnected);
    emit f.backend->ready(token); drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Disconnected);
}
TEST(BleTransportTest, RepeatedConnectDisconnectResetsSessionAndRejectsOldTokens)
{
    Fixture f;
    std::uint64_t old{};
    for (int cycle = 0; cycle < 3; ++cycle) {
        f.ready();
        const auto token = f.backend->links.at(robot);
        EXPECT_NE(token, old);
        emit f.backend->failed(old, TransportErrorCode::BackendFailure, "Late failure"); drain();
        EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Connected);
        f.transport->disconnect(robot); f.transport->disconnect(robot); drain();
        emit f.backend->closed(token); drain();
        EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Disconnected);
        old = token;
    }
    EXPECT_EQ(f.backend->closes, 3);
}
TEST(BleTransportTest, ExposesRobotInfoLimitsOnlyForTheConnectedSessionThatReadThem)
{
    // #336: the desktop's velocity ceilings follow each session's Robot Info.
    Fixture f;
    EXPECT_FALSE(f.transport->motionLimits(robot));
    f.connecting();
    EXPECT_FALSE(f.transport->motionLimits(robot));
    emit f.backend->ready(f.backend->links.at(robot)); drain();
    auto limits = f.transport->motionLimits(robot);
    ASSERT_TRUE(limits);
    EXPECT_DOUBLE_EQ(limits->maximumLinearMetersPerSecond, 0.3);
    EXPECT_DOUBLE_EQ(limits->maximumAngularRadiansPerSecond, 6.0);
    EXPECT_EQ(limits->maximumCommandValidity, 500ms);
    const auto token = f.backend->links.at(robot);
    f.transport->disconnect(robot); drain();
    EXPECT_FALSE(f.transport->motionLimits(robot)) << "a disconnecting session no longer bounds commands";
    emit f.backend->closed(token); drain();
    EXPECT_FALSE(f.transport->motionLimits(robot));

    // A new session with different Robot Info reports its own limits, never the old ones.
    f.connecting();
    emit f.backend->IBleBackend::ready(f.backend->links.at(robot), BleRobotInfo{robot, 100, 5000, 200, 100}); drain();
    ASSERT_EQ(f.transport->connectionState(robot), ConnectionState::Connected);
    limits = f.transport->motionLimits(robot);
    ASSERT_TRUE(limits);
    EXPECT_DOUBLE_EQ(limits->maximumLinearMetersPerSecond, 0.1);
    EXPECT_DOUBLE_EQ(limits->maximumAngularRadiansPerSecond, 5.0);
    EXPECT_EQ(limits->maximumCommandValidity, 200ms);
}
TEST(BleTransportTest, RepeatedUnexpectedLinkLossReconnectsWithoutLeakingOrReplayingSessions)
{
    Fixture f;
    std::uint64_t previous{};
    for (int cycle = 0; cycle < 5; ++cycle) {
        f.ready();
        const auto token = f.backend->links.at(robot);
        EXPECT_NE(token, previous);
        const auto errorsBefore = f.events->errors.size();
        emit f.backend->closed(token); drain();
        EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Disconnected);
        ASSERT_EQ(f.events->errors.size(), errorsBefore + 1U);
        EXPECT_EQ(f.events->errors.back().code, TransportErrorCode::LinkLost);
        EXPECT_EQ(f.backend->released.back(), token);
        if (previous != 0) {
            emit f.backend->closed(previous); drain();
            EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Disconnected);
            EXPECT_EQ(f.events->errors.size(), errorsBefore + 1U);
        }
        previous = token;
    }
    EXPECT_EQ(f.backend->released.size(), 5U);
    EXPECT_EQ(f.backend->closes, 0);
    f.ready();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Connected);
}
TEST(BleTransportTest, NativeLinkLossIsRecoverableAndKeepsTheDiagnostic)
{
    Fixture f;
    f.ready();
    const auto token = f.backend->links.at(robot);
    emit f.backend->lost(token, QStringLiteral("Qt RemoteHostClosedError: Remote device closed the connection"));
    drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Disconnected);
    ASSERT_EQ(f.events->errors.size(), 1U);
    EXPECT_EQ(f.events->errors.back().operation, TransportOperation::Disconnect);
    EXPECT_EQ(f.events->errors.back().code, TransportErrorCode::LinkLost);
    EXPECT_NE(f.events->errors.back().message.find("Remote device closed the connection"), std::string::npos);
    EXPECT_EQ(f.backend->released.back(), token);
    emit f.backend->closed(token); drain(); // The later native `disconnected` is fenced.
    EXPECT_EQ(f.events->errors.size(), 1U);
}
TEST(BleTransportTest, LocalAdapterFailureOnAnEstablishedLinkFaultsInsteadOfPassingAsLinkLoss)
{
    Fixture f;
    f.ready();
    const auto token = f.backend->links.at(robot);
    emit f.backend->failed(token, TransportErrorCode::Unavailable,
                           QStringLiteral("Qt InvalidBluetoothAdapterError: Bluetooth adapter not found"));
    drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Fault);
    ASSERT_EQ(f.events->errors.size(), 1U);
    EXPECT_NE(f.events->errors.back().operation, TransportOperation::Disconnect);
    EXPECT_NE(f.events->errors.back().message.find("InvalidBluetoothAdapterError"), std::string::npos);
}
TEST(BleTransportTest, AdapterFailureDuringExplicitDisconnectFaultsAndIsNotClassifiedAsLinkLoss)
{
    Fixture f;
    f.ready();
    const auto token = f.backend->links.at(robot);
    f.transport->disconnect(robot); drain();
    ASSERT_EQ(f.transport->connectionState(robot), ConnectionState::Disconnecting);
    emit f.backend->failed(token, TransportErrorCode::Unavailable,
                           QStringLiteral("Qt InvalidBluetoothAdapterError: Bluetooth adapter not found"));
    drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Fault);
    ASSERT_EQ(f.events->errors.size(), 1U);
    const auto& error = f.events->errors.back();
    EXPECT_EQ(error.operation, TransportOperation::Disconnect);
    EXPECT_EQ(error.code, TransportErrorCode::Unavailable);
    EXPECT_FALSE(isRecoverableLinkLoss(error));
    EXPECT_NE(error.message.find("InvalidBluetoothAdapterError"), std::string::npos);
    emit f.backend->closed(token); drain(); // The later native `disconnected` is fenced.
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Fault);
    EXPECT_EQ(f.events->errors.size(), 1U);
}
TEST(BleTransportTest, LinkLossDuringSetupEndsDisconnectedAndRecoversWithANewScan)
{
    Fixture f;
    f.connecting();
    const auto token = f.backend->links.at(robot);
    emit f.backend->closed(token); drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Disconnected);
    ASSERT_EQ(f.events->errors.size(), 1U);
    EXPECT_EQ(f.events->errors.back().operation, TransportOperation::Disconnect);
    EXPECT_EQ(f.events->errors.back().code, TransportErrorCode::LinkLost);
    emit f.backend->ready(token); drain(); // A late setup completion is fenced.
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Disconnected);
    const auto scans = f.backend->scans;
    f.ready();
    EXPECT_EQ(f.backend->scans, scans + 1);
}
TEST(BleTransportTest, RepeatedLinkLossThroughRobotManagerRestoresTelemetryWithoutStaleMotion)
{
    constexpr int kLifecycleStressCycles = 50;
    constexpr Duration kLongValidity = 10s; // Freshness alone cannot reject the old intent.
    Fixture f;
    WorldModel world;
    RobotManager robots{*f.transport, world};
    const RobotId second{8};
    ASSERT_TRUE(robots.addRobot(robot, MonotonicClock::now()));
    ASSERT_TRUE(robots.addRobot(second, MonotonicClock::now()));
    ASSERT_TRUE(robots.connect(second)); drain();
    f.backend->found("opaque-b", "MR-8"); f.backend->finish(); drain();
    const auto secondToken = f.backend->links.at(second);
    emit f.backend->ready(secondToken); drain();
    ASSERT_EQ(robots.connectionState(second), ConnectionState::Connected);

    std::set<std::uint64_t> tokens;
    std::optional<RobotCommand> previousIntent;
    int explicitDisconnects{};
    for (int cycle = 0; cycle < kLifecycleStressCycles; ++cycle) {
        SCOPED_TRACE(cycle);
        ASSERT_TRUE(robots.connect(robot)); drain();
        f.backend->found("opaque-a", "MR-7"); f.backend->finish(); drain();
        const auto token = f.backend->links.at(robot);
        ASSERT_TRUE(tokens.insert(token).second); // Every session is a new generation.
        emit f.backend->ready(token); drain();
        ASSERT_EQ(robots.connectionState(robot), ConnectionState::Connected);
        EXPECT_EQ(robots.session(robot)->safety, DesktopSafetyState::Ready);
        const auto onToken = [&] {
            return std::count_if(f.backend->writes.begin(), f.backend->writes.end(),
                                 [&](const auto& write) { return write.token == token; });
        };
        EXPECT_EQ(onToken(), 0); // No stale motion is sent automatically after reconnect.
        if (previousIntent) EXPECT_EQ(robots.sendCommand(robot, *previousIntent), CommandSubmission::StaleSession);

        // Both counters restart: the first frame of the session is accepted and
        // the first handoff uses wire sequence zero.
        emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(0), MonotonicClock::now()); drain();
        ASSERT_TRUE(robots.session(robot)->telemetry); // Reconnect restores telemetry.
        EXPECT_EQ(robots.session(robot)->telemetry->robotId, robot);
        EXPECT_EQ(robots.session(robot)->telemetry->metadata.sequence, 0U);
        const RobotCommand intent{VelocityCommand{0.15, -0.5}, MonotonicClock::now(), kLongValidity};
        ASSERT_EQ(robots.sendCommand(robot, intent), CommandSubmission::Submitted); drain();
        ASSERT_EQ(onToken(), 1);
        EXPECT_EQ(f.backend->writes.back().request.sequence, 0);
        previousIntent = intent;

        if (cycle % 2 == 0) {
            emit f.backend->closed(token); drain();
            ASSERT_TRUE(robots.session(robot)->lastError);
            EXPECT_EQ(robots.session(robot)->lastError->code, TransportErrorCode::LinkLost);
        } else {
            ASSERT_TRUE(robots.disconnect(robot)); drain();
            ++explicitDisconnects;
            emit f.backend->closed(token); drain();
        }
        EXPECT_EQ(robots.connectionState(robot), ConnectionState::Disconnected);
        EXPECT_EQ(robots.session(robot)->safety, DesktopSafetyState::LostConnection);
        EXPECT_FALSE(robots.session(robot)->safetyFault);
        EXPECT_EQ(robots.sendCommand(robot, intent), CommandSubmission::NotConnected);
        emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(1), MonotonicClock::now()); drain();
        EXPECT_FALSE(robots.session(robot)->telemetry); // Late frames of the old session are dropped.
        EXPECT_EQ(robots.connectionState(second), ConnectionState::Connected);
    }
    // Each session released its native link exactly once; the other robot was untouched.
    EXPECT_EQ(f.backend->released.size(), static_cast<std::size_t>(kLifecycleStressCycles));
    EXPECT_EQ(std::set<std::uint64_t>(f.backend->released.begin(), f.backend->released.end()), tokens);
    EXPECT_EQ(f.backend->closes, explicitDisconnects);
    EXPECT_EQ(robots.sessions().size(), 2U);
    emit f.backend->notification(secondToken, BleEndpoint::Telemetry, telemetryBytes(0), MonotonicClock::now()); drain();
    ASSERT_TRUE(robots.session(second)->telemetry);
    EXPECT_EQ(robots.session(second)->telemetry->robotId, second);
    robots.shutdown(); drain(); emit f.backend->closed(secondToken); drain();
    EXPECT_TRUE(robots.isStopped());
}
TEST(BleTransportTest, BackendErrorsAreTerminalAndRecoveryStartsANewScan)
{
    Fixture f;
    f.connecting();
    const auto token = f.backend->links.at(robot);
    emit f.backend->failed(token, TransportErrorCode::UnsupportedVersion, "Incompatible Robot Info"); drain();
    ASSERT_EQ(f.events->errors.size(), 1U);
    EXPECT_EQ(f.events->errors[0].code, TransportErrorCode::UnsupportedVersion);
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Fault);
    emit f.backend->ready(token); drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Fault);
    f.ready();
    EXPECT_NE(f.backend->links.at(robot), token);
}
TEST(BleTransportTest, ScanPermissionAdapterAndPowerFailuresAreDeferred)
{
    Fixture f;
    f.transport->connect(robot); drain();
    emit f.backend->failed(f.backend->scanToken, TransportErrorCode::Unavailable, "Bluetooth permission denied");
    EXPECT_TRUE(f.events->errors.empty());
    drain();
    ASSERT_EQ(f.events->errors.size(), 1U);
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Fault);
    EXPECT_NE(f.events->errors[0].message.find("permission"), std::string::npos);
}
TEST(BleTransportTest, TimesOutSilentScanAndEachSetupPhase)
{
    for (const auto phase : {BlePhase::Scanning, BlePhase::Connecting, BlePhase::DiscoveringServices,
                            BlePhase::DiscoveringCharacteristics, BlePhase::ReadingIdentity,
                            BlePhase::EnablingNotifications}) {
        BleTransportConfig config;
        config.scanTimeout = config.phaseTimeout = 15ms;
        Fixture f{config};
        if (phase == BlePhase::Scanning) { f.transport->connect(robot); drain(); }
        else {
            f.connecting();
            emit f.backend->phaseChanged(f.backend->links.at(robot), phase); drain();
        }
        ASSERT_TRUE(until([&] { return f.transport->connectionState(robot) == ConnectionState::Fault; }));
        ASSERT_EQ(f.events->errors.size(), 1U);
        EXPECT_EQ(f.events->errors[0].operation, TransportOperation::Connect);
    }
}
TEST(BleTransportTest, DisconnectTimeoutAndUnexpectedLinkLossAreRecoverable)
{
    Fixture f{BleTransportConfig{10000ms, 10000ms, 15ms}};
    f.ready();
    f.transport->disconnect(robot); drain();
    ASSERT_TRUE(until([&] { return f.transport->connectionState(robot) == ConnectionState::Fault; }));
    ASSERT_EQ(f.events->errors.size(), 1U);
    EXPECT_EQ(f.events->errors[0].operation, TransportOperation::Disconnect);
    f.ready();
    emit f.backend->closed(f.backend->links.at(robot)); drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Disconnected);
    ASSERT_EQ(f.events->errors.size(), 2U);
    EXPECT_EQ(f.events->errors.back().operation, TransportOperation::Disconnect);
    EXPECT_EQ(f.events->errors.back().code, TransportErrorCode::LinkLost);
    f.ready();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Connected);
}
TEST(BleTransportTest, CallbackDisconnectIsDeferredAndSinkReplacementIsSafe)
{
    Fixture f;
    f.events->onState = [&](ConnectionState state) {
        if (state == ConnectionState::Connected) {
            f.transport->disconnect(robot);
            EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Connected);
        }
    };
    f.connecting();
    emit f.backend->ready(f.backend->links.at(robot)); drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Disconnecting);
    f.transport->setEventSink({});
    const auto count = f.events->states.size();
    emit f.backend->closed(f.backend->links.at(robot)); drain();
    EXPECT_EQ(f.events->states.size(), count);
}
TEST(BleTransportTest, DifferentRobotsShareScanAndHaveIndependentLinkStates)
{
    Fixture f;
    f.transport->connect(robot); f.transport->connect(RobotId{8}); drain();
    EXPECT_EQ(f.backend->scans, 1);
    f.backend->found("a", "MR-7"); f.backend->found("b", "MR-8"); f.backend->finish(); drain();
    emit f.backend->ready(f.backend->links.at(robot));
    emit f.backend->failed(f.backend->links.at(RobotId{8}), TransportErrorCode::BackendFailure, "Missing service"); drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Connected);
    EXPECT_EQ(f.transport->connectionState(RobotId{8}), ConnectionState::Fault);
}
TEST(BleTransportTest, CommandsRequireConnectionValidFreshIntentAndSupportedVersion)
{
    Fixture f;
    RobotCommand command;
    command.payload = VelocityCommand{}; // Invalid freshness applies to motion only.
    f.transport->sendCommand(robot, command);
    EXPECT_TRUE(f.events->errors.empty()); drain();
    ASSERT_EQ(f.events->errors.size(), 1U);
    EXPECT_EQ(f.events->errors.back().code, TransportErrorCode::NotConnected);
    f.ready();
    f.transport->sendCommand(robot, command); drain();
    EXPECT_EQ(f.events->errors.back().code, TransportErrorCode::InvalidCommand);
    command = {VelocityCommand{0.15, -0.5}, MonotonicClock::now(), 250ms};
    f.transport->sendCommand(robot, command); drain();
    ASSERT_EQ(f.backend->writes.size(), 1U);
    EXPECT_EQ(f.backend->writes[0].frame.endpoint, BleEndpoint::Command);
    EXPECT_FALSE(f.backend->writes[0].frame.withResponse);
    command.metadata.modelVersion = 99;
    f.transport->sendCommand(robot, command); drain();
    EXPECT_EQ(f.events->errors.back().code, TransportErrorCode::UnsupportedVersion);
    EXPECT_EQ(f.events->telemetry, 0);
}
TEST(BleTransportTest, ConfigurationAndConstructionDoNotTouchBluetoothHardware)
{
    auto backend = makeQtBleBackend(); // Native scanner/controller allocated only on request.
    BleTransport transport{std::move(backend), makeRestrictedLabPassThroughSecurity(), restrictedLab()};
    EXPECT_FALSE(transport.discovering());
    EXPECT_EQ(transport.connectionState(robot), ConnectionState::Disconnected);
    EXPECT_THROW((BleTransport{std::make_unique<FakeBleBackend>(), makeRestrictedLabPassThroughSecurity(),
                               restrictedLab(BleTransportConfig{0ms})}), std::invalid_argument);
    // Tracked commands must stay below half the uint16 wire sequence range.
    BleTransportConfig tracked;
    tracked.maximumTrackedCommands = 32767;
    EXPECT_NO_THROW((BleTransport{std::make_unique<FakeBleBackend>(), makeRestrictedLabPassThroughSecurity(),
                                  restrictedLab(tracked)}));
    tracked.maximumTrackedCommands = 32768;
    EXPECT_THROW((BleTransport{std::make_unique<FakeBleBackend>(), makeRestrictedLabPassThroughSecurity(),
                               restrictedLab(tracked)}), std::invalid_argument);
}
TEST(BleTransportTest, QtBackendCapsOversizedNotificationsAt21BytesAndTheyStayRejected)
{
    // The copy the Qt backend emits for every received notification (QtBleBackend.cpp).
    for (const auto& valid : {telemetryBytes(1), resultBytes(1)}) {
        const auto endpoint = valid.size() == 18 ? BleEndpoint::Telemetry : BleEndpoint::CommandResult;
        EXPECT_EQ(boundBleNotificationCopy(valid), valid); // Exact v1 frames pass unchanged.
        auto oversized = valid;
        while (oversized.size() < 64) {
            oversized.append('\0');
            const auto copy = boundBleNotificationCopy(oversized);
            EXPECT_EQ(copy.size(), std::min<qsizetype>(oversized.size(), 21)) << oversized.size();
            EXPECT_EQ(copy, oversized.left(copy.size())) << oversized.size();
            const std::span<const std::uint8_t> view{reinterpret_cast<const std::uint8_t*>(copy.constData()),
                                                     static_cast<std::size_t>(copy.size())};
            EXPECT_FALSE(decodeBleNotification(endpoint, view).frame) << oversized.size();
        }
    }
    Fixture f;
    f.ready();
    auto oversized = telemetryBytes(20);
    oversized.append(QByteArray(46, '\0'));
    emit f.backend->notification(f.backend->links.at(robot), BleEndpoint::Telemetry,
                                 boundBleNotificationCopy(oversized), MonotonicClock::now()); drain();
    ASSERT_EQ(f.events->errors.size(), 1U);
    EXPECT_EQ(f.events->errors[0].operation, TransportOperation::ReceiveTelemetry);
    EXPECT_EQ(f.events->telemetry, 0);
}
TEST(BleTransportTest, RejectsBackendRobotInfoLimitsOutsideTheSignedWireRange)
{
    for (const bool linear : {true, false}) {
        for (const std::uint16_t limit : {std::uint16_t{32767}, std::uint16_t{32768}}) {
            Fixture f;
            f.connecting();
            BleRobotInfo info{robot, 300, 6000, 500, 100};
            (linear ? info.maximumLinearMillimetersPerSecond : info.maximumAngularMilliradiansPerSecond) = limit;
            emit f.backend->IBleBackend::ready(f.backend->links.at(robot), info); drain();
            EXPECT_EQ(f.transport->connectionState(robot) == ConnectionState::Connected, limit == 32767)
                << (linear ? "linear " : "angular ") << limit;
        }
    }
}
TEST(BleTransportTest, CancelsQueuedCallbacksOnDestructionAndUsesWeakSinks)
{
    Fixture f;
    f.connecting();
    const auto count = f.events->states.size();
    emit f.backend->ready(f.backend->links.at(robot)); // Queued but not dispatched.
    f.transport.reset();
    drain();
    EXPECT_EQ(f.events->states.size(), count);
    Fixture detached;
    detached.events.reset();
    detached.connecting();
    emit detached.backend->ready(detached.backend->links.at(robot)); drain();
    EXPECT_EQ(detached.transport->connectionState(robot), ConnectionState::Connected);
}
TEST(BleTransportTest, SharesPendingCommandPriorityWithSimulation)
{
    for (const auto& scenario : test::commandPriorityScenarios(MonotonicClock::now())) {
        SCOPED_TRACE(scenario.name);
        Fixture f; f.ready();
        for (const auto& command : scenario.pending) f.transport->sendCommand(robot, command);
        drain();
        ASSERT_EQ(f.backend->writes.size(), 1U);
        const auto& sent = f.backend->writes.back().request.command;
        EXPECT_EQ(std::holds_alternative<StopCommand>(sent.payload), scenario.stop);
        if (!scenario.stop) EXPECT_DOUBLE_EQ(std::get<VelocityCommand>(sent.payload).linearMetersPerSecond, scenario.linear);
    }
}
TEST(BleTransportTest, CoalescesLatestVelocityAndKeepsStopAheadOfUnsentMotion)
{
    Fixture f;
    f.ready();
    for (int i = 1; i <= 100; ++i) f.transport->sendCommand(robot, freshVelocity(i / 1000.0));
    EXPECT_TRUE(f.backend->writes.empty());
    drain();
    ASSERT_EQ(f.backend->writes.size(), 1U);
    EXPECT_EQ(f.backend->writes[0].frame.bytes[4], 100);
    f.backend->completeWrites = false;
    RobotCommand stop{StopCommand{}, MonotonicClock::now(), 500ms};
    f.transport->sendCommand(robot, stop); drain();
    ASSERT_EQ(f.backend->writes.size(), 2U);
    EXPECT_TRUE(f.backend->writes.back().frame.withResponse);
    f.transport->sendCommand(robot, freshVelocity(0.1));
    f.transport->sendCommand(robot, stop);
    f.transport->sendCommand(robot, freshVelocity(0.2)); drain();
    EXPECT_EQ(f.backend->writes.size(), 2U); // One pending slot, no native backlog.
    emit f.backend->written(f.backend->links.at(robot), 1); drain();
    ASSERT_EQ(f.backend->writes.size(), 3U);
    EXPECT_EQ(f.backend->writes.back().frame.bytes[1], 1); // Stop retained.
    EXPECT_EQ(f.backend->writes.back().request.sequence, 2);
}
TEST(BleTransportTest, RejectsExpiredPendingIntentAndNativeFreshnessFailureWithoutAllocatingSequence)
{
    Fixture f;
    f.ready();
    f.backend->completeWrites = false;
    f.transport->sendCommand(robot, {StopCommand{}, MonotonicClock::now(), 1s}); drain();
    f.transport->sendCommand(robot, freshVelocity(0.1, 10ms));
    QElapsedTimer elapsed; elapsed.start();
    ASSERT_TRUE(until([&] { return elapsed.elapsed() >= 15; }));
    emit f.backend->written(f.backend->links.at(robot), 0); drain();
    EXPECT_EQ(f.backend->writes.size(), 1U);
    ASSERT_FALSE(f.events->errors.empty());
    EXPECT_EQ(f.events->errors.back().code, TransportErrorCode::InvalidCommand);
    f.backend->dispatchDelay = 1s;
    f.transport->sendCommand(robot, freshVelocity()); drain();
    EXPECT_EQ(f.backend->writes.size(), 1U);
    f.backend->dispatchDelay = {};
    f.transport->sendCommand(robot, freshVelocity()); drain();
    ASSERT_EQ(f.backend->writes.size(), 2U);
    EXPECT_EQ(f.backend->writes.back().request.sequence, 1);
}
TEST(BleTransportTest, PublishesOnlyValidatedTelemetryWithReceiptClockAndSharedUnwrappedSequence)
{
    Fixture f;
    f.ready();
    const auto token = f.backend->links.at(robot);
    const auto receipt = MonotonicClock::now();
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(65534), receipt);
    EXPECT_EQ(f.events->telemetry, 0); drain();
    ASSERT_EQ(f.events->samples.size(), 1U);
    EXPECT_EQ(f.events->samples[0].robotId, robot);
    EXPECT_EQ(f.events->samples[0].receivedAt, receipt);
    EXPECT_EQ(f.events->samples[0].metadata.modelVersion, currentTransportModelVersion);
    EXPECT_EQ(f.events->samples[0].metadata.sequence, 65534U);
    EXPECT_DOUBLE_EQ(*f.events->samples[0].batteryVoltageVolts, 3.912);
    EXPECT_FALSE(f.events->samples[0].angularRadiansPerSecond);
    emit f.backend->notification(token, BleEndpoint::CommandResult, resultBytes(65535), MonotonicClock::now());
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(1), MonotonicClock::now());
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(0), MonotonicClock::now());
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(1), MonotonicClock::now()); drain();
    ASSERT_EQ(f.events->samples.size(), 2U);
    EXPECT_EQ(f.events->samples.back().metadata.sequence, 65537U);
    EXPECT_TRUE(f.logs->contains("gap=1"));
    EXPECT_TRUE(f.logs->contains("robot_uptime_ms=123456"));
    EXPECT_TRUE(f.logs->contains("last_accepted_sequence=258"));
}
TEST(BleTransportTest, InvalidFramesDoNotAdvanceReceiveCounterAndRepeatedFailuresFaultTheLink)
{
    Fixture f;
    f.ready();
    const auto token = f.backend->links.at(robot);
    auto incompatible = telemetryBytes(20); incompatible[0] = 2;
    emit f.backend->notification(token, BleEndpoint::Telemetry, incompatible, MonotonicClock::now()); drain();
    ASSERT_EQ(f.events->errors.size(), 1U);
    EXPECT_EQ(f.events->errors[0].operation, TransportOperation::ReceiveTelemetry);
    EXPECT_EQ(f.events->errors[0].code, TransportErrorCode::UnsupportedVersion);
    f.transport->sendCommand(robot, freshVelocity()); drain();
    EXPECT_TRUE(f.backend->writes.empty()); // Invalid input is conservative for motion.
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(0), MonotonicClock::now()); drain();
    ASSERT_EQ(f.events->telemetry, 1);
    EXPECT_EQ(f.events->samples.back().metadata.sequence, 0U);
    for (int i = 0; i < 3; ++i)
        emit f.backend->notification(token, BleEndpoint::CommandResult, telemetryBytes(1), MonotonicClock::now());
    drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Fault);
    EXPECT_EQ(f.events->telemetry, 1);
    EXPECT_EQ(f.events->errors.back().operation, TransportOperation::ReceiveTelemetry);
}
TEST(BleTransportTest, CorrelatesCommandResultsAndMapsRejectionsWithoutTreatingAttAsAcceptance)
{
    Fixture f;
    f.ready();
    auto command = freshVelocity(); command.metadata.sequence = 123456;
    f.transport->sendCommand(robot, command); drain();
    ASSERT_EQ(f.backend->writes.size(), 1U);
    EXPECT_TRUE(f.events->errors.empty());
    EXPECT_EQ(f.events->telemetry, 0);
    EXPECT_TRUE(f.logs->contains("domain_sequence=123456"));
    emit f.backend->notification(f.backend->links.at(robot), BleEndpoint::CommandResult,
        resultBytes(0, 0, 6), MonotonicClock::now()); drain();
    ASSERT_EQ(f.events->errors.size(), 1U);
    EXPECT_EQ(f.events->errors[0].operation, TransportOperation::SendCommand);
    EXPECT_EQ(f.events->errors[0].code, TransportErrorCode::InvalidCommand);
    EXPECT_NE(f.events->errors[0].message.find("OutOfRange"), std::string::npos);
    EXPECT_TRUE(f.logs->contains("round_trip_us="));
    EXPECT_TRUE(f.logs->contains("steady_us="));
}
TEST(BleTransportTest, DropsPendingWorkAndLateFramesAcrossDisconnectAndResetsBothCounters)
{
    Fixture f;
    f.ready();
    const auto token = f.backend->links.at(robot);
    f.transport->sendCommand(robot, freshVelocity());
    f.transport->disconnect(robot);
    drain(); // The earlier command may hand off, but cannot outlive this generation.
    emit f.backend->closed(token); drain();
    const auto writes = f.backend->writes.size();
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(500), MonotonicClock::now()); drain();
    EXPECT_EQ(f.events->telemetry, 0);
    f.ready();
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(501), MonotonicClock::now());
    emit f.backend->notification(f.backend->links.at(robot), BleEndpoint::Telemetry, telemetryBytes(0), MonotonicClock::now());
    f.transport->sendCommand(robot, freshVelocity()); drain();
    EXPECT_EQ(f.events->telemetry, 1);
    EXPECT_EQ(f.events->samples.back().metadata.sequence, 0U);
    ASSERT_EQ(f.backend->writes.size(), writes + 1);
    EXPECT_EQ(f.backend->writes.back().request.sequence, 0);
}
TEST(BleTransportTest, EmergencyStopBypassesOrdinaryWriteSlotCancelsPendingMotionAndStopsRetriesOnTelemetry)
{
    BleTransportConfig config;
    config.emergencyStopRetry = 10ms;
    Fixture f{config};
    f.ready();
    f.backend->completeWrites = false;
    f.transport->sendCommand(robot, {StopCommand{}, MonotonicClock::now(), 1s}); drain();
    f.transport->sendCommand(robot, freshVelocity());
    f.transport->requestEmergencyStop(robot); drain();
    ASSERT_EQ(f.backend->writes.size(), 2U);
    EXPECT_EQ(f.backend->writes[1].frame.endpoint, BleEndpoint::EmergencyStop);
    EXPECT_TRUE(f.backend->writes[1].frame.withResponse);
    EXPECT_EQ(f.backend->writes[1].frame.bytes[1], 3);
    emit f.backend->written(f.backend->links.at(robot), 1);
    f.backend->completeWrites = true;
    ASSERT_TRUE(until([&] { return f.backend->writes.size() >= 3; }));
    EXPECT_EQ(f.backend->writes.back().request.sequence, 2);
    emit f.backend->notification(f.backend->links.at(robot), BleEndpoint::Telemetry,
        telemetryBytes(0, 2), MonotonicClock::now()); drain();
    const auto count = f.backend->writes.size();
    QElapsedTimer elapsed; elapsed.start();
    ASSERT_TRUE(until([&] { return elapsed.elapsed() >= 30; }));
    EXPECT_EQ(f.backend->writes.size(), count);
    f.transport->sendCommand(robot, freshVelocity()); drain();
    EXPECT_EQ(f.events->errors.back().code, TransportErrorCode::InvalidCommand);
}
TEST(BleTransportTest, ReassertsEmergencyIntentBeforePublishingConnectedAfterReconnect)
{
    Fixture f;
    f.transport->requestEmergencyStop(robot);
    f.connecting();
    const auto token = f.backend->links.at(robot);
    emit f.backend->ready(token); drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Connecting);
    ASSERT_EQ(f.backend->writes.size(), 1U);
    EXPECT_EQ(f.backend->writes[0].frame.endpoint, BleEndpoint::EmergencyStop);
    emit f.backend->notification(token, BleEndpoint::CommandResult, resultBytes(0, 0, 0, 3, 2), MonotonicClock::now()); drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Connected);
    f.transport->disconnect(robot); drain(); emit f.backend->closed(token); drain();
    f.connecting(); emit f.backend->ready(f.backend->links.at(robot)); drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Connecting);
    ASSERT_EQ(f.backend->writes.size(), 2U);
    EXPECT_EQ(f.backend->writes.back().request.sequence, 0);
}
TEST(BleTransportTest, WriteErrorsAndMissingAttConfirmationFaultTheSession)
{
    Fixture f;
    f.ready();
    emit f.backend->writeFailed(f.backend->links.at(robot), "Injected GATT write error"); drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Fault);
    EXPECT_EQ(f.events->errors.back().operation, TransportOperation::SendCommand);
    BleTransportConfig config; config.phaseTimeout = 15ms;
    Fixture silent{config};
    silent.ready(); silent.backend->completeWrites = false;
    silent.transport->sendCommand(robot, {StopCommand{}, MonotonicClock::now(), 1s}); drain();
    ASSERT_TRUE(until([&] { return silent.transport->connectionState(robot) == ConnectionState::Fault; }));
    EXPECT_EQ(silent.events->errors.back().operation, TransportOperation::SendCommand);
}
TEST(BleTransportTest, RobotFaultAndEmergencyStatusBlockVelocityUntilValidReadyStatusReturns)
{
    Fixture f;
    f.ready();
    const auto token = f.backend->links.at(robot);
    for (const auto state : {2U, 3U}) {
        emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(static_cast<std::uint16_t>(state), state), MonotonicClock::now()); drain();
        f.transport->sendCommand(robot, freshVelocity()); drain();
        EXPECT_TRUE(std::none_of(f.backend->writes.begin(), f.backend->writes.end(),
            [](const auto& w) { return w.frame.bytes[1] == 2; }));
    }
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(4, 0), MonotonicClock::now()); drain();
    f.transport->sendCommand(robot, freshVelocity()); drain();
    EXPECT_TRUE(std::none_of(f.backend->writes.begin(), f.backend->writes.end(),
        [](const auto& w) { return w.frame.bytes[1] == 2; })); // E-stop needs explicit clear.
}
TEST(BleTransportTest, BoundsCorrelationHistoryAndRateLimitsToNewestPendingVelocity)
{
    BleTransportConfig config;
    config.maximumTrackedCommands = 1;
    config.minimumVelocityInterval = 30ms;
    Fixture f{config};
    f.ready();
    f.transport->sendCommand(robot, freshVelocity(0.1)); drain();
    f.transport->sendCommand(robot, freshVelocity(0.2)); drain();
    EXPECT_EQ(f.backend->writes.size(), 1U);
    f.transport->sendCommand(robot, freshVelocity(0.25)); drain();
    ASSERT_TRUE(until([&] { return f.backend->writes.size() == 2; }));
    EXPECT_EQ(f.backend->writes.back().frame.bytes[4], 250);
    emit f.backend->notification(f.backend->links.at(robot), BleEndpoint::CommandResult,
        resultBytes(0, 0), MonotonicClock::now()); drain();
    EXPECT_TRUE(f.logs->contains("round_trip_us=unknown")); // Evicted entry is not an invented RTT.
}
TEST(BleTransportTest, PhaseObserversCannotSubmitCommandsAfterIoHasBeenInvalidated)
{
    Fixture f;
    f.ready();
    QObject::connect(f.transport.get(), &BleTransport::phaseChanged, f.transport.get(),
        [&](RobotId id, BlePhase phase) {
            if (phase == BlePhase::Disconnecting || phase == BlePhase::Fault)
                f.transport->sendCommand(id, freshVelocity());
        });
    f.transport->disconnect(robot); drain();
    EXPECT_TRUE(f.backend->writes.empty());
    ASSERT_FALSE(f.events->errors.empty());
    EXPECT_EQ(f.events->errors.back().code, TransportErrorCode::NotConnected);
    emit f.backend->closed(f.backend->links.at(robot)); drain();
    f.ready();
    emit f.backend->writeFailed(f.backend->links.at(robot), "Injected write failure"); drain();
    EXPECT_TRUE(f.backend->writes.empty());
    EXPECT_EQ(f.events->errors.back().code, TransportErrorCode::NotConnected);
}
TEST(BleTransportTest, RobotManagerRoutesTwoValidatedEndpointsAndDrainsRemoval)
{
    Fixture f;
    WorldModel world;
    RobotManager robots{*f.transport, world};
    const RobotId second{8};
    ASSERT_TRUE(robots.addRobot(robot, MonotonicClock::now()));
    ASSERT_TRUE(robots.addRobot(second, MonotonicClock::now()));
    ASSERT_TRUE(robots.connect(robot));
    ASSERT_TRUE(robots.connect(second)); drain();
    f.backend->found("opaque-a", "MR-7");
    f.backend->found("opaque-b", "MR-8"); f.backend->finish(); drain();
    const auto firstToken = f.backend->links.at(robot);
    const auto secondToken = f.backend->links.at(second);
    emit f.backend->ready(firstToken); emit f.backend->ready(secondToken); drain();
    ASSERT_EQ(robots.connectionState(robot), ConnectionState::Connected);
    ASSERT_EQ(robots.connectionState(second), ConnectionState::Connected);
    EXPECT_EQ(robots.sendCommand(second, freshVelocity()), CommandSubmission::Submitted);
    EXPECT_EQ(robots.stop(robot, MonotonicClock::now(), 1s), CommandSubmission::Submitted); drain();
    ASSERT_EQ(f.backend->writes.size(), 2U);
    EXPECT_TRUE(std::any_of(f.backend->writes.begin(), f.backend->writes.end(), [&](const auto& write) {
        return write.token == secondToken && std::holds_alternative<VelocityCommand>(write.request.command.payload);
    }));
    EXPECT_TRUE(std::any_of(f.backend->writes.begin(), f.backend->writes.end(), [&](const auto& write) {
        return write.token == firstToken && std::holds_alternative<StopCommand>(write.request.command.payload);
    }));
    emit f.backend->notification(secondToken, BleEndpoint::Telemetry, telemetryBytes(0), MonotonicClock::now()); drain();
    ASSERT_TRUE(robots.session(second)->telemetry);
    EXPECT_EQ(robots.session(second)->telemetry->robotId, second);
    EXPECT_FALSE(robots.session(robot)->telemetry);
    EXPECT_FALSE(world.robot(second)->pose);
    ASSERT_TRUE(robots.removeRobot(robot)); drain();
    ASSERT_TRUE(robots.session(robot));
    emit f.backend->closed(firstToken); drain();
    EXPECT_FALSE(robots.session(robot));
    EXPECT_TRUE(robots.session(second)->telemetry);
    robots.shutdown(); drain(); emit f.backend->closed(secondToken); drain();
    EXPECT_TRUE(robots.isStopped());
}
#if defined(MICRO_ROBOT_BLE_WITH_DESKTOP)
TEST(BleTransportTest, ValidatedWireTelemetryAndErrorsReachDesktopServicesWithoutWidgets)
{
    Fixture f;
    WorldModel world;
    RobotManager robots{*f.transport, world};
    DesktopController desktop{robots, world, robot, f.logger.channel("desktop")};
    QString telemetry, error;
    QObject::connect(&desktop, &DesktopController::telemetryDescriptionChanged, &desktop,
        [&](const QString& text) { telemetry = text; });
    QObject::connect(&desktop, &DesktopController::errorOccurred, &desktop,
        [&](const QString& text) { error = text; });
    desktop.initialize(MonotonicClock::now());
    desktop.connectRobot(); drain();
    f.backend->found(); f.backend->finish(); drain();
    const auto token = f.backend->links.at(robot);
    emit f.backend->ready(token); drain();
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(0), MonotonicClock::now()); drain();
    EXPECT_TRUE(telemetry.contains(QStringLiteral("3.91 V")));
    ASSERT_TRUE(world.robot(robot));
    EXPECT_FALSE(world.robot(robot)->pose); // Telemetry cannot invent an authoritative camera pose.
    auto malformed = telemetryBytes(1); malformed[0] = 2;
    emit f.backend->notification(token, BleEndpoint::Telemetry, malformed, MonotonicClock::now()); drain();
    EXPECT_TRUE(error.contains(QStringLiteral("Unsupported BLE wire version")));
    desktop.shutdown(); drain(); emit f.backend->closed(token); drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Disconnected);
}
#endif
#if defined(MICRO_ROBOT_BLE_WITH_DESKTOP)
TEST(BleTransportTest, ManualServiceBoundsMotionStopsAndUsesDedicatedEmergencyEndpoint)
{
    Fixture f;
    WorldModel world;
    RobotManager robots{*f.transport, world};
    DesktopController controller{robots, world, robot, f.logger.channel("manual")};
    controller.initialize(MonotonicClock::now());
    controller.connectRobot(); drain();
    f.backend->found(); f.backend->finish(); drain();
    f.backend->ready(f.backend->links.at(robot)); drain();
    ASSERT_EQ(robots.connectionState(robot), ConnectionState::Connected);
    controller.beginManualDrive(99, -99); drain();
    ASSERT_FALSE(f.backend->writes.empty());
    const auto& sent = f.backend->writes.back().request;
    ASSERT_FALSE(sent.emergencyStop);
    // Unset manual limits follow the fake robot's Robot Info (300 mm/s, 6000 mrad/s; #336).
    EXPECT_DOUBLE_EQ(std::get<VelocityCommand>(sent.command.payload).linearMetersPerSecond, 0.3);
    EXPECT_DOUBLE_EQ(std::get<VelocityCommand>(sent.command.payload).angularRadiansPerSecond, -6);
    EXPECT_EQ(f.backend->writes.back().frame.bytes.size(), 10U) << "the encoder accepted the clamped velocity";
    controller.stopManualDrive(); drain();
    EXPECT_TRUE(std::holds_alternative<StopCommand>(f.backend->writes.back().request.command.payload));
    controller.emergencyStop(); drain();
    EXPECT_TRUE(f.backend->writes.back().request.emergencyStop);
    EXPECT_EQ(f.backend->writes.back().frame.endpoint, BleEndpoint::EmergencyStop);
    const auto count = f.backend->writes.size();
    controller.beginManualDrive(0.1, 0); drain();
    for (std::size_t i = count; i < f.backend->writes.size(); ++i)
        EXPECT_TRUE(f.backend->writes[i].request.emergencyStop
            || std::holds_alternative<StopCommand>(f.backend->writes[i].request.command.payload));
    controller.shutdown(); drain();
    emit f.backend->closed(f.backend->links.at(robot)); drain();
    EXPECT_TRUE(robots.isStopped());
}
#endif
} // namespace

TEST(BleTransportSafetyTest, CancelsQueuedVelocityButPreservesQueuedStop)
{
    Fixture f;
    f.ready();
    f.backend->completeWrites = false;
    const RobotCommand stop{StopCommand{}, MonotonicClock::now(), 1s};
    f.transport->sendCommand(robot, stop); drain();
    ASSERT_EQ(f.backend->writes.size(), 1U);
    f.transport->sendCommand(robot, freshVelocity());
    f.transport->cancelPendingMotion(robot);
    emit f.backend->written(f.backend->links.at(robot), 0); drain();
    EXPECT_EQ(f.backend->writes.size(), 1U);
    f.transport->sendCommand(robot, stop); drain();
    ASSERT_EQ(f.backend->writes.size(), 2U);
    f.transport->sendCommand(robot, stop);
    f.transport->cancelPendingMotion(robot);
    emit f.backend->written(f.backend->links.at(robot), 1); drain();
    ASSERT_EQ(f.backend->writes.size(), 3U);
    EXPECT_EQ(f.backend->writes.back().frame.bytes[1], 1);
}

TEST(BleTransportSafetyTest, ClearRequiresMatchingApplicationResultAndLateClearReassertsEstop)
{
    Fixture f; f.ready();
    const auto token = f.backend->links.at(robot);
    f.transport->requestEmergencyStop(robot); drain();
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(0, 2), MonotonicClock::now()); drain();
    ASSERT_TRUE(f.transport->requestEmergencyClear(robot, 123)); drain();
    ASSERT_GE(f.backend->writes.size(), 2U);
    const auto clear = f.backend->writes.back().request.sequence;
    EXPECT_EQ(f.backend->writes.back().frame.bytes[1], 4);
    EXPECT_TRUE(f.events->clears.empty()); // ATT acknowledgement is not robot acceptance.
    emit f.backend->notification(token, BleEndpoint::CommandResult, resultBytes(1, clear + 1, 0, 4, 0), MonotonicClock::now()); drain();
    EXPECT_TRUE(f.events->clears.empty());
    emit f.backend->notification(token, BleEndpoint::CommandResult, resultBytes(2, clear, 0, 4, 0), MonotonicClock::now()); drain();
    ASSERT_EQ(f.events->clears.size(), 1U);
    EXPECT_EQ(f.events->clears.back(), (std::pair<std::uint64_t, bool>{123, true}));
    f.transport->requestEmergencyStop(robot); drain();
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(3, 2), MonotonicClock::now()); drain();
    ASSERT_TRUE(f.transport->requestEmergencyClear(robot, 124)); drain();
    const auto oldClear = f.backend->writes.back().request.sequence;
    f.transport->requestEmergencyStop(robot); drain();
    const auto before = f.backend->writes.size();
    emit f.backend->notification(token, BleEndpoint::CommandResult, resultBytes(4, oldClear, 0, 4, 0), MonotonicClock::now()); drain();
    ASSERT_GT(f.backend->writes.size(), before);
    EXPECT_TRUE(f.backend->writes.back().request.emergencyStop);
    EXPECT_EQ(f.events->clears.size(), 1U);
}

TEST(BleTransportSafetyTest, RejectedOrTimedOutClearStaysLatched)
{
    BleTransportConfig config; config.phaseTimeout = 40ms;
    Fixture f{config}; f.ready();
    const auto token = f.backend->links.at(robot);
    f.transport->requestEmergencyStop(robot); drain();
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(0, 2), MonotonicClock::now()); drain();
    ASSERT_TRUE(f.transport->requestEmergencyClear(robot, 1)); drain();
    const auto seq = f.backend->writes.back().request.sequence;
    emit f.backend->notification(token, BleEndpoint::CommandResult, resultBytes(1, seq, 8, 4, 3), MonotonicClock::now()); drain();
    ASSERT_EQ(f.events->clears.size(), 1U);
    EXPECT_FALSE(f.events->clears.back().second);
    f.transport->sendCommand(robot, freshVelocity()); drain();
    ASSERT_FALSE(f.events->errors.empty());
    EXPECT_EQ(f.events->errors.back().code, TransportErrorCode::InvalidCommand);

    Fixture timeout{config}; timeout.ready();
    const auto token2 = timeout.backend->links.at(robot);
    timeout.transport->requestEmergencyStop(robot); drain();
    emit timeout.backend->notification(token2, BleEndpoint::Telemetry, telemetryBytes(0, 2), MonotonicClock::now()); drain();
    ASSERT_TRUE(timeout.transport->requestEmergencyClear(robot, 2)); drain();
    ASSERT_TRUE(until([&] { return !timeout.events->clears.empty(); }));
    EXPECT_EQ(timeout.events->clears.back(), (std::pair<std::uint64_t, bool>{2, false}));
    timeout.transport->sendCommand(robot, freshVelocity()); drain();
    ASSERT_FALSE(timeout.events->errors.empty());
    EXPECT_EQ(timeout.events->errors.back().code, TransportErrorCode::InvalidCommand);
}

TEST(ReviewRegression, ResultOnlyEmergencyStopMustRemainLatched) {
 Fixture f; f.ready();
 const auto token=f.backend->links.at(robot);
 f.transport->sendCommand(robot, freshVelocity()); drain();
 ASSERT_EQ(f.backend->writes.size(), 1U);
 emit f.backend->notification(token, BleEndpoint::CommandResult, resultBytes(0, 0, 7, 2, 2), MonotonicClock::now()); drain();
 emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(1, 0), MonotonicClock::now()); drain();
 const auto before=f.backend->writes.size();
 f.transport->sendCommand(robot, freshVelocity()); drain();
 EXPECT_TRUE(std::none_of(f.backend->writes.begin() + before, f.backend->writes.end(),
     [](const auto& write) { return !write.request.emergencyStop
         && std::holds_alternative<VelocityCommand>(write.request.command.payload); }));
}
TEST(ReviewRegression, CommandResultFaultDuringClearMustPreventRecovery) {
 Fixture f; f.ready(); const auto token=f.backend->links.at(robot);
 f.transport->sendCommand(robot, {StopCommand{}, MonotonicClock::now(), 1s}); drain();
 const auto stop=f.backend->writes.back().request.sequence;
 f.transport->requestEmergencyStop(robot); drain();
 emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(0, 2), MonotonicClock::now()); drain();
 ASSERT_TRUE(f.transport->requestEmergencyClear(robot, 1)); drain();
 const auto clear=f.backend->writes.back().request.sequence;
 emit f.backend->notification(token, BleEndpoint::CommandResult, resultBytes(1, stop, 0, 1, 3), MonotonicClock::now()); drain();
 emit f.backend->notification(token, BleEndpoint::CommandResult, resultBytes(2, clear, 0, 4, 0), MonotonicClock::now()); drain();
 ASSERT_FALSE(f.events->clears.empty());
 EXPECT_FALSE(f.events->clears.back().second);
}

TEST(BleTransportSafetyTest, ManagerFaultResultCancelsClearAndRejectsLateSuccess)
{
    Fixture f;
    WorldModel world;
    RobotManager robots{*f.transport, world};
    ASSERT_TRUE(robots.addRobot(robot, MonotonicClock::now()));
    ASSERT_TRUE(robots.connect(robot)); drain();
    f.backend->found(); f.backend->finish(); drain();
    const auto token = f.backend->links.at(robot);
    f.backend->ready(token); drain();
    ASSERT_EQ(robots.sendCommand(robot, {StopCommand{}, MonotonicClock::now(), 1s}), CommandSubmission::Submitted);
    drain();
    const auto stop = f.backend->writes.back().request.sequence;
    ASSERT_TRUE(robots.requestEmergencyStop(robot)); drain();
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(0, 2), MonotonicClock::now()); drain();
    ASSERT_TRUE(robots.requestEmergencyClear(robot)); drain();
    const auto clear = f.backend->writes.back().request.sequence;
    emit f.backend->notification(token, BleEndpoint::CommandResult, resultBytes(1, stop, 0, 1, 3), MonotonicClock::now()); drain();
    EXPECT_TRUE(robots.session(robot)->safetyFault);
    EXPECT_FALSE(robots.session(robot)->clearRequest);
    emit f.backend->notification(token, BleEndpoint::CommandResult, resultBytes(2, clear, 0, 4, 0), MonotonicClock::now()); drain();
    EXPECT_TRUE(robots.session(robot)->safetyFault);
    EXPECT_TRUE(robots.session(robot)->emergencyStopRequested);
    EXPECT_NE(robots.sendCommand(robot, freshVelocity()), CommandSubmission::Submitted);
}

#if defined(MICRO_ROBOT_BLE_WITH_DESKTOP)
TEST(BleTransportSafetyTest, ClearThenRepeatedEmergencyRefreshesControlsWithoutIdleTelemetry)
{
    Fixture f;
    WorldModel world;
    RobotManager robots{*f.transport, world};
    DesktopController controller{robots, world, robot, f.logger.channel("manual")};
    bool drive = false, clearAvailable = false;
    QObject::connect(&controller, &DesktopController::robotActionsChanged, [&](bool, bool, bool value, bool, bool) { drive = value; });
    QObject::connect(&controller, &DesktopController::emergencyClearAvailable, [&](bool value) { clearAvailable = value; });
    controller.initialize(MonotonicClock::now());
    controller.connectRobot(); drain();
    f.backend->found(); f.backend->finish(); drain();
    const auto token = f.backend->links.at(robot);
    f.backend->ready(token); drain();
    controller.emergencyStop(); drain();
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(0, 2), MonotonicClock::now()); drain();
    ASSERT_TRUE(clearAvailable);
    controller.clearEmergencyStop(); drain();
    const auto clear = f.backend->writes.back().request.sequence;
    emit f.backend->notification(token, BleEndpoint::CommandResult, resultBytes(1, clear, 0, 4, 0), MonotonicClock::now()); drain();
    EXPECT_TRUE(drive);
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(2, 2), MonotonicClock::now()); drain();
    EXPECT_FALSE(drive);
    EXPECT_TRUE(clearAvailable);
    controller.shutdown(); drain();
}
#endif

// --- Session-security extension points (#157 review of PR #274) ---------------------------
// These prove the hooks are wired into the real adapter paths. They are NOT cryptographic
// security validation: the pass-through provides no authentication or encryption.
namespace {
class SpySecurity final : public IBleSessionSecurity {
public:
    bool refuseSession{}, refuseVelocity{}, refuseClear{}, refuseOutgoing{}, refuseIncoming{};
    int sessions{}, ended{}, velocityChecks{}, clearChecks{}, incoming{};
    std::vector<BleEndpoint> outgoing;
    const char* profile() const noexcept override { return "spy"; }
    bool isPassThrough() const noexcept override { return false; }
    BleSecuritySession beginSession(RobotId, const BleRobotInfo&) override
    {
        ++sessions;
        if (refuseSession) return {false, {}, "spy refused the session"};
        return {true, {"spy", true, true, false}, {}};
    }
    BleSecurityDecision authorize(RobotId, BleSecuredOperation operation) override
    {
        const bool refused = operation == BleSecuredOperation::Velocity ? (++velocityChecks, refuseVelocity)
                                                                         : (++clearChecks, refuseClear);
        return {!refused, false, refused ? "spy refused" : ""};
    }
    BleProtectedPayload protectOutgoing(RobotId, BleEndpoint endpoint, std::span<const std::uint8_t> bytes) override
    {
        outgoing.push_back(endpoint);
        if (refuseOutgoing) return {std::nullopt, false, "spy refused the frame"};
        std::vector<std::uint8_t> marked(bytes.begin(), bytes.end());
        marked.push_back(0xA5);  // Visible at the native write: protection ran there.
        return {std::move(marked), false, {}};
    }
    BleProtectedPayload verifyIncoming(RobotId, BleEndpoint, std::span<const std::uint8_t> bytes) override
    {
        ++incoming;
        if (refuseIncoming) return {std::nullopt, false, "spy refused the notification"};
        return {std::vector<std::uint8_t>(bytes.begin(), bytes.end()), false, {}};
    }
    void endSession(RobotId) override { ++ended; }
};
struct SpyFixture {
    std::shared_ptr<SpySecurity> spy = std::make_shared<SpySecurity>();
    Fixture f;
    // The spy is not the pass-through, so it may run where security is required.
    SpyFixture() : f(BleTransportConfig{}, spy) {}
};
} // namespace

TEST(BleSessionSecurityTest, PassThroughLeavesBytesUnchangedAndReportsInsecurity)
{
    RestrictedLabPassThroughSecurity security;
    const std::vector<std::uint8_t> frame{0x01, 0x02, 0x03};
    const auto session = security.beginSession(robot, {});
    EXPECT_TRUE(session.established);
    EXPECT_FALSE(session.status.authenticated);
    EXPECT_FALSE(session.status.encrypted);
    EXPECT_TRUE(session.status.bypassed);
    EXPECT_EQ(session.status.profile, kRestrictedLabSecurityProfile);
    for (const auto operation : {BleSecuredOperation::Velocity, BleSecuredOperation::EmergencyClear}) {
        const auto decision = security.authorize(robot, operation);
        EXPECT_TRUE(decision.permitted);
        EXPECT_TRUE(decision.bypassed);
    }
    const auto out = security.protectOutgoing(robot, BleEndpoint::Command, frame);
    ASSERT_TRUE(out.bytes);
    EXPECT_EQ(*out.bytes, frame);
    EXPECT_TRUE(out.bypassed);
    const auto in = security.verifyIncoming(robot, BleEndpoint::Telemetry, frame);
    ASSERT_TRUE(in.bytes);
    EXPECT_EQ(*in.bytes, frame);
    EXPECT_TRUE(in.bypassed);
}

TEST(BleSessionSecurityTest, SecureRequiredRefusesThePassThroughAndFailsClosed)
{
    const RestrictedLabPassThroughSecurity passThrough;
    const SpySecurity secureStandIn;
    EXPECT_TRUE(bleSecuritySelectionError(BleSecurityMode::SecureRequired, &passThrough));
    EXPECT_TRUE(bleSecuritySelectionError(BleSecurityMode::SecureRequired, nullptr));
    EXPECT_TRUE(bleSecuritySelectionError(BleSecurityMode::RestrictedLabPassThrough, nullptr));
    EXPECT_TRUE(bleSecuritySelectionError(BleSecurityMode::RestrictedLabPassThrough, &secureStandIn));
    EXPECT_FALSE(bleSecuritySelectionError(BleSecurityMode::RestrictedLabPassThrough, &passThrough));
    EXPECT_FALSE(bleSecuritySelectionError(BleSecurityMode::SecureRequired, &secureStandIn));
    // The default configuration requires security: the pass-through is never chosen silently.
    EXPECT_THROW((BleTransport{std::make_unique<FakeBleBackend>(), makeRestrictedLabPassThroughSecurity()}),
                 std::invalid_argument);
    EXPECT_THROW((BleTransport{std::make_unique<FakeBleBackend>(), nullptr, restrictedLab()}), std::invalid_argument);
}

TEST(BleSessionSecurityTest, RestrictedLabSessionWarnsAndReportsInsecureStatus)
{
    Fixture f;
    EXPECT_TRUE(f.logs->contains(kRestrictedLabSecurityWarning)) << "startup warning";
    EXPECT_FALSE(f.transport->securityStatus(robot));
    f.ready();
    const auto status = f.transport->securityStatus(robot);
    ASSERT_TRUE(status);
    EXPECT_TRUE(status->bypassed);
    EXPECT_FALSE(status->authenticated);
    EXPECT_FALSE(status->encrypted);
    EXPECT_TRUE(f.logs->contains("authenticated=no encrypted=no"));
    f.transport->sendCommand(robot, freshVelocity()); drain();
    ASSERT_EQ(f.backend->writes.size(), 1U);
    const auto plain = encodeBleCommand(f.backend->writes[0].request.command, BleRobotInfo{robot, 300, 6000, 500, 100},
                                        0, MonotonicClock::now());
    ASSERT_TRUE(plain.frame);
    const auto& sent = f.backend->writes[0].frame.bytes;
    ASSERT_EQ(sent.size(), plain.frame->bytes.size()) << "the pass-through adds nothing to the v1 frame";
    EXPECT_TRUE(std::equal(sent.begin(), sent.begin() + 4, plain.frame->bytes.begin())) << "same v1 header";
}

TEST(BleSessionSecurityTest, HooksRunOnTheRealSessionCommandAndNotificationPaths)
{
    SpyFixture s;
    auto& f = s.f;
    f.ready();
    EXPECT_EQ(s.spy->sessions, 1);
    ASSERT_TRUE(f.transport->securityStatus(robot));
    EXPECT_EQ(f.transport->securityStatus(robot)->profile, "spy");

    f.transport->sendCommand(robot, freshVelocity()); drain();
    EXPECT_EQ(s.spy->velocityChecks, 1);
    ASSERT_EQ(f.backend->writes.size(), 1U);
    EXPECT_EQ(f.backend->writes[0].frame.bytes.back(), 0xA5) << "protection applied at the native write";

    f.transport->sendCommand(robot, {StopCommand{}, MonotonicClock::now(), 250ms}); drain();
    ASSERT_EQ(f.backend->writes.size(), 2U);
    EXPECT_EQ(s.spy->velocityChecks, 1) << "Stop is not subject to authorization";
    EXPECT_EQ(f.backend->writes[1].frame.bytes.back(), 0xA5) << "Stop is still protected";

    const auto token = f.backend->links.at(robot);
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(0), MonotonicClock::now()); drain();
    EXPECT_EQ(s.spy->incoming, 1);
    EXPECT_EQ(f.events->telemetry, 1);

    f.transport->disconnect(robot); drain();
    emit f.backend->closed(token); drain();
    EXPECT_EQ(s.spy->ended, 1);
    EXPECT_FALSE(f.transport->securityStatus(robot)) << "teardown invalidates the security session";
}

TEST(BleSessionSecurityTest, RefusalsPreventMotionClearAndDeliveryButNeverTheEmergencyStop)
{
    SpyFixture s;
    auto& f = s.f;
    f.ready();
    const auto token = f.backend->links.at(robot);
    s.spy->refuseVelocity = true;
    f.transport->sendCommand(robot, freshVelocity()); drain();
    EXPECT_TRUE(f.backend->writes.empty()) << "a refused Velocity is never written";
    ASSERT_FALSE(f.events->errors.empty());
    EXPECT_NE(f.events->errors.back().message.find("session security"), std::string::npos);

    // E-stop: no authorization and no protection, even with every check refusing.
    s.spy->refuseOutgoing = s.spy->refuseIncoming = s.spy->refuseClear = true;
    const auto outgoingBefore = s.spy->outgoing.size();
    f.transport->requestEmergencyStop(robot); drain();
    ASSERT_EQ(f.backend->writes.size(), 1U);
    EXPECT_TRUE(f.backend->writes[0].request.emergencyStop);
    EXPECT_FALSE(f.backend->writes[0].request.protect);
    EXPECT_EQ(f.backend->writes[0].frame.bytes, encodeBleEmergencyStop(f.backend->writes[0].request.sequence).bytes);
    EXPECT_EQ(s.spy->outgoing.size(), outgoingBefore);

    // A refused notification is not delivered (here the E-stop telemetry the clear needs).
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(0, 2), MonotonicClock::now()); drain();
    EXPECT_EQ(f.events->telemetry, 0);
    s.spy->refuseIncoming = false;
    emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(1, 2), MonotonicClock::now()); drain();
    EXPECT_EQ(f.events->telemetry, 1);

    const auto writes = f.backend->writes.size();
    EXPECT_FALSE(f.transport->requestEmergencyClear(robot, 1)) << "a refused Clear is not sent";
    EXPECT_EQ(f.backend->writes.size(), writes);
    EXPECT_EQ(s.spy->clearChecks, 1);

    s.spy->refuseClear = false;  // Authorized, but its frame protection refuses: still not sent.
    EXPECT_FALSE(f.transport->requestEmergencyClear(robot, 2));
    EXPECT_EQ(f.backend->writes.size(), writes);
}

TEST(BleSessionSecurityTest, RefusedSessionNeverConnectsButStillReassertsALatchedEmergencyStop)
{
    SpyFixture s;
    auto& f = s.f;
    s.spy->refuseSession = true;
    f.transport->requestEmergencyStop(robot); drain();
    f.connecting();
    emit f.backend->ready(f.backend->links.at(robot)); drain();
    EXPECT_EQ(f.transport->connectionState(robot), ConnectionState::Fault);
    EXPECT_EQ(std::count(f.events->states.begin(), f.events->states.end(), ConnectionState::Connected), 0);
    ASSERT_FALSE(f.backend->writes.empty());
    EXPECT_TRUE(f.backend->writes.front().request.emergencyStop);
    EXPECT_FALSE(f.transport->securityStatus(robot));
}

TEST(BleAuditRegression, QueuedStopSurvivesExpiredValidityAtNativeHandoff)
{
    Fixture f;
    f.ready();
    f.backend->completeWrites = false;
    f.transport->sendCommand(robot, freshVelocity()); drain();
    ASSERT_EQ(f.backend->writes.size(), 1U);
    f.transport->sendCommand(robot, {StopCommand{}, MonotonicClock::now(), 1ms}); drain();
    f.backend->dispatchDelay = 1s;
    emit f.backend->written(f.backend->links.at(robot), f.backend->writes.front().request.sequence);
    drain();
    ASSERT_EQ(f.backend->writes.size(), 2U);
    EXPECT_TRUE(std::holds_alternative<StopCommand>(f.backend->writes.back().request.command.payload));
}
TEST(BleAuditRegression, FaultFramesConfirmInhibitionAndReportOncePerSession)
{
    Fixture f;
    f.ready();
    const auto token = f.backend->links.at(robot);
    for (std::uint16_t sequence = 0; sequence < 10; ++sequence) {
        emit f.backend->notification(token, BleEndpoint::Telemetry, telemetryBytes(sequence, 3), MonotonicClock::now());
        drain();
    }
    EXPECT_TRUE(f.backend->writes.empty());
    EXPECT_EQ(std::count_if(f.events->errors.begin(), f.events->errors.end(), [](const auto& error) {
        return error.code == TransportErrorCode::RobotFault;
    }), 1);
    f.transport->sendCommand(robot, freshVelocity()); drain();
    EXPECT_TRUE(f.backend->writes.empty());
}

#if defined(MICRO_ROBOT_BLE_WITH_DESKTOP)
namespace {
void checkBleVisualMotion(std::optional<RobotId> benchRobot, bool expectMotion)
{
    Fixture f;
    WorldModel world;
    RobotManager robots{*f.transport, world};
    DesktopController desktop{robots, world, robot, f.logger.channel("desktop")};
    desktop.initialize(MonotonicClock::now());
    ApplicationConfig config;
    config.manual.maximumLinearMetersPerSecond = 0.02;
    auto settings = LiveVisualSettings::fromApplication(config);
    settings.benchRobot = benchRobot;
    LiveVisualController visual{desktop, world, robots, settings};
    ASSERT_TRUE(robots.connect(robot)); drain();
    f.backend->found(); f.backend->finish(); drain();
    ASSERT_TRUE(f.backend->links.contains(robot));
    emit f.backend->ready(f.backend->links.at(robot)); drain();
    ASSERT_EQ(robots.connectionState(robot), ConnectionState::Connected);
    world.setWorkspaceFrame(WorkspaceBounds{Meters{2}, Meters{2}}, "metric-frame");
    visual.setInput("fake-camera", true);
    RobotTracker tracker{world, {250ms, 1s}};
    const auto now = MonotonicClock::now();
    auto batch = std::make_shared<MetricObservationBatch>();
    batch->status = MetricObservationStatus::Valid;
    batch->measurements.push_back({robot, {}, now, 42, 20, {}});
    ingestMetricBatch(tracker, batch, now);
    visual.receiveMeasurements(batch);
    ASSERT_TRUE(visual.setTarget(1, 0, 0));
    const auto sentMotion = [&] {
        return std::any_of(f.backend->writes.begin(), f.backend->writes.end(), [](const auto& write) {
            const auto* velocity = std::get_if<VelocityCommand>(&write.request.command.payload);
            return velocity && velocity->linearMetersPerSecond > 0;
        });
    };
    EXPECT_FALSE(sentMotion());
    EXPECT_EQ(visual.start(), expectMotion);
    EXPECT_EQ(visual.running(), expectMotion);
    drain();
    EXPECT_EQ(sentMotion(), expectMotion);
    for (const auto& write : f.backend->writes)
        if (const auto* velocity = std::get_if<VelocityCommand>(&write.request.command.payload))
            EXPECT_LE(velocity->linearMetersPerSecond, 0.02);
    if (expectMotion) {
        desktop.emergencyStop();
        EXPECT_FALSE(visual.running());
        EXPECT_FALSE(visual.start());
    }
    desktop.shutdown();
}

TEST(BleTransportTest, VisualMetricFeedbackCannotArmBleBeforePhysicalAcceptance)
{
    checkBleVisualMotion(std::nullopt, false);
}

TEST(BleTransportTest, VisualControlBenchOptInOnlyAllowsTheSpecifiedRobot)
{
    checkBleVisualMotion(RobotId{8}, false);
    checkBleVisualMotion(robot, true);
}
} // namespace
#endif
