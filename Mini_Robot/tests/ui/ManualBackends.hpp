#pragma once

#include "camera/ICameraDeviceDiscovery.hpp"
#include "camera/ICameraSource.hpp"
#include "transport/IRobotTransport.hpp"

#include <map>
#include <memory>
#include <utility>
#include <vector>

namespace micro_robot::test {

// Test-only alternative backends. Requests are recorded; tests publish events
// explicitly to exercise asynchronous states omitted by the immediate fakes.
class ManualCamera final : public ICameraSource {
public:
    explicit ManualCamera(CameraInfo info = {"manual-camera", "Manual test camera"})
        : info_(std::move(info)) {}
    ~ManualCamera() override { *alive = false; }
    ManualCamera(const ManualCamera&) = delete;
    ManualCamera& operator=(const ManualCamera&) = delete;

    void setEventSink(std::weak_ptr<ICameraEvents> sink) override { sink_ = std::move(sink); }
    CameraInfo info() const override { return info_; }
    CameraState state() const override { return state_; }
    void start() override { ++startRequests; }
    void stop() override { ++stopRequests; }
    CameraExposureState exposureState() const override { return exposure_; }
    void setManualExposure(bool enabled) override { exposureRequests.push_back(enabled); }

    void publishExposure(CameraExposureState state)
    {
        exposure_ = state;
        if (auto sink = sink_.lock()) sink->onCameraExposureChanged();
    }

    void publishState(CameraState state, Timestamp at)
    {
        state_ = state;
        if (auto sink = sink_.lock()) sink->onCameraStateChanged(state, at);
    }
    void publishFrame(FramePtr frame)
    {
        if (auto sink = sink_.lock()) sink->onFrame(std::move(frame));
    }
    void publishError(const CameraError& error)
    {
        if (auto sink = sink_.lock()) sink->onCameraError(error);
    }

    [[nodiscard]] bool hasSink() const { return !sink_.expired(); }

    int startRequests{};
    int stopRequests{};
    std::vector<bool> exposureRequests;
    // Copy before handing ownership away to observe destruction afterwards.
    std::shared_ptr<bool> alive{std::make_shared<bool>(true)};

private:
    CameraInfo info_;
    CameraState state_{CameraState::Stopped};
    CameraExposureState exposure_{CameraExposureState::Unsupported};
    std::weak_ptr<ICameraEvents> sink_;
};

// Tests publish complete inventories explicitly after refresh requests. No Qt
// Multimedia object, physical device query, or actual hotplug is involved.
class ManualDiscovery final : public ICameraDeviceDiscovery {
public:
    void setEventSink(std::weak_ptr<ICameraDeviceEvents> sink) override { sink_ = std::move(sink); }
    std::vector<CameraDevice> devices() const override { return devices_; }
    void refresh() override { ++refreshRequests; }
    void publish(std::vector<CameraDevice> devices)
    {
        devices_ = std::move(devices);
        if (auto sink = sink_.lock()) sink->onCameraDevicesChanged(devices_);
    }
    bool hasSink() const { return !sink_.expired(); }
    int refreshRequests{};
private:
    std::vector<CameraDevice> devices_;
    std::weak_ptr<ICameraDeviceEvents> sink_;
};

class ManualTransport final : public IRobotTransport {
public:
    void setEventSink(std::weak_ptr<IRobotTransportEvents> sink) override { sink_ = std::move(sink); }
    ConnectionState connectionState(RobotId id) const override
    {
        const auto found = states_.find(id);
        return found == states_.end() ? ConnectionState::Disconnected : found->second;
    }
    std::optional<TransportSecurityStatus> security;  // Reported for every robot when set.
    std::optional<TransportSecurityStatus> securityStatus(RobotId) const override { return security; }
    std::optional<RobotMotionLimits> limits;  // Advertised for every Connected robot when set (#336).
    std::optional<RobotMotionLimits> motionLimits(RobotId id) const override
    {
        return connectionState(id) == ConnectionState::Connected ? limits : std::nullopt;
    }
    void connect(RobotId id) override { connectRequests.push_back(id); }
    void disconnect(RobotId id) override { disconnectRequests.push_back(id); }
    void sendCommand(RobotId id, const RobotCommand& command) override
    {
        commands.emplace_back(id, command);
    }
    void publishState(RobotId id, ConnectionState state, Timestamp at)
    {
        states_.insert_or_assign(id, state);
        if (auto sink = sink_.lock()) sink->onConnectionStateChanged(id, state, at);
    }
    void publishTelemetry(const RobotTelemetry& telemetry)
    {
        if (auto sink = sink_.lock()) sink->onTelemetry(telemetry);
    }

    void publishError(const TransportError& error)
    {
        if (auto sink = sink_.lock()) sink->onTransportError(error);
    }

    std::vector<RobotId> connectRequests;
    std::vector<RobotId> disconnectRequests;
    std::vector<std::pair<RobotId, RobotCommand>> commands;

private:
    std::weak_ptr<IRobotTransportEvents> sink_;
    std::map<RobotId, ConnectionState> states_;
};

} // namespace micro_robot::test
