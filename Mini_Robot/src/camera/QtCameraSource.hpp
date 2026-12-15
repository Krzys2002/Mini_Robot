#pragma once

#include "camera/ICameraSourceFactory.hpp"

#include <QObject>
#include <QThread>

#include <cstdint>
#include <memory>

namespace micro_robot {

// Qt Multimedia adapter. Create and use on the Qt application thread (camera
// permission requests require it); public calls and callbacks stay on that thread.
// Device loss, invalid frames, or a three-second capture stall are recoverable
// terminal states; Start recreates capture. Native capture and pixel conversion
// run on a dedicated worker; frame delivery has a single latest-frame slot.
// Creation does not open the device. A requested resolution selects the device's
// fastest format of exactly that size; without one, Qt's default format is kept.
class QtCameraSource final : public QObject, public ICameraSource {
public:
    explicit QtCameraSource(CameraDevice device, CameraCaptureSettings settings = {});
    ~QtCameraSource() override;
    QtCameraSource(const QtCameraSource&) = delete;
    QtCameraSource& operator=(const QtCameraSource&) = delete;

    void setEventSink(std::weak_ptr<ICameraEvents> sink) override;
    [[nodiscard]] CameraInfo info() const override;
    [[nodiscard]] CameraState state() const override;
    void start() override;
    void stop() override;
    [[nodiscard]] CameraExposureState exposureState() const override { return exposureState_; }
    void setManualExposure(bool enabled) override;

private:
    class Backend;
    void beginStart(std::uint64_t generation);
    void receiveState(std::uint64_t generation, CameraState state);
    void receiveError(std::uint64_t generation, const CameraError& error);
    void receiveExposure(std::uint64_t generation, CameraExposureState state);

    CameraDevice device_;
    CameraCaptureSettings settings_;
    std::weak_ptr<ICameraEvents> sink_;
    QThread worker_;
    Backend* backend_{}; // Worker thread deletes it when that thread finishes.
    CameraState state_{CameraState::Stopped};
    CameraExposureState exposureState_{CameraExposureState::Unsupported};
    std::uint64_t generation_{};
    bool startRequested_{};
    bool stopRequested_{};
};

class QtCameraSourceFactory final : public ICameraSourceFactory {
public:
    explicit QtCameraSourceFactory(CameraCaptureSettings settings = {});
    [[nodiscard]] bool supports(const CameraDevice& device) const override;
    [[nodiscard]] std::unique_ptr<ICameraSource> create(const CameraDevice& device) override;

private:
    CameraCaptureSettings settings_;
};

} // namespace micro_robot
