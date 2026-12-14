#pragma once

#include "camera/CameraTypes.hpp"

#include <memory>
#include <string>

namespace micro_robot {

// Worker-side control for the commissioned 32e4:9422 USB camera on macOS.
class MacUsbCameraExposure final {
public:
    MacUsbCameraExposure();
    ~MacUsbCameraExposure();

    [[nodiscard]] static bool supports(const std::string& qtDeviceId);
    [[nodiscard]] CameraExposureState state() const;
    [[nodiscard]] std::string setManual(bool enabled);
    void forgetDisconnectedDevice();

private:
    struct Connection;
    std::unique_ptr<Connection> connection_;
    CameraExposureState state_{CameraExposureState::Automatic};
};

} // namespace micro_robot
