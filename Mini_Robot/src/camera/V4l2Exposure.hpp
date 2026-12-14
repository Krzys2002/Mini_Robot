#pragma once

#include "camera/CameraTypes.hpp"

#include <functional>

namespace micro_robot {

// Worker-side controls for a V4L2 capture node. A separate control descriptor
// keeps exposure bound to the opened device even if its node path is reused.
class V4l2Exposure final {
public:
    using Ioctl = std::function<int(unsigned long request, void* argument)>;

    explicit V4l2Exposure(const std::string& path);
    explicit V4l2Exposure(Ioctl ioctl);
    ~V4l2Exposure();
    V4l2Exposure(const V4l2Exposure&) = delete;
    V4l2Exposure& operator=(const V4l2Exposure&) = delete;

    [[nodiscard]] CameraExposureState state() const { return state_; }
    [[nodiscard]] std::string setManual(bool enabled);
    [[nodiscard]] std::string restore();

private:
    void probe();
    bool request(unsigned long command, void* argument) const;
    [[nodiscard]] std::optional<int> readControl(std::uint32_t id) const;
    bool setControl(std::uint32_t id, int value) const;

    int descriptor_{-1};
    Ioctl ioctl_;
    int automaticMode_{};
    CameraExposureState state_{CameraExposureState::Unsupported};
    bool restoreRequired_{};
};

} // namespace micro_robot
