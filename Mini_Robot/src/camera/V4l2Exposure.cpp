#include "camera/V4l2Exposure.hpp"

#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cerrno>
#include <utility>

namespace micro_robot {
namespace {
constexpr auto ExposureUnit = std::chrono::microseconds{100};
constexpr int ManualExposure = ManualCameraExposureDuration / ExposureUnit;
constexpr auto Unusable = V4L2_CTRL_FLAG_DISABLED | V4L2_CTRL_FLAG_READ_ONLY | V4L2_CTRL_FLAG_WRITE_ONLY;
}

V4l2Exposure::V4l2Exposure(const std::string& path)
{
    do {
        descriptor_ = ::open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    } while (descriptor_ < 0 && errno == EINTR);
    if (descriptor_ >= 0) probe();
}

V4l2Exposure::V4l2Exposure(Ioctl ioctl) : ioctl_(std::move(ioctl))
{
    probe();
}

V4l2Exposure::~V4l2Exposure()
{
    (void)restore();
    if (descriptor_ >= 0) ::close(descriptor_);
}

bool V4l2Exposure::request(unsigned long command, void* argument) const
{
    int result;
    do {
        result = ioctl_ ? ioctl_(command, argument) : ::ioctl(descriptor_, command, argument);
    } while (result < 0 && errno == EINTR);
    return result == 0;
}

std::optional<int> V4l2Exposure::readControl(std::uint32_t id) const
{
    v4l2_control control{};
    control.id = id;
    if (!request(VIDIOC_G_CTRL, &control)) return {};
    return control.value;
}

bool V4l2Exposure::setControl(std::uint32_t id, int value) const
{
    v4l2_control control{};
    control.id = id;
    control.value = value;
    return request(VIDIOC_S_CTRL, &control) && readControl(id) == value;
}

void V4l2Exposure::probe()
{
    v4l2_queryctrl mode{};
    mode.id = V4L2_CID_EXPOSURE_AUTO;
    if (!request(VIDIOC_QUERYCTRL, &mode) || mode.type != V4L2_CTRL_TYPE_MENU || (mode.flags & Unusable)) return;
    v4l2_queryctrl time{};
    time.id = V4L2_CID_EXPOSURE_ABSOLUTE;
    // The absolute shutter control can be inactive in automatic mode.
    if (!request(VIDIOC_QUERYCTRL, &time) || time.type != V4L2_CTRL_TYPE_INTEGER || (time.flags & Unusable)
        || ManualExposure < time.minimum || ManualExposure > time.maximum || time.step <= 0
        || (static_cast<std::int64_t>(ManualExposure) - time.minimum) % time.step != 0) return;

    const auto offers = [this](std::uint32_t index) {
        v4l2_querymenu item{};
        item.id = V4L2_CID_EXPOSURE_AUTO;
        item.index = index;
        return request(VIDIOC_QUERYMENU, &item);
    };
    if (!offers(V4L2_EXPOSURE_MANUAL)) return;
    const bool autoOffered = offers(V4L2_EXPOSURE_AUTO);
    const bool apertureOffered = offers(V4L2_EXPOSURE_APERTURE_PRIORITY);
    if (!autoOffered && !apertureOffered) return;
    const auto current = readControl(V4L2_CID_EXPOSURE_AUTO);
    if (!current) return;
    const auto isAutomatic = [&](int value) {
        return (autoOffered && value == V4L2_EXPOSURE_AUTO)
            || (apertureOffered && value == V4L2_EXPOSURE_APERTURE_PRIORITY);
    };
    if (isAutomatic(*current)) automaticMode_ = *current;
    else if (isAutomatic(mode.default_value)) automaticMode_ = mode.default_value;
    else automaticMode_ = autoOffered ? V4L2_EXPOSURE_AUTO : V4L2_EXPOSURE_APERTURE_PRIORITY;
    state_ = CameraExposureState::Unknown;
    if (isAutomatic(*current)) state_ = CameraExposureState::Automatic;
    else if (*current == V4L2_EXPOSURE_MANUAL && readControl(V4L2_CID_EXPOSURE_ABSOLUTE) == ManualExposure)
        state_ = CameraExposureState::Manual;
}

std::string V4l2Exposure::setManual(bool enabled)
{
    if (state_ == CameraExposureState::Unsupported) return "This V4L2 camera does not support 15.6 ms manual exposure.";
    if (!enabled) {
        if (state_ == CameraExposureState::Automatic && !restoreRequired_) return {};
        if (!setControl(V4L2_CID_EXPOSURE_AUTO, automaticMode_)) {
            state_ = CameraExposureState::Unknown;
            return "Could not confirm automatic exposure on the V4L2 camera.";
        }
        state_ = CameraExposureState::Automatic;
        restoreRequired_ = false;
        return {};
    }

    // A failed readback may follow a successful write. Keep responsibility for
    // restoring automatic mode until the camera confirms it.
    restoreRequired_ = true;
    if (setControl(V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_MANUAL)
        && setControl(V4L2_CID_EXPOSURE_ABSOLUTE, ManualExposure)) {
        state_ = CameraExposureState::Manual;
        return {};
    }
    if (auto error = setManual(false); !error.empty()) return error;
    return "Could not confirm 15.6 ms manual exposure on the V4L2 camera. Automatic exposure was restored.";
}

std::string V4l2Exposure::restore()
{
    return restoreRequired_ ? setManual(false) : std::string{};
}

} // namespace micro_robot
