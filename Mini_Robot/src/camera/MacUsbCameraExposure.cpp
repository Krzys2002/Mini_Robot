#include "camera/MacUsbCameraExposure.hpp"

#include <QByteArray>
#include <libusb.h>

#include <array>
#include <cstdint>
#include <utility>

namespace micro_robot {
namespace {
constexpr std::uint16_t VendorId = 0x32e4;
constexpr std::uint16_t ProductId = 0x9422;
constexpr unsigned ControlTimeoutMs = 700;
constexpr std::uint8_t UvcManualMode = 0x01;
constexpr std::uint8_t UvcAperturePriorityMode = 0x08;
constexpr int AeModeSelector = 0x02;
constexpr int ExposureSelector = 0x04;
constexpr std::uint32_t ExposureUnits = ManualCameraExposureDuration / std::chrono::microseconds{100};
constexpr std::array<unsigned char, 4> ExposureValue{
    ExposureUnits & 0xff, (ExposureUnits >> 8) & 0xff, (ExposureUnits >> 16) & 0xff, ExposureUnits >> 24};

// VideoControl camera terminal (UVC 1.0, class-specific INPUT_TERMINAL).
std::optional<std::uint16_t> cameraTerminal(libusb_device* device)
{
    libusb_config_descriptor* config = nullptr;
    if (libusb_get_active_config_descriptor(device, &config) != LIBUSB_SUCCESS) return {};
    const std::unique_ptr<libusb_config_descriptor, decltype(&libusb_free_config_descriptor)>
        ownedConfig{config, &libusb_free_config_descriptor};
    for (int i = 0; i < config->bNumInterfaces; ++i) {
        const auto& interface = config->interface[i];
        if (interface.num_altsetting <= 0) continue;
        const auto& control = interface.altsetting[0];
        if (control.bInterfaceClass != LIBUSB_CLASS_VIDEO || control.bInterfaceSubClass != 1) continue;
        for (int offset = 0; offset + 3 <= control.extra_length;) {
            const auto* descriptor = control.extra + offset;
            const int length = descriptor[0];
            if (length < 3 || length > control.extra_length - offset) break;
            if (length >= 6 && descriptor[1] == 0x24 && descriptor[2] == 2
                && descriptor[4] == 1 && descriptor[5] == 2)
                return static_cast<std::uint16_t>((descriptor[3] << 8) | control.bInterfaceNumber);
            offset += length;
        }
    }
    return {};
}
}

struct MacUsbCameraExposure::Connection {
    ~Connection()
    {
        if (handle) libusb_close(handle);
        if (context) libusb_exit(context);
    }

    std::string open()
    {
        if (libusb_init(&context) != LIBUSB_SUCCESS) return "Cannot initialize USB exposure control.";
        libusb_device** devices = nullptr;
        const auto count = libusb_get_device_list(context, &devices);
        if (count < 0) return "Cannot enumerate USB exposure controls.";
        const auto freeDevices = [](libusb_device** list) { libusb_free_device_list(list, 1); };
        const std::unique_ptr<libusb_device*, decltype(freeDevices)> ownedDevices{devices, freeDevices};
        libusb_device* match = nullptr;
        for (ssize_t i = 0; i < count; ++i) {
            libusb_device_descriptor descriptor{};
            if (libusb_get_device_descriptor(devices[i], &descriptor) != LIBUSB_SUCCESS
                || descriptor.idVendor != VendorId || descriptor.idProduct != ProductId)
                continue;
            if (match) return "Manual exposure requires a single connected USB camera of this model.";
            match = devices[i];
        }
        if (!match) return "The selected USB camera is no longer available for exposure control.";
        const auto camera = cameraTerminal(match);
        if (!camera || libusb_open(match, &handle) != LIBUSB_SUCCESS)
            return "Cannot open the selected USB camera's exposure control.";
        terminal = *camera;
        return {};
    }

    template <std::size_t N>
    bool set(int selector, std::array<unsigned char, N> value)
    {
        constexpr auto SetCurrent = 0x01;
        constexpr auto GetCurrent = 0x81;
        const auto control = static_cast<std::uint16_t>(selector << 8);
        if (libusb_control_transfer(handle, 0x21, SetCurrent, control, terminal,
                value.data(), value.size(), ControlTimeoutMs) != static_cast<int>(N))
            return false;
        std::array<unsigned char, N> readback{};
        return libusb_control_transfer(handle, 0xa1, GetCurrent, control, terminal,
            readback.data(), readback.size(), ControlTimeoutMs) == static_cast<int>(N)
            && readback == value;
    }

    libusb_context* context{};
    libusb_device_handle* handle{};
    std::uint16_t terminal{};
};

MacUsbCameraExposure::MacUsbCameraExposure() = default;
MacUsbCameraExposure::~MacUsbCameraExposure()
{
    if (connection_) (void)setManual(false);
}

bool MacUsbCameraExposure::supports(const std::string& qtDeviceId)
{
    // macOS USB IDs embed the vendor/product after the location. Qt hex-encodes
    // that native string for camera selection. The location may change by port.
    const auto nativeId = QByteArray::fromHex(QByteArray::fromStdString(qtDeviceId));
    if (!nativeId.startsWith("0x") || nativeId.size() <= 10) return false;
    bool valid = false;
    const auto id = nativeId.mid(2).toULongLong(&valid, 16);
    return valid && (id & 0xffffffffULL) == ((std::uint64_t{VendorId} << 16) | ProductId);
}

CameraExposureState MacUsbCameraExposure::state() const
{
    return state_;
}

void MacUsbCameraExposure::forgetDisconnectedDevice()
{
    connection_.reset();
    state_ = CameraExposureState::Unknown;
}

std::string MacUsbCameraExposure::setManual(bool enabled)
{
    if (!enabled) {
        if (!connection_) return {};
        if (!connection_->set(AeModeSelector, std::array{UvcAperturePriorityMode})) {
            state_ = CameraExposureState::Unknown;
            return "Could not confirm automatic exposure on the USB camera.";
        }
        connection_.reset();
        state_ = CameraExposureState::Automatic;
        return {};
    }

    if (state_ == CameraExposureState::Manual) return {};
    if (!connection_) {
        auto connection = std::make_unique<Connection>();
        if (auto error = connection->open(); !error.empty()) return error;
        connection_ = std::move(connection);
    }
    if (connection_->set(AeModeSelector, std::array{UvcManualMode})
        && connection_->set(ExposureSelector, ExposureValue)) {
        state_ = CameraExposureState::Manual;
        return {};
    }
    if (auto error = setManual(false); !error.empty()) return error;
    return "Could not confirm 15.6 ms manual exposure on the USB camera. Automatic exposure was restored.";
}

} // namespace micro_robot
