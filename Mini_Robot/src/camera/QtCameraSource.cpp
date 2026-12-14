#include "camera/QtCameraSource.hpp"
#include "camera/FramePixelBufferPool.hpp"
#ifdef MICRO_ROBOT_MAC_USB_EXPOSURE
#include "camera/MacUsbCameraExposure.hpp"
#endif

#include <QCamera>
#include <QCameraDevice>
#include <QCameraFormat>
#include <QCoreApplication>
#include <QImage>
#include <QLoggingCategory>
#include <QMediaCaptureSession>
#include <QMediaDevices>
#include <QMetaObject>
#include <QTimer>
#include <QVideoFrame>
#include <QVideoSink>
#if QT_VERSION >= QT_VERSION_CHECK(6, 5, 0)
#include <QPermissions>
#endif

#include <algorithm>
#include <cstring>
#include <mutex>
#include <optional>
#include <utility>

namespace micro_robot {
namespace {
Q_LOGGING_CATEGORY(captureLog, "micro_robot.camera.capture")
}

class QtCameraSource::Backend final : public QObject {
public:
    explicit Backend(QtCameraSource& owner) : owner_(owner) {}
    ~Backend() override
    {
        releaseCapture();
#ifdef MICRO_ROBOT_MAC_USB_EXPOSURE
        if (exposureContext_) {
            QMetaObject::invokeMethod(exposureContext_, [this] {
                (void)exposure_.setManual(false);
                exposure_.forgetDisconnectedDevice();
            }, Qt::BlockingQueuedConnection);
            exposureWorker_.quit();
            exposureWorker_.wait();
        }
#endif
    }

    void start(std::uint64_t generation, const std::string& id, CameraCaptureSettings settings)
    {
        generation_ = generation;
        desired_ = true;
        failed_ = false;
        lastState_.reset();
        // Recreate the native objects on each start, including after a failure.
        releaseCapture();
        mailbox_ = std::make_shared<Mailbox>();
        devices_ = std::make_unique<QMediaDevices>();
        connect(devices_.get(), &QMediaDevices::videoInputsChanged, this, [this, id] {
            const auto inputs = QMediaDevices::videoInputs();
            if (std::none_of(inputs.begin(), inputs.end(), [&](const QCameraDevice& input) {
                    return input.id().toHex().toStdString() == id;
                })) {
                fail(CameraErrorCode::Unavailable, "Selected camera was disconnected", true);
            }
        });
        watchdog_ = std::make_unique<QTimer>();
        watchdog_->setSingleShot(true);
        watchdog_->setTimerType(Qt::PreciseTimer);
        connect(watchdog_.get(), &QTimer::timeout, this, [this] {
            fail(CameraErrorCode::BackendFailure,
                 "Camera stopped delivering valid frames; select a camera or retry Start");
        });
        const auto inputs = QMediaDevices::videoInputs();
        const auto found = std::find_if(inputs.begin(), inputs.end(), [&](const QCameraDevice& input) {
            return input.id().toHex().toStdString() == id;
        });
        if (found == inputs.end()) {
            fail(CameraErrorCode::Unavailable, "Selected camera is unavailable");
            return;
        }
        camera_ = std::make_unique<QCamera>(*found);
        if (settings.resolution) requestResolution(*found, *settings.resolution);
        video_ = std::make_unique<QVideoSink>();
        session_ = std::make_unique<QMediaCaptureSession>();
        session_->setCamera(camera_.get());
        session_->setVideoSink(video_.get());
        connect(camera_.get(), &QCamera::activeChanged, this, [this](bool active) {
            if (failed_) return;
            if (active && desired_) postState(CameraState::Streaming);
            else if (!active && desired_) fail(CameraErrorCode::Unavailable, "Camera capture stopped unexpectedly");
        });
        connect(camera_.get(), &QCamera::errorOccurred, this,
                [this](QCamera::Error, const QString& message) {
            if (!failed_) fail(CameraErrorCode::BackendFailure, message.toStdString());
        });
        // The multimedia backend may emit from another thread. Retain only its
        // newest native frame before scheduling conversion on our worker.
        const auto nativeMailbox = std::make_shared<NativeMailbox>();
        nativeMailbox->target = this;
        connect(video_.get(), &QVideoSink::videoFrameChanged, this,
                [nativeMailbox](const QVideoFrame& frame) {
            // Teardown invalidates target under the same lock. A callback already
            // in flight can retain the mailbox without accessing a dead backend.
            std::lock_guard lock{nativeMailbox->mutex};
            auto* target = nativeMailbox->target;
            if (!target) return;
            nativeMailbox->frame = frame;
            nativeMailbox->capturedAt = MonotonicClock::now();
            if (nativeMailbox->scheduled) return;
            nativeMailbox->scheduled = true;
            QMetaObject::invokeMethod(target, [target, nativeMailbox] {
                QVideoFrame latest;
                Timestamp capturedAt;
                {
                    std::lock_guard lock{nativeMailbox->mutex};
                    latest = std::move(nativeMailbox->frame);
                    capturedAt = nativeMailbox->capturedAt;
                    nativeMailbox->scheduled = false;
                }
                if (nativeMailbox != target->nativeMailbox_) return;
                target->receiveFrame(latest, capturedAt);
            }, Qt::QueuedConnection);
        }, Qt::DirectConnection);
        nativeMailbox_ = nativeMailbox;
        watchdog_->start(CameraFrameTimeout);
        camera_->start();
    }

    void stop(std::uint64_t generation)
    {
        generation_ = generation;
        lastState_.reset();
        desired_ = false;
        failed_ = false;
        releaseCapture();
#ifdef MICRO_ROBOT_MAC_USB_EXPOSURE
        if (exposureContext_) {
            stopAwaitingExposure_ = generation;
            return;
        }
#endif
        postState(CameraState::Stopped);
    }

#ifdef MICRO_ROBOT_MAC_USB_EXPOSURE
    void setManualExposure(std::uint64_t generation, bool enabled)
    {
        if (generation != generation_ || !desired_ || failed_ || lastState_ != CameraState::Streaming) return;
        if (!exposureContext_) {
            exposureContext_ = new QObject;
            exposureContext_->moveToThread(&exposureWorker_);
            connect(&exposureWorker_, &QThread::finished, exposureContext_, &QObject::deleteLater);
            exposureWorker_.start();
        }
        pendingExposure_ = ExposureRequest{generation, enabled, false};
        dispatchExposure();
    }
#endif

private:
    struct NativeMailbox {
        std::mutex mutex;
        QVideoFrame frame;
        Backend* target{}; // Protected by mutex; nulled before native teardown.
        Timestamp capturedAt{};
        bool scheduled{};
    };

    struct Mailbox {
        std::mutex mutex;
        FramePtr frame;
        bool scheduled{};
    };

    // Qt does not adjust an unsupported size itself; keep the default format then.
    void requestResolution(const QCameraDevice& device, CameraResolution requested)
    {
        const QSize size{static_cast<int>(requested.width), static_cast<int>(requested.height)};
        QCameraFormat best;
        for (const auto& format : device.videoFormats()) {
            if (format.resolution() == size
                && (best.isNull() || format.maxFrameRate() > best.maxFrameRate())) best = format;
        }
        if (best.isNull()) {
            qCWarning(captureLog) << "event=camera_resolution_fallback" << "backend=qt"
                                  << "id=" << QString::fromLatin1(device.id().toHex())
                                  << "requested=" << size << "actual=default";
            return;
        }
        camera_->setCameraFormat(best);
    }

    void postState(CameraState state)
    {
        if (lastState_ == state) return;
        lastState_ = state;
        QMetaObject::invokeMethod(&owner_, [owner = &owner_, generation = generation_, state] {
            owner->receiveState(generation, state);
        }, Qt::QueuedConnection);
    }

    void reportError(CameraErrorCode code, const std::string& message)
    {
        const CameraError error{code, message, MonotonicClock::now()};
        QMetaObject::invokeMethod(&owner_, [owner = &owner_, generation = generation_, error] {
            owner->receiveError(generation, error);
        }, Qt::QueuedConnection);
    }

#ifdef MICRO_ROBOT_MAC_USB_EXPOSURE
    struct ExposureRequest {
        std::uint64_t generation;
        bool manual;
        bool disconnected;
    };

    void dispatchExposure()
    {
        if (exposureBusy_) return;
        // A session's restore always precedes the next session's latest user request.
        auto request = pendingRestore_ ? std::exchange(pendingRestore_, {})
                                       : std::exchange(pendingExposure_, {});
        if (!request) {
            if (std::exchange(stopAwaitingExposure_, {}) == generation_) postState(CameraState::Stopped);
            return;
        }
        exposureBusy_ = true;
        QMetaObject::invokeMethod(exposureContext_, [this, request = *request] {
            std::string error;
            if (request.disconnected)
                exposure_.forgetDisconnectedDevice();
            else
                error = exposure_.setManual(request.manual);
            QMetaObject::invokeMethod(this, [this, request, error = std::move(error), state = exposure_.state()] {
                if (request.generation == generation_ && !request.disconnected) {
                    if (!error.empty()) {
                        if (desired_ && !failed_)
                            reportError(CameraErrorCode::BackendFailure, error);
                        else
                            qCWarning(captureLog) << QString::fromStdString(error);
                    }
                    QMetaObject::invokeMethod(&owner_,
                        [owner = &owner_, generation = request.generation, state] {
                            owner->receiveExposure(generation, state);
                        }, Qt::QueuedConnection);
                }
                exposureBusy_ = false;
                dispatchExposure();
            }, Qt::QueuedConnection);
        }, Qt::QueuedConnection);
    }
#endif

    void releaseCapture([[maybe_unused]] bool deviceRemoved = false)
    {
        // Disconnect before stopping: inactive/error signals during teardown are
        // not a new capture failure. Release native resources on the worker before
        // acknowledging quiescence to the owner.
        if (nativeMailbox_) {
            std::lock_guard lock{nativeMailbox_->mutex};
            nativeMailbox_->target = nullptr;
        }
        watchdog_.reset();
        devices_.reset();
        if (camera_) {
            QObject::disconnect(camera_.get(), nullptr, this, nullptr);
            camera_->stop();
        }
        session_.reset();
        camera_.reset();
        video_.reset();
        nativeMailbox_.reset();
        mailbox_.reset();
#ifdef MICRO_ROBOT_MAC_USB_EXPOSURE
        if (exposureContext_) {
            pendingExposure_.reset();
            pendingRestore_ = ExposureRequest{generation_, false, deviceRemoved};
            dispatchExposure();
        }
#endif
    }

    void fail(CameraErrorCode code, const std::string& message, bool deviceRemoved = false)
    {
        if (failed_) return;
        failed_ = true;
        desired_ = false;
        // Invalidate already queued converted delivery immediately.
        if (mailbox_) {
            std::lock_guard lock{mailbox_->mutex};
            mailbox_->frame.reset();
        }
        const auto terminal = code == CameraErrorCode::Unavailable && camera_
            ? CameraState::Disconnected : CameraState::Fault;
        // Failure may arrive inside a native object's signal. Defer destruction
        // until that callback has returned; a concurrent stop supersedes it.
        QTimer::singleShot(0, this, [this, generation = generation_, code, message, terminal, deviceRemoved] {
            if (generation != generation_) return;
            releaseCapture(deviceRemoved);
            reportError(code, message);
            postState(terminal);
        });
    }

    void receiveFrame(const QVideoFrame& native, Timestamp capturedAt)
    {
        if (!desired_ || failed_ || lastState_ != CameraState::Streaming) return;
        const auto image = native.toImage().convertToFormat(QImage::Format_RGBA8888);
        if (image.isNull()) {
            fail(CameraErrorCode::InvalidFrame, "Could not convert camera frame");
            return;
        }
        watchdog_->start(CameraFrameTimeout);
        const auto stride = static_cast<std::size_t>(image.bytesPerLine());
        auto pixels = pixelBuffers_.acquire(stride * static_cast<std::size_t>(image.height()));
        std::memcpy(pixels->data(), image.constBits(), pixels->size());
        auto frame = std::make_shared<const Frame>(Frame{
            sequence_++, capturedAt, static_cast<std::uint32_t>(image.width()),
            static_cast<std::uint32_t>(image.height()), stride, PixelFormat::Rgba8,
            std::move(pixels),
            FrameTiming{.receivedAt = capturedAt, .observationSource = ObservationTimeSource::Receipt}});
        const auto mailbox = mailbox_;
        {
            std::lock_guard lock{mailbox->mutex};
            mailbox->frame = std::move(frame);
            if (mailbox->scheduled) return;
            mailbox->scheduled = true;
        }
        QMetaObject::invokeMethod(&owner_, [owner = &owner_, mailbox, generation = generation_] {
            FramePtr latest;
            {
                std::lock_guard lock{mailbox->mutex};
                latest = std::move(mailbox->frame);
                mailbox->scheduled = false;
            }
            if (!latest || generation != owner->generation_
                || owner->state_ != CameraState::Streaming) return;
            if (auto sink = owner->sink_.lock()) sink->onFrame(std::move(latest));
        }, Qt::QueuedConnection);
    }

    QtCameraSource& owner_;
    std::unique_ptr<QMediaDevices> devices_;
    std::unique_ptr<QTimer> watchdog_;
    std::unique_ptr<QVideoSink> video_;
    std::unique_ptr<QCamera> camera_;
    std::unique_ptr<QMediaCaptureSession> session_;
    std::shared_ptr<NativeMailbox> nativeMailbox_;
    std::shared_ptr<Mailbox> mailbox_;
    FramePixelBufferPool pixelBuffers_;
#ifdef MICRO_ROBOT_MAC_USB_EXPOSURE
    // Only the USB worker accesses the native exposure session. The capture
    // worker holds one pending user request and preserves restore ordering.
    QThread exposureWorker_;
    QObject* exposureContext_{};
    MacUsbCameraExposure exposure_;
    std::optional<ExposureRequest> pendingExposure_;
    std::optional<ExposureRequest> pendingRestore_;
    std::optional<std::uint64_t> stopAwaitingExposure_;
    bool exposureBusy_{};
#endif
    std::optional<CameraState> lastState_;
    std::uint64_t generation_{};
    std::uint64_t sequence_{};
    bool desired_{};
    bool failed_{};
};

QtCameraSource::QtCameraSource(CameraDevice device, CameraCaptureSettings settings)
    : device_(std::move(device)), settings_(settings)
{
#ifdef MICRO_ROBOT_MAC_USB_EXPOSURE
    if (MacUsbCameraExposure::supports(device_.id)) exposureState_ = CameraExposureState::Automatic;
#endif
    backend_ = new Backend(*this);
    backend_->moveToThread(&worker_);
    connect(&worker_, &QThread::finished, backend_, &QObject::deleteLater);
    worker_.start();
}

QtCameraSource::~QtCameraSource()
{
    sink_.reset();
    worker_.quit();
    worker_.wait();
}

void QtCameraSource::setEventSink(std::weak_ptr<ICameraEvents> sink) { sink_ = std::move(sink); }
CameraInfo QtCameraSource::info() const
{
#if defined(Q_OS_LINUX)
    // Qt's Linux IDs may also be recyclable video-node paths. Until this adapter
    // resolves physical metadata, persistence must fail closed here too.
    return {device_.id, device_.displayName, std::nullopt};
#else
    return {device_.id, device_.displayName, device_.id};
#endif
}
CameraState QtCameraSource::state() const { return state_; }

void QtCameraSource::start()
{
    if (startRequested_ || stopRequested_ || state_ == CameraState::Streaming) return;
    startRequested_ = true;
    const auto generation = ++generation_;
    QTimer::singleShot(0, this, [this, generation] {
        if (generation != generation_) return;
        receiveState(generation, CameraState::Starting);
        // A state callback may cancel this request.
        if (generation != generation_) return;
#if QT_VERSION >= QT_VERSION_CHECK(6, 5, 0)
        // An absent device must fail without prompting for camera permission.
        const auto inputs = QMediaDevices::videoInputs();
        if (std::none_of(inputs.begin(), inputs.end(), [this](const QCameraDevice& input) {
                return input.id().toHex().toStdString() == device_.id;
            })) {
            beginStart(generation);
            return;
        }
        const QCameraPermission permission;
        const auto status = QCoreApplication::instance()->checkPermission(permission);
        if (status == Qt::PermissionStatus::Undetermined) {
            QCoreApplication::instance()->requestPermission(permission, this,
                [this, generation](const QPermission& result) {
                    if (generation != generation_) return;
                    if (result.status() == Qt::PermissionStatus::Granted) beginStart(generation);
                    else {
                        receiveError(generation, {CameraErrorCode::PermissionDenied,
                            "Camera permission denied; allow camera access in system settings",
                            MonotonicClock::now()});
                        receiveState(generation, CameraState::Fault);
                    }
                });
            return;
        }
        if (status == Qt::PermissionStatus::Denied) {
            receiveError(generation, {CameraErrorCode::PermissionDenied,
                "Camera permission denied; allow camera access in system settings", MonotonicClock::now()});
            receiveState(generation, CameraState::Fault);
            return;
        }
#endif
        beginStart(generation);
    });
}

void QtCameraSource::beginStart(std::uint64_t generation)
{
    QMetaObject::invokeMethod(backend_, [backend = backend_, generation, id = device_.id,
                                         settings = settings_] {
        backend->start(generation, id, settings);
    }, Qt::QueuedConnection);
}

void QtCameraSource::stop()
{
    if (stopRequested_ || (!startRequested_ && state_ != CameraState::Streaming
                           && state_ != CameraState::Starting)) return;
    startRequested_ = false;
    stopRequested_ = true;
    const auto generation = ++generation_;
    QTimer::singleShot(0, this, [this, generation] {
        if (generation != generation_) return;
        receiveState(generation, CameraState::Stopping);
        QMetaObject::invokeMethod(backend_, [backend = backend_, generation] {
            backend->stop(generation);
        }, Qt::QueuedConnection);
    });
}

void QtCameraSource::receiveState(std::uint64_t generation, CameraState state)
{
    if (generation != generation_) return;
    state_ = state;
    if (state != CameraState::Starting) startRequested_ = false;
    if (state == CameraState::Stopped || state == CameraState::Disconnected
        || state == CameraState::Fault) stopRequested_ = false;
    if (auto sink = sink_.lock()) sink->onCameraStateChanged(state, MonotonicClock::now());
}

void QtCameraSource::receiveError(std::uint64_t generation, const CameraError& error)
{
    if (generation != generation_) return;
    if (auto sink = sink_.lock()) sink->onCameraError(error);
}

void QtCameraSource::setManualExposure(bool enabled)
{
#ifdef MICRO_ROBOT_MAC_USB_EXPOSURE
    if (exposureState_ == CameraExposureState::Unsupported || state_ != CameraState::Streaming || stopRequested_)
        return;
    QMetaObject::invokeMethod(backend_, [backend = backend_, generation = generation_, enabled] {
        backend->setManualExposure(generation, enabled);
    }, Qt::QueuedConnection);
#else
    (void)enabled;
#endif
}

void QtCameraSource::receiveExposure(std::uint64_t generation, CameraExposureState state)
{
    if (generation != generation_) return;
    exposureState_ = state;
    if (auto sink = sink_.lock()) sink->onCameraExposureChanged();
}

QtCameraSourceFactory::QtCameraSourceFactory(CameraCaptureSettings settings) : settings_(settings) {}

bool QtCameraSourceFactory::supports(const CameraDevice& device) const
{
    const auto id = QByteArray::fromStdString(device.id);
    return !id.isEmpty() && id.size() % 2 == 0 && QByteArray::fromHex(id).toHex() == id;
}

std::unique_ptr<ICameraSource> QtCameraSourceFactory::create(const CameraDevice& device)
{
    if (!supports(device)) return nullptr;
    return std::make_unique<QtCameraSource>(device, settings_);
}

} // namespace micro_robot
