#pragma once

#include <cstddef>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

namespace micro_robot {

// A producer may reuse one fully released frame buffer. In-flight frames keep
// their own storage, and a weak reference cannot observe a buffer being refilled.
class FramePixelBufferPool final {
public:
    using Pixels = std::vector<std::byte>;

    FramePixelBufferPool() = default;
    FramePixelBufferPool(const FramePixelBufferPool&) = delete;
    FramePixelBufferPool& operator=(const FramePixelBufferPool&) = delete;

    // Contents are unspecified. Fill all bytes before publishing as const.
    [[nodiscard]] std::shared_ptr<Pixels> acquire(std::size_t size)
    {
        std::unique_ptr<Pixels> pixels;
        {
            std::lock_guard lock{state_->mutex};
            pixels = std::move(state_->available);
        }
        if (!pixels || pixels->size() != size) pixels = std::make_unique<Pixels>(size);
        return std::shared_ptr<Pixels>(pixels.release(),
            [state = std::weak_ptr<State>(state_)](Pixels* released) {
                std::unique_ptr<Pixels> buffer{released};
                if (const auto pool = state.lock()) {
                    std::lock_guard lock{pool->mutex};
                    if (!pool->available) pool->available = std::move(buffer);
                }
            });
    }

private:
    struct State {
        std::mutex mutex;
        std::unique_ptr<Pixels> available;
    };
    std::shared_ptr<State> state_ = std::make_shared<State>();
};

} // namespace micro_robot
