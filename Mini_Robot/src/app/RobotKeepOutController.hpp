#pragma once

#include "infrastructure/configuration/ApplicationConfig.hpp"
#include "planning/RobotKeepOuts.hpp"
#include "world/WorldSnapshot.hpp"

#include <QObject>
#include <QString>

#include <cstddef>
#include <optional>
#include <vector>

namespace micro_robot {

// Release events kept for the operator display.
inline constexpr std::size_t kMaxRecentKeepOutReleases = 8;

// The [robot_footprint] body shared by robot masks and keep-outs. The speed bound
// is raised to the manual linear limit when lower, so growth always covers the
// fastest commanded speed; `raised` reports that.
[[nodiscard]] RobotBodyModel robotBodyModel(const ApplicationConfig& config, bool* raised = nullptr);
[[nodiscard]] RobotKeepOutSettings robotKeepOutSettings(const ApplicationConfig& config, const RobotBodyModel& body);

// Owner-thread keep-out service for the desktop (#320). On every refresh it binds
// the world model's frame and re-derives the keep-out disc of every tracked
// robot from a detached snapshot; lost discs stay until tracking recovers, the
// operator releases them, or a Valid detected map verifies their coverage.
//
// Detected-map coverage comes from #95 (95b). Until it is wired, nothing calls
// setCoverage() in the desktop, so lost discs are released only by recovery or
// the operator. Planning (#92) and the motion guard are the future consumers of
// discsFor(); nothing queries the discs yet.
class RobotKeepOutController final : public QObject {
    Q_OBJECT
public:
    // Throws std::invalid_argument for settings validateRobotKeepOutSettings rejects.
    explicit RobotKeepOutController(RobotKeepOutSettings settings, std::optional<RobotId> ego = std::nullopt,
                                    QObject* parent = nullptr);

    // Binds snapshot.workspaceFrameId with its bounds (a missing frame suspends the
    // keep-outs rather than dropping them), updates every disc at `now` and applies
    // the latest coverage. Emits changed().
    void refresh(const WorldSnapshot& snapshot, Timestamp now);
    // Latest detected-map evidence (95b). Applied at once and on every refresh.
    void setCoverage(std::optional<KeepOutCoverage> coverage);
    // Explicit operator release of a lost keep-out; false when the robot has none.
    bool release(RobotId robot);

    [[nodiscard]] std::vector<RobotKeepOut> keepOuts() const { return tracker_.keepOuts(); }
    [[nodiscard]] std::vector<KeepOutDisc> discsFor(std::optional<RobotId> ego) const { return tracker_.discsFor(ego); }
    [[nodiscard]] std::vector<RobotId> lostRobots() const;
    [[nodiscard]] const std::vector<KeepOutReleaseEvent>& recentReleases() const noexcept { return releases_; }
    [[nodiscard]] const RobotKeepOutSettings& settings() const noexcept { return tracker_.settings(); }
    [[nodiscard]] std::optional<RobotId> ego() const noexcept { return ego_; }
    // Operator text: one line per keep-out with state, pose age, radius and, when
    // lost, for how long; then the recent releases.
    [[nodiscard]] QString status() const;

signals:
    void changed();

private:
    void record(const std::vector<KeepOutReleaseEvent>& events);

    RobotKeepOutTracker tracker_;
    std::optional<RobotId> ego_;
    std::optional<KeepOutCoverage> coverage_;
    std::optional<Timestamp> refreshedAt_;
    std::vector<KeepOutReleaseEvent> releases_;
};

} // namespace micro_robot
