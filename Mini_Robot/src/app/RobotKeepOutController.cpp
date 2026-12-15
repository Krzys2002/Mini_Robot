#include "app/RobotKeepOutController.hpp"
#include "control/VelocityLimits.hpp"

#include <QStringList>

#include <algorithm>
#include <chrono>
#include <utility>

namespace micro_robot {
namespace {

constexpr double kMillimetresPerMetre = 1000.0;

[[nodiscard]] double milliseconds(Duration duration)
{
    return std::chrono::duration<double, std::milli>(duration).count();
}

[[nodiscard]] double seconds(Duration duration)
{
    return std::chrono::duration<double>(duration).count();
}

} // namespace

RobotBodyModel robotBodyModel(const ApplicationConfig& config, bool* raised)
{
    const auto& footprint = config.robotFootprint;
    RobotBodyModel body{Meters{footprint.radiusMeters}, Meters{footprint.heightMeters},
                        Meters{footprint.localizationUncertaintyMeters}, footprint.maxSpeedMetersPerSecond};
    const double manualLimit = config.manual.maximumLinearMetersPerSecond.value_or(kFallbackMaximumLinearMetersPerSecond);
    const bool raise = body.maxSpeedMetersPerSecond < manualLimit;
    if (raise) body.maxSpeedMetersPerSecond = manualLimit;
    if (raised) *raised = raise;
    return body;
}

RobotKeepOutSettings robotKeepOutSettings(const ApplicationConfig& config, const RobotBodyModel& body)
{
    return RobotKeepOutSettings{body, Meters{config.robotFootprint.keepOutMaxGrowthMeters}};
}

RobotKeepOutController::RobotKeepOutController(RobotKeepOutSettings settings, std::optional<RobotId> ego,
                                               QObject* parent)
    : QObject(parent), tracker_(settings), ego_(ego)
{
}

void RobotKeepOutController::record(const std::vector<KeepOutReleaseEvent>& events)
{
    for (const auto& event : events) releases_.push_back(event);
    if (releases_.size() > kMaxRecentKeepOutReleases)
        releases_.erase(releases_.begin(),
                        releases_.begin() + static_cast<std::ptrdiff_t>(releases_.size() - kMaxRecentKeepOutReleases));
}

void RobotKeepOutController::refresh(const WorldSnapshot& snapshot, Timestamp now)
{
    record(tracker_.bindFrame(snapshot.workspaceFrameId,
                              snapshot.workspaceFrameId ? snapshot.workspace : std::nullopt));
    record(tracker_.update(snapshot.robots, now));
    if (coverage_) record(tracker_.releaseCovered(*coverage_));
    refreshedAt_ = now;
    emit changed();
}

void RobotKeepOutController::setCoverage(std::optional<KeepOutCoverage> coverage)
{
    coverage_ = std::move(coverage);
    if (coverage_) record(tracker_.releaseCovered(*coverage_));
    emit changed();
}

bool RobotKeepOutController::release(RobotId robot)
{
    if (!tracker_.remove(robot)) return false;
    record({{robot, KeepOutRelease::OperatorRemoved}});
    emit changed();
    return true;
}

std::vector<RobotId> RobotKeepOutController::lostRobots() const
{
    std::vector<RobotId> lost;
    for (const auto& keepOut : tracker_.keepOuts())
        if (keepOut.state == KeepOutState::Lost) lost.push_back(keepOut.robot);
    return lost;
}

QString RobotKeepOutController::status() const
{
    if (!tracker_.frameId()) {
        const auto suspended = tracker_.suspendedFrameId();
        if (!suspended || tracker_.keepOuts().empty()) return QStringLiteral("Robot keep-outs: no workspace frame.");
        return QStringLiteral("Robot keep-outs: no workspace frame; %1 keep-out(s) of frame %2 (%3 lost) retained "
                              "until that frame returns, not used meanwhile.")
            .arg(tracker_.keepOuts().size())
            .arg(QString::fromStdString(*suspended))
            .arg(tracker_.lostCount());
    }
    const auto keepOuts = tracker_.keepOuts();
    QStringList lines;
    if (keepOuts.empty()) lines << QStringLiteral("Robot keep-outs: no tracked robots.");
    for (const auto& keepOut : keepOuts) {
        auto line = QStringLiteral("Robot %1%2: %3")
                        .arg(keepOut.robot.value())
                        .arg(ego_ && keepOut.robot == *ego_ ? QStringLiteral(" (ego, not in its own checks)") : QString{})
                        .arg(QString::fromUtf8(keepOutStateName(keepOut.state)));
        if (keepOut.state == KeepOutState::Lost) {
            line += QStringLiteral(" for %1 s, retained at (%2, %3) m")
                        .arg(refreshedAt_ && keepOut.lostAt && *refreshedAt_ >= *keepOut.lostAt
                                 ? seconds(*refreshedAt_ - *keepOut.lostAt)
                                 : 0.0,
                             0, 'f', 1)
                        .arg(keepOut.disc.centre.x.value, 0, 'f', 3)
                        .arg(keepOut.disc.centre.y.value, 0, 'f', 3);
        } else {
            line += QStringLiteral(", pose %1 ms old").arg(milliseconds(keepOut.age), 0, 'f', 0);
        }
        line += QStringLiteral(", radius %1 mm (+%2 mm motion)")
                    .arg(keepOut.disc.radius.value * kMillimetresPerMetre, 0, 'f', 0)
                    .arg(keepOut.motionAllowance.value * kMillimetresPerMetre, 0, 'f', 0);
        lines << line;
    }
    if (const auto lost = lostRobots(); !lost.empty())
        lines << QStringLiteral("%1 lost keep-out(s) stay until the robot is tracked again or you release them after "
                                "checking the table; elapsed time never releases them.")
                     .arg(lost.size());
    for (const auto& event : releases_)
        lines << QStringLiteral("Released robot %1: %2.")
                     .arg(event.robot.value())
                     .arg(QString::fromUtf8(keepOutReleaseName(event.reason)));
    return lines.join(QLatin1Char('\n'));
}

} // namespace micro_robot
