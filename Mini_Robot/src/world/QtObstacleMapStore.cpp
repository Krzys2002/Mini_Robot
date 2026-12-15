#include "world/QtObstacleMapStore.hpp"

#include <QCryptographicHash>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QSaveFile>

#include <exception>
#include <utility>

namespace micro_robot {

QtObstacleMapStore::QtObstacleMapStore(QString directory)
    : directory_(QDir(directory).absolutePath())
{
}

QString QtObstacleMapStore::path(std::string_view frameId) const
{
    const QByteArray key(frameId.data(), static_cast<qsizetype>(frameId.size()));
    return QDir(directory_).filePath(
        QString::fromLatin1(QCryptographicHash::hash(key, QCryptographicHash::Sha256).toHex()) + ".obstacles");
}

ObstacleMapLoadOutcome QtObstacleMapStore::load(std::string_view frameId, const WorkspaceBounds& bounds)
{
    const auto reject = [](std::string error) {
        return ObstacleMapLoadOutcome{ObstacleMapLoadState::Rejected, std::nullopt, std::move(error)};
    };
    if (frameId.empty()) return reject("Obstacle map frame identity is required.");
    const auto name = path(frameId);
    if (!QFileInfo::exists(name)) return {};
    QFile file{name};
    if (!file.open(QIODevice::ReadOnly)) return reject(file.errorString().toStdString());
    const auto bytes = file.read(static_cast<qint64>(MaximumObstacleMapBytes) + 1);
    if (file.error() != QFileDevice::NoError) return reject(file.errorString().toStdString());
    auto parsed = parseObstacleMap({bytes.constData(), static_cast<std::size_t>(bytes.size())});
    if (!parsed.map) return reject(std::move(parsed.error));
    if (parsed.map->frameId != frameId) return reject("Obstacle map belongs to another workspace frame.");
    if (!(parsed.map->bounds == bounds)) return reject("Obstacle map bounds differ from the workspace frame.");
    return {ObstacleMapLoadState::Loaded, std::move(parsed.map), {}};
}

std::string QtObstacleMapStore::save(const ObstacleMap& map)
{
    try {
        const auto text = serializeObstacleMap(map);
        if (!QDir{}.mkpath(directory_)) return "Cannot create obstacle map directory.";
        QSaveFile file{path(map.frameId)};
        file.setDirectWriteFallback(false);
        if (!file.open(QIODevice::WriteOnly)) return file.errorString().toStdString();
        if (file.write(text.data(), static_cast<qint64>(text.size())) != static_cast<qint64>(text.size()))
            return file.errorString().toStdString();
        if (!file.commit()) return file.errorString().toStdString();
        return {};
    } catch (const std::exception& error) {
        return error.what();
    }
}

} // namespace micro_robot
