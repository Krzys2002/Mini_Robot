#include "world/QtObstacleMapStore.hpp"

#include <QDir>
#include <QFile>
#include <QTemporaryDir>
#include <gtest/gtest.h>

namespace {
using namespace micro_robot;

const WorkspaceBounds kBounds{Meters{1.0}, Meters{0.6}, {Meters{-0.25}, Meters{-0.3}}};

ObstacleMap sampleMap(std::string frameId = "../frame żółć \"quoted\"")
{
    ObstacleMap map{std::move(frameId), kBounds, 4, {}};
    auto polygon = ObstaclePolygon::validate({{Meters{-0.25}, Meters{-0.3}}, {Meters{0.1}, Meters{-0.3}},
                                              {Meters{1.0 / 3.0}, Meters{0.1}}}, kBounds);
    map.obstacles.emplace(ObstacleId{3}, Obstacle{ObstacleId{3}, std::move(*polygon.polygon)});
    return map;
}

QString onlyObstacleFile(const QTemporaryDir& directory)
{
    const auto files = QDir(directory.path()).entryList({"*.obstacles"}, QDir::Files);
    EXPECT_EQ(files.size(), 1);
    return files.isEmpty() ? QString{} : directory.filePath(files.front());
}

TEST(QtObstacleMapStoreTest, SurvivesRecreationAndKeysFilesByFrame)
{
    QTemporaryDir directory;
    ASSERT_TRUE(directory.isValid());
    const auto map = sampleMap();
    { QtObstacleMapStore writer{directory.path()}; ASSERT_EQ(writer.save(map), ""); }
    QtObstacleMapStore reader{directory.path()};
    const auto loaded = reader.load(map.frameId, kBounds);
    ASSERT_EQ(loaded.state, ObstacleMapLoadState::Loaded) << loaded.error;
    ASSERT_TRUE(loaded.map);
    EXPECT_EQ(loaded.map->frameId, map.frameId);
    EXPECT_EQ(loaded.map->nextObstacleId, 4U);
    ASSERT_EQ(loaded.map->obstacles.size(), 1U);
    EXPECT_TRUE(loaded.map->obstacles.at(ObstacleId{3}).polygon == map.obstacles.at(ObstacleId{3}).polygon);
    // The frame ID never becomes a path component.
    EXPECT_TRUE(onlyObstacleFile(directory).startsWith(directory.path()));
    EXPECT_EQ(reader.load("another-frame", kBounds).state, ObstacleMapLoadState::Missing);
    EXPECT_EQ(reader.load("", kBounds).state, ObstacleMapLoadState::Rejected);
}

TEST(QtObstacleMapStoreTest, SameFrameWithDifferentBoundsIsRejected)
{
    QTemporaryDir directory;
    QtObstacleMapStore store{directory.path()};
    const auto map = sampleMap();
    ASSERT_EQ(store.save(map), "");
    const auto other = store.load(map.frameId, WorkspaceBounds{Meters{1.0}, Meters{0.6}});
    EXPECT_EQ(other.state, ObstacleMapLoadState::Rejected);
    EXPECT_FALSE(other.map);
    EXPECT_FALSE(other.error.empty());
}

TEST(QtObstacleMapStoreTest, FailedSavePreservesThePreviousFile)
{
    QTemporaryDir directory;
    QtObstacleMapStore store{directory.path()};
    const auto map = sampleMap();
    ASSERT_EQ(store.save(map), "");
    auto invalid = map;
    invalid.nextObstacleId = 1;
    EXPECT_FALSE(store.save(invalid).empty());
    const auto loaded = store.load(map.frameId, kBounds);
    ASSERT_TRUE(loaded.map) << loaded.error;
    EXPECT_EQ(loaded.map->nextObstacleId, 4U);
}

TEST(QtObstacleMapStoreTest, CorruptOversizedAndUnwritableFilesAreExplicitFailures)
{
    QTemporaryDir directory;
    QtObstacleMapStore store{directory.path()};
    const auto map = sampleMap();
    ASSERT_EQ(store.save(map), "");
    const auto name = onlyObstacleFile(directory);
    {
        QFile file{name};
        ASSERT_TRUE(file.open(QIODevice::WriteOnly));
        file.write("micro_robot_obstacles 1\nframe \"truncated");
    }
    EXPECT_EQ(store.load(map.frameId, kBounds).state, ObstacleMapLoadState::Rejected);
    {
        QFile file{name};
        ASSERT_TRUE(file.open(QIODevice::WriteOnly));
        file.write(QByteArray(static_cast<qsizetype>(MaximumObstacleMapBytes + 1), ' '));
    }
    EXPECT_EQ(store.load(map.frameId, kBounds).state, ObstacleMapLoadState::Rejected);
    QtObstacleMapStore unwritable{name + "/nested"};
    EXPECT_FALSE(unwritable.save(map).empty());
}

} // namespace
