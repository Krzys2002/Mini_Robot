#include "app/ObstacleEditorController.hpp"
#include "app/PlanningMapController.hpp"
#include "ui/ObstacleEditorPanel.hpp"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QImage>
#include <QLabel>
#include <QMouseEvent>
#include <QPushButton>
#include <QTest>
#include <gtest/gtest.h>

#include <map>
#include <memory>
#include <string>

namespace {
using namespace micro_robot;

const WorkspaceBounds kTable{Meters{1.2}, Meters{0.8}, {Meters{-0.6}, Meters{-0.4}}};
const WorkspaceBounds kOtherTable{Meters{1.0}, Meters{1.0}};

WorldPoint2D pt(double x, double y) { return {Meters{x}, Meters{y}}; }

// In-memory store shared with the test through a raw observer pointer.
class MemoryObstacleStore final : public IObstacleMapStore {
public:
    ObstacleMapLoadOutcome load(std::string_view frameId, const WorkspaceBounds& bounds) override
    {
        const auto found = maps.find(std::string{frameId});
        if (found == maps.end()) return {};
        if (!(found->second.bounds == bounds)) return {ObstacleMapLoadState::Rejected, std::nullopt, "bounds"};
        return {ObstacleMapLoadState::Loaded, found->second, {}};
    }
    std::string save(const ObstacleMap& map) override
    {
        if (!saveError.empty()) return saveError;
        maps.insert_or_assign(map.frameId, map);
        return {};
    }
    std::map<std::string, ObstacleMap> maps;
    std::string saveError;
};

struct ObstacleEditorFixture {
    WorldModel world;
    MemoryObstacleStore* store{};
    std::unique_ptr<ObstacleEditorController> editor;
    ObstacleEditorFixture()
    {
        auto owned = std::make_unique<MemoryObstacleStore>();
        store = owned.get();
        editor = std::make_unique<ObstacleEditorController>(world, std::move(owned));
    }
    ~ObstacleEditorFixture()
    {
        editor->shutdown();
        (void)QTest::qWaitFor([&] { return editor->isStopped(); });
    }
    void install(const std::string& frame, const WorkspaceBounds& bounds = kTable)
    {
        world.setWorkspaceFrame(bounds, frame);
        editor->syncWithWorld();
    }
    void drop()
    {
        world.setWorkspaceBounds(std::nullopt);
        editor->syncWithWorld();
    }
    void rectangle(WorldPoint2D a, WorldPoint2D b)
    {
        ASSERT_TRUE(editor->setTool(ObstacleTool::Rectangle));
        ASSERT_EQ(editor->click(a), ObstacleClickResult::PointAdded);
        ASSERT_EQ(editor->click(b), ObstacleClickResult::ObstacleAdded);
    }
    bool waitIdle() { return QTest::qWaitFor([&] { return !editor->busy(); }); }
};

TEST(ObstacleEditorControllerTest, DraftStartsWithTheFirstFrameAndEditsReachWorldModel)
{
    ObstacleEditorFixture f;
    EXPECT_FALSE(f.editor->draft());
    EXPECT_FALSE(f.editor->canEdit());
    EXPECT_FALSE(f.editor->setTool(ObstacleTool::Rectangle));
    f.install("frame-A");
    ASSERT_TRUE(f.editor->draft());
    EXPECT_TRUE(f.editor->draftActive());
    EXPECT_TRUE(f.editor->canEdit());
    f.rectangle(pt(0, 0), pt(0.2, 0.1));
    ASSERT_EQ(f.world.obstacleCount(), 1U);
    EXPECT_TRUE(f.world.obstacle(ObstacleId{1}));
    EXPECT_TRUE(f.editor->dirty());
    ASSERT_TRUE(f.editor->setTool(ObstacleTool::Select));
    ASSERT_EQ(f.editor->click(pt(0.1, 0.05)), ObstacleClickResult::Selected);
    EXPECT_TRUE(f.editor->removeSelected());
    EXPECT_EQ(f.world.obstacleCount(), 0U);
}

TEST(ObstacleEditorControllerTest, FrameLossKeepsTheDraftAndSameFrameReactivationRestoresIds)
{
    ObstacleEditorFixture f;
    f.install("frame-A");
    f.rectangle(pt(0, 0), pt(0.2, 0.1));
    f.rectangle(pt(-0.3, -0.3), pt(-0.1, -0.2));
    const auto before = f.editor->draft()->map();

    f.drop(); // Camera/optical invalidation clears the WorldModel frame and obstacles.
    EXPECT_EQ(f.world.obstacleCount(), 0U);
    ASSERT_TRUE(f.editor->draft());
    EXPECT_FALSE(f.editor->draftActive());
    // Offline editing of the kept draft remains possible (top-down world view).
    EXPECT_TRUE(f.editor->canEdit());
    f.rectangle(pt(0.3, 0.2), pt(0.4, 0.3));
    EXPECT_EQ(f.world.obstacleCount(), 0U);

    f.install("frame-A");
    ASSERT_EQ(f.world.obstacleCount(), 3U);
    for (const auto& [id, obstacle] : before.obstacles) {
        const auto restored = f.world.obstacle(id);
        ASSERT_TRUE(restored);
        EXPECT_TRUE(restored->polygon == obstacle.polygon);
    }
    EXPECT_TRUE(f.world.obstacle(ObstacleId{3}));
}

TEST(ObstacleEditorControllerTest, ADifferentFrameNeverReceivesTheDraftUntilExplicitDiscard)
{
    ObstacleEditorFixture f;
    f.install("frame-A");
    f.rectangle(pt(0, 0), pt(0.2, 0.1));
    f.install("frame-B");
    EXPECT_EQ(f.world.obstacleCount(), 0U);
    EXPECT_TRUE(f.editor->draftForOtherFrame());
    EXPECT_FALSE(f.editor->canEdit());
    EXPECT_FALSE(f.editor->canLoad());
    EXPECT_FALSE(f.editor->setTool(ObstacleTool::Rectangle));
    EXPECT_EQ(f.editor->draft()->map().frameId, "frame-A");
    // Same frame ID with other bounds is a different key too.
    f.install("frame-A", kOtherTable);
    EXPECT_TRUE(f.editor->draftForOtherFrame());
    EXPECT_EQ(f.world.obstacleCount(), 0U);

    f.install("frame-B");
    ASSERT_TRUE(f.editor->discardDraft());
    EXPECT_EQ(f.editor->draft()->map().frameId, "frame-B");
    EXPECT_TRUE(f.editor->draft()->map().obstacles.empty());
    EXPECT_TRUE(f.editor->canEdit());
}

TEST(ObstacleEditorControllerTest, UnfinishedShapeSurvivesAnotherFrameAndReturnsWithItsFrame)
{
    ObstacleEditorFixture f;
    f.install("frame-A");
    ASSERT_TRUE(f.editor->setTool(ObstacleTool::Rectangle));
    ASSERT_EQ(f.editor->click(pt(0, 0)), ObstacleClickResult::PointAdded);

    f.install("frame-B");
    // Kept, but owns no clicks in frame B and cannot be edited there.
    EXPECT_EQ(f.editor->tool(), ObstacleTool::None);
    EXPECT_EQ(f.editor->click(pt(0.1, 0.1)), ObstacleClickResult::Ignored);
    EXPECT_EQ(f.editor->draft()->pendingPoints().size(), 1U);
    // Path editing in frame B does not reach the kept shape either.
    f.editor->setInteractionBlocked(true);
    f.editor->setInteractionBlocked(false);

    f.install("frame-A");
    EXPECT_EQ(f.editor->tool(), ObstacleTool::Rectangle);
    ASSERT_EQ(f.editor->draft()->pendingPoints().size(), 1U);
    EXPECT_EQ(f.editor->click(pt(0.2, 0.1)), ObstacleClickResult::ObstacleAdded);
    EXPECT_EQ(f.world.obstacleCount(), 1U);

    // The same holds for polygon vertices, and across a save while away.
    ASSERT_TRUE(f.editor->setTool(ObstacleTool::Polygon));
    ASSERT_EQ(f.editor->click(pt(0.3, 0)), ObstacleClickResult::PointAdded);
    ASSERT_EQ(f.editor->click(pt(0.4, 0)), ObstacleClickResult::PointAdded);
    f.install("frame-B");
    ASSERT_TRUE(f.editor->save());
    ASSERT_TRUE(f.waitIdle());
    f.install("frame-A");
    EXPECT_EQ(f.editor->tool(), ObstacleTool::Polygon);
    ASSERT_EQ(f.editor->click(pt(0.35, 0.1)), ObstacleClickResult::PointAdded);
    EXPECT_EQ(f.editor->finishPolygon(), ObstacleClickResult::ObstacleAdded);
    EXPECT_EQ(f.world.obstacleCount(), 2U);
}

TEST(ObstacleEditorControllerTest, DiscardNeverReissuesIdsAlreadyUsedInTheModel)
{
    ObstacleEditorFixture f;
    f.install("frame-A");
    f.rectangle(pt(0, 0), pt(0.2, 0.1));
    f.rectangle(pt(0.3, 0), pt(0.4, 0.1));
    ASSERT_TRUE(f.editor->discardDraft());
    EXPECT_EQ(f.world.obstacleCount(), 0U);
    f.rectangle(pt(0, 0), pt(0.2, 0.1));
    EXPECT_FALSE(f.world.obstacle(ObstacleId{1}));
    EXPECT_TRUE(f.world.obstacle(ObstacleId{3}));
    // Across a frame change followed by an explicit discard.
    f.install("frame-B");
    ASSERT_TRUE(f.editor->discardDraft());
    f.rectangle(pt(0, 0), pt(0.2, 0.1));
    EXPECT_EQ(f.world.obstacleCount(), 1U);
    EXPECT_TRUE(f.world.obstacle(ObstacleId{4}));
}

TEST(ObstacleEditorControllerTest, BlockingInteractionTurnsTheToolOffAndRefusesEdits)
{
    ObstacleEditorFixture f;
    f.install("frame-A");
    ASSERT_TRUE(f.editor->setTool(ObstacleTool::Polygon));
    ASSERT_EQ(f.editor->click(pt(0, 0)), ObstacleClickResult::PointAdded);
    f.editor->setInteractionBlocked(true);
    EXPECT_EQ(f.editor->tool(), ObstacleTool::None);
    EXPECT_TRUE(f.editor->draft()->pendingPoints().empty());
    EXPECT_FALSE(f.editor->setTool(ObstacleTool::Rectangle));
    EXPECT_EQ(f.editor->click(pt(0, 0)), ObstacleClickResult::Ignored);
    // Turning the tool off is always allowed.
    EXPECT_TRUE(f.editor->setTool(ObstacleTool::None));
    f.editor->setInteractionBlocked(false);
    EXPECT_TRUE(f.editor->setTool(ObstacleTool::Rectangle));
}

TEST(ObstacleEditorControllerTest, ExplicitSaveAndLoadRoundTripThroughTheStore)
{
    ObstacleEditorFixture f;
    f.install("frame-A");
    f.rectangle(pt(0, 0), pt(0.2, 0.1));
    f.rectangle(pt(0.3, 0), pt(0.4, 0.1));
    ASSERT_TRUE(f.editor->save());
    EXPECT_TRUE(f.editor->busy());
    EXPECT_FALSE(f.editor->canEdit()); // No edits while a save is in flight.
    ASSERT_TRUE(f.waitIdle());
    EXPECT_FALSE(f.editor->dirty());
    ASSERT_TRUE(f.store->maps.contains("frame-A"));
    EXPECT_EQ(f.store->maps.at("frame-A").obstacles.size(), 2U);

    // Further edits, then Load restores the saved map but never moves the allocator back.
    ASSERT_TRUE(f.editor->setTool(ObstacleTool::Select));
    ASSERT_EQ(f.editor->click(pt(0.1, 0.05)), ObstacleClickResult::Selected);
    ASSERT_TRUE(f.editor->removeSelected());
    f.rectangle(pt(-0.3, -0.3), pt(-0.2, -0.2));
    EXPECT_EQ(f.editor->draft()->map().nextObstacleId, 4U);
    ASSERT_TRUE(f.editor->load());
    ASSERT_TRUE(f.waitIdle());
    EXPECT_EQ(f.editor->draft()->map().obstacles.size(), 2U);
    EXPECT_TRUE(f.editor->draft()->map().obstacles.contains(ObstacleId{1}));
    EXPECT_FALSE(f.editor->draft()->map().obstacles.contains(ObstacleId{3}));
    EXPECT_EQ(f.editor->draft()->map().nextObstacleId, 4U);
    EXPECT_EQ(f.world.obstacleCount(), 2U);
    EXPECT_FALSE(f.editor->dirty());
}

TEST(ObstacleEditorControllerTest, MissingMapAndFailedSaveKeepTheDraft)
{
    ObstacleEditorFixture f;
    f.install("frame-A");
    f.rectangle(pt(0, 0), pt(0.2, 0.1));
    ASSERT_TRUE(f.editor->load());
    ASSERT_TRUE(f.waitIdle());
    EXPECT_EQ(f.editor->draft()->map().obstacles.size(), 1U);
    EXPECT_NE(f.editor->status().indexOf(QStringLiteral("No saved")), -1);
    f.store->saveError = "disk full";
    ASSERT_TRUE(f.editor->save());
    ASSERT_TRUE(f.waitIdle());
    EXPECT_TRUE(f.editor->dirty());
    EXPECT_NE(f.editor->status().indexOf(QStringLiteral("disk full")), -1);
}

TEST(ObstacleEditorControllerTest, LoadForAnotherBoundsIsRejectedWithoutChangingTheDraft)
{
    ObstacleEditorFixture f;
    ObstacleMap saved{"frame-A", kOtherTable, 2, {}};
    auto polygon = ObstaclePolygon::validate({pt(0.1, 0.1), pt(0.2, 0.1), pt(0.1, 0.2)}, kOtherTable);
    saved.obstacles.emplace(ObstacleId{1}, Obstacle{ObstacleId{1}, *polygon.polygon});
    f.store->maps.emplace("frame-A", saved);
    f.install("frame-A");
    ASSERT_TRUE(f.editor->load());
    ASSERT_TRUE(f.waitIdle());
    EXPECT_TRUE(f.editor->draft()->map().obstacles.empty());
    EXPECT_EQ(f.world.obstacleCount(), 0U);
    EXPECT_NE(f.editor->status().indexOf(QStringLiteral("failed")), -1);
}

void clickAt(QWidget* widget, QPointF position)
{
    QMouseEvent press(QEvent::MouseButtonPress, position, widget->mapToGlobal(position), Qt::LeftButton,
                      Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(widget, &press);
}

TEST(ObstacleEditorPanelTest, WorldViewClicksSurviveResizeAndIgnoreLetterboxMargins)
{
    ObstacleEditorFixture f;
    f.install("frame-A");
    ObstacleEditorPanel panel{*f.editor};
    panel.show();
    auto* view = panel.worldView();
    auto* rectangle = panel.findChild<QPushButton*>("obstacleRectangle");
    ASSERT_TRUE(view && rectangle);
    rectangle->click();
    ASSERT_EQ(f.editor->tool(), ObstacleTool::Rectangle);
    const auto a = pt(-0.25, -0.15), b = pt(0.35, 0.2);
    bool first = true;
    for (const QSize size : {QSize{500, 700}, QSize{1100, 400}}) {
        panel.resize(size);
        QApplication::processEvents();
        const auto area = view->workspaceRect();
        ASSERT_FALSE(area.isEmpty());
        ASSERT_TRUE(area.left() > 1.0 || area.top() > 1.0);
        // A letterbox click is ignored outright.
        const QPointF margin = area.left() > 1.0 ? QPointF{area.left() / 2, area.center().y()}
                                                 : QPointF{area.center().x(), area.top() / 2};
        clickAt(view, margin);
        EXPECT_EQ(f.editor->draft()->pendingPoints().size(), first ? 0U : 1U);
        const auto click = view->worldToView(first ? a : b);
        ASSERT_TRUE(click);
        clickAt(view, *click);
        first = false;
    }
    ASSERT_EQ(f.world.obstacleCount(), 1U);
    const auto stored = f.world.obstacle(ObstacleId{1});
    ASSERT_TRUE(stored);
    const auto& vertices = stored->polygon.vertices();
    EXPECT_NEAR(vertices[0].x.value, a.x.value, 1e-12);
    EXPECT_NEAR(vertices[0].y.value, a.y.value, 1e-12);
    EXPECT_NEAR(vertices[2].x.value, b.x.value, 1e-12);
    EXPECT_NEAR(vertices[2].y.value, b.y.value, 1e-12);
}

TEST(ObstacleEditorPanelTest, RecreatedPanelShowsTheSameDraftAndToolState)
{
    ObstacleEditorFixture f;
    f.install("frame-A");
    {
        ObstacleEditorPanel panel{*f.editor};
        panel.findChild<QPushButton*>("obstaclePolygon")->click();
        ASSERT_EQ(f.editor->click(pt(0, 0)), ObstacleClickResult::PointAdded);
        ASSERT_EQ(f.editor->click(pt(0.1, 0)), ObstacleClickResult::PointAdded);
    }
    ObstacleEditorPanel panel{*f.editor};
    auto* finish = panel.findChild<QPushButton*>("obstacleFinishPolygon");
    auto* status = panel.findChild<QLabel*>("obstacleStatus");
    ASSERT_TRUE(finish && status);
    EXPECT_EQ(f.editor->tool(), ObstacleTool::Polygon);
    EXPECT_EQ(f.editor->draft()->pendingPoints().size(), 2U);
    EXPECT_FALSE(finish->isEnabled());
    ASSERT_EQ(f.editor->click(pt(0.05, 0.1)), ObstacleClickResult::PointAdded);
    EXPECT_TRUE(finish->isEnabled());
    finish->click();
    EXPECT_EQ(f.world.obstacleCount(), 1U);
    EXPECT_NE(status->text().indexOf(QStringLiteral("frame-A")), -1);
}

TEST(ObstacleEditorPanelTest, RedrawSelectedRequiresASelectionAndKeepsTheId)
{
    ObstacleEditorFixture f;
    f.install("frame-A");
    f.rectangle(pt(0, 0), pt(0.2, 0.1));
    ObstacleEditorPanel panel{*f.editor};
    auto* redraw = panel.findChild<QCheckBox*>("obstacleRedrawSelected");
    auto* rectangle = panel.findChild<QPushButton*>("obstacleRectangle");
    auto* remove = panel.findChild<QPushButton*>("obstacleDelete");
    ASSERT_TRUE(redraw && rectangle && remove);
    EXPECT_TRUE(redraw->isEnabled()); // The new obstacle is selected.
    redraw->setChecked(true);
    rectangle->click();
    EXPECT_EQ(f.editor->draft()->replacing(), ObstacleId{1});
    ASSERT_EQ(f.editor->click(pt(-0.2, -0.2)), ObstacleClickResult::PointAdded);
    ASSERT_EQ(f.editor->click(pt(-0.1, -0.1)), ObstacleClickResult::ObstacleChanged);
    EXPECT_EQ(f.world.obstacleCount(), 1U);
    EXPECT_DOUBLE_EQ(f.world.obstacle(ObstacleId{1})->polygon.vertices()[0].x.value, -0.2);
    remove->click();
    EXPECT_EQ(f.world.obstacleCount(), 0U);
    EXPECT_FALSE(redraw->isEnabled());
}

TEST(ObstacleEditorControllerTest, OccupancyPreviewRasterizesTheDraftWithoutUnknownCells)
{
    const GridSpec centimetre{Meters{0.01}, GridConnectivity::Eight};
    ObstacleEditorFixture f;
    f.install("frame-A");
    EXPECT_FALSE(f.editor->occupancyPreview());
    f.editor->setOccupancyPreview(centimetre);
    ASSERT_TRUE(f.editor->occupancyPreview());
    EXPECT_EQ(f.editor->occupancyPreview()->occupiedCells(), 0U); // 1.2 m x 0.8 m is 120 x 80 whole cells.

    const auto revision = f.editor->changeRevision();
    f.rectangle(pt(0, 0), pt(0.2, 0.1));
    EXPECT_GT(f.editor->changeRevision(), revision);
    const auto& preview = f.editor->occupancyPreview();
    ASSERT_TRUE(preview);
    EXPECT_EQ(preview->frameId(), "frame-A");
    EXPECT_GT(preview->manualCells(), 0U);
    EXPECT_EQ(preview->unknownCells(), 0U);
    EXPECT_EQ(preview->classAt(pt(0.1, 0.05)), CellClass::Occupied);
    EXPECT_EQ(preview->classAt(pt(-0.4, -0.3)), CellClass::Free);
    EXPECT_NE(f.editor->occupancyPreviewSummary().indexOf(QStringLiteral("unknown 0")), -1);

    // The active draft is what WorldModel holds, so both rasterize identically.
    const auto fromWorld = OccupancyMap::build(f.world.snapshot().obstacles, centimetre);
    ASSERT_TRUE(fromWorld);
    EXPECT_EQ(fromWorld.map->provenance().values(), preview->provenance().values());

    // Frame loss keeps the draft and therefore its preview.
    const auto cells = preview->manualCells();
    f.drop();
    ASSERT_TRUE(f.editor->occupancyPreview());
    EXPECT_EQ(f.editor->occupancyPreview()->manualCells(), cells);

    f.editor->setOccupancyPreview(GridSpec{Meters{kDefaultGridCellSizeMeters}, GridConnectivity::Eight});
    ASSERT_TRUE(f.editor->occupancyPreview());
    EXPECT_DOUBLE_EQ(f.editor->occupancyPreview()->layout().cellSize().value, kDefaultGridCellSizeMeters);

    // 1 mm cells would exceed kMaxGridCells on this table.
    f.editor->setOccupancyPreview(GridSpec{Meters{0.001}, GridConnectivity::Eight});
    EXPECT_FALSE(f.editor->occupancyPreview());
    EXPECT_NE(f.editor->occupancyPreviewSummary().indexOf(QStringLiteral("more than")), -1);

    f.editor->setOccupancyPreview(std::nullopt);
    EXPECT_FALSE(f.editor->occupancyPreview());
}

TEST(ObstacleEditorControllerTest, OccupancyPreviewMarksPartialBoundaryCells)
{
    ObstacleEditorFixture f;
    // 1.203 m is 120.3 cm: a partial last column; 0.8 m is whole rows.
    f.install("frame-U", WorkspaceBounds{Meters{1.203}, Meters{0.8}, {Meters{-0.6}, Meters{-0.4}}});
    f.editor->setOccupancyPreview(GridSpec{Meters{0.01}, GridConnectivity::Eight});
    const auto& preview = f.editor->occupancyPreview();
    ASSERT_TRUE(preview);
    EXPECT_EQ(preview->layout().columns(), 121U);
    EXPECT_EQ(preview->boundaryCells(), preview->layout().rows());
    EXPECT_EQ(preview->occupiedCells(), preview->layout().rows());
    EXPECT_EQ(preview->classAt(pt(0.603, 0.0)), CellClass::Occupied);
}

TEST(ObstacleEditorPanelTest, OccupancyGridSelectorDrawsTheDebugLayerAndSurvivesRecreation)
{
    ObstacleEditorFixture f;
    f.install("frame-A");
    f.rectangle(pt(0, 0), pt(0.2, 0.1));
    ObstacleEditorPanel panel{*f.editor};
    panel.resize(800, 600);
    auto* grid = panel.findChild<QComboBox*>("obstacleOccupancyGrid");
    auto* summary = panel.findChild<QLabel*>("obstacleOccupancySummary");
    ASSERT_TRUE(grid && summary);
    EXPECT_EQ(grid->currentIndex(), 0);
    EXPECT_FALSE(f.editor->occupancyPreview());
    auto* view = panel.worldView();
    const auto pixelAt = [&](const QImage& image, WorldPoint2D point) {
        const auto mapped = view->worldToView(point);
        EXPECT_TRUE(mapped);
        return image.pixelColor((*mapped * image.devicePixelRatio()).toPoint());
    };
    const QImage before = view->grab().toImage();

    grid->setCurrentIndex(1);
    ASSERT_TRUE(f.editor->occupancyPreview());
    EXPECT_DOUBLE_EQ(f.editor->occupancyPreviewSpec()->cellSize.value, kDefaultGridCellSizeMeters);
    EXPECT_NE(summary->text().indexOf(QStringLiteral("unknown 0")), -1);
    const QImage after = view->grab().toImage();
    // Occupied cells are tinted under the obstacle; free space is unchanged. The
    // sample avoids the obstacle ID drawn at the rectangle centre (0.1, 0.05).
    EXPECT_NE(pixelAt(before, pt(0.0375, 0.0225)), pixelAt(after, pt(0.0375, 0.0225)));
    EXPECT_EQ(pixelAt(before, pt(-0.4, -0.3)), pixelAt(after, pt(-0.4, -0.3)));

    {
        ObstacleEditorPanel recreated{*f.editor};
        EXPECT_EQ(recreated.findChild<QComboBox*>("obstacleOccupancyGrid")->currentIndex(), 1);
    }
    grid->setCurrentIndex(0);
    EXPECT_FALSE(f.editor->occupancyPreview());
    EXPECT_NE(summary->text().indexOf(QStringLiteral("off")), -1);
}

TEST(ObstacleEditorPanelTest, PlanningMapLayerDrawsThePublishedBlockedAndInflatedCells)
{
    ObstacleEditorFixture f;
    f.install("frame-A");
    // 20 mm radius + 5 mm margin: cells within 25 mm of the obstacle are inflated.
    PlanningMapController maps{GridSpec{Meters{kDefaultGridCellSizeMeters}, GridConnectivity::Eight},
                               RobotFootprint{Meters{0.020}, Meters{0.005}}};
    QObject::connect(f.editor.get(), &ObstacleEditorController::changed, &maps,
                     [&] { maps.update(f.world.obstacles()); });
    maps.update(f.world.obstacles());
    const auto settled = [&] { return QTest::qWaitFor([&] { return !maps.busy() && !maps.pending(); }, 5000); };
    f.rectangle(pt(0, 0), pt(0.2, 0.1));
    ASSERT_TRUE(settled());
    ASSERT_TRUE(maps.current());

    ObstacleEditorPanel panel{*f.editor};
    panel.resize(800, 600);
    auto* layer = panel.findChild<QCheckBox*>("obstaclePlanningMapLayer");
    auto* summary = panel.findChild<QLabel*>("obstaclePlanningMapSummary");
    ASSERT_TRUE(layer && summary);
    EXPECT_FALSE(layer->isEnabled()); // Nothing to show until maps are bound.
    panel.bindPlanningMaps(maps);
    EXPECT_TRUE(layer->isEnabled());
    EXPECT_FALSE(layer->isChecked());
    EXPECT_EQ(summary->text(), maps.status());

    auto* view = panel.worldView();
    const auto pixelAt = [&](const QImage& image, WorldPoint2D point) {
        const auto mapped = view->worldToView(point);
        EXPECT_TRUE(mapped);
        return image.pixelColor((*mapped * image.devicePixelRatio()).toPoint());
    };
    // The obstacle ID is drawn at the rectangle centre (0.1, 0.05), so the
    // blocked sample sits mid-cell in the interior, clear of the label and the
    // outline stroke, and measures only the map tint whatever the font.
    const WorldPoint2D inside = pt(0.0375, 0.0225), margin = pt(0.212, 0.05), far = pt(-0.4, -0.3);
    const QImage before = view->grab().toImage();
    EXPECT_EQ(pixelAt(before, margin), pixelAt(before, far));

    layer->setChecked(true);
    EXPECT_TRUE(view->showsPlanningMap());
    QImage after = view->grab().toImage();
    // Blocked cells and the inflation margin are tinted differently; free
    // space beyond the footprint is unchanged.
    EXPECT_NE(pixelAt(after, inside), pixelAt(before, inside));
    EXPECT_NE(pixelAt(after, margin), pixelAt(after, far));
    EXPECT_NE(pixelAt(after, margin), pixelAt(after, inside));
    EXPECT_EQ(pixelAt(after, far), pixelAt(before, far));

    // An edit makes the published map stale; the layer follows the rebuild.
    // Its ID is drawn at the centre (-0.5, -0.32); sample the interior away from it.
    f.rectangle(pt(-0.55, -0.36), pt(-0.45, -0.28));
    EXPECT_FALSE(view->showsPlanningMap());
    ASSERT_TRUE(settled());
    EXPECT_TRUE(view->showsPlanningMap());
    after = view->grab().toImage();
    // Compare with the same draft drawn without the layer, so the obstacle's
    // own fill cannot pass for the rebuilt map's blocked tint.
    layer->setChecked(false);
    const QImage draftOnly = view->grab().toImage();
    layer->setChecked(true);
    const WorldPoint2D added = pt(-0.5325, -0.3425);
    EXPECT_NE(pixelAt(after, added), pixelAt(draftOnly, added));
    EXPECT_NE(summary->text().indexOf(QStringLiteral("inflated for radius 20 mm + margin 5 mm")), -1)
        << summary->text().toStdString();

    // Losing the frame drops the map; the offline draft is drawn without it.
    f.drop();
    ASSERT_TRUE(settled());
    EXPECT_FALSE(maps.current());
    EXPECT_FALSE(view->showsPlanningMap());
    EXPECT_NE(summary->text().indexOf(QStringLiteral("no workspace frame")), -1);
    after = view->grab().toImage();
    EXPECT_EQ(pixelAt(after, margin), pixelAt(after, far));

    // Another frame's map is never drawn over this draft.
    f.install("frame-B", kOtherTable);
    ASSERT_TRUE(settled());
    ASSERT_TRUE(maps.current());
    EXPECT_FALSE(view->showsPlanningMap());
    EXPECT_NE(summary->text().indexOf(QStringLiteral("Not drawn")), -1);

    maps.shutdown();
    EXPECT_TRUE(QTest::qWaitFor([&] { return maps.isStopped(); }, 5000));
}

} // namespace
