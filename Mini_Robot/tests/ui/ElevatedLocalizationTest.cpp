#include "../calibration/ElevatedFixtures.hpp"
#include "../calibration/ReferenceFixtures.hpp"
#include "../calibration/CaptureFixtures.hpp"
#include "app/CalibrationController.hpp"
#include "app/WorkspaceCalibrationController.hpp"
#include "app/VisionController.hpp"
#include "app/VisionTracking.hpp"
#include "calibration/OpenCvExtrinsicsSolver.hpp"
#include "calibration/QtWorkspaceProfileStore.hpp"
#include "calibration/QtCalibrationProfileStore.hpp"
#include "ui/ElevatedLocalizationDialog.hpp"
#include "ui/CalibrationFlow.hpp"
#include "ui/WorkspaceCalibrationDialog.hpp"
#include "ui/WorkspaceReferenceModel.hpp"
#include "ui/RobotMountEditor.hpp"
#include "ui/SurveyPointEditor.hpp"
#include "ui/CalibrationForm.hpp"
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QLabel>
#include <QFile>
#include <QDir>
#include <QLineEdit>
#include <QMessageBox>
#include <QTableWidget>
#include <QPushButton>
#include <QTemporaryDir>
#include <QTabWidget>
#include <QTest>
#include <QTimer>
#include <QTreeView>
#include <algorithm>
#include <atomic>
#include <future>
#include <numbers>
#include <gtest/gtest.h>
using namespace micro_robot;
using namespace micro_robot::test;
namespace {
void fillRobotGeometry(ElevatedLocalizationDialog& dialog)
{
    const std::pair<const char*, const char*> fields[]{
        {"robotMountId", "0"}, {"robotMountLength", "120"}, {"robotMountWidth", "80"},
        {"robotMountTagHeight", "50"}, {"robotMountTagX", "55"}, {"robotMountTagY", "30"},
        {"robotMountTagAngle", "90"}, {"robotMountRevision", "corner-measurement"},
        {"robotMountMethod", "Callipers and square"}
    };
    for (const auto& [name, value] : fields) {
        auto* field = dialog.findChild<QLineEdit*>(name);
        ASSERT_NE(field, nullptr);
        field->setText(QString::fromLatin1(value));
        QMetaObject::invokeMethod(field, "editingFinished");
    }
}
void enterSurveyPoint(QWidget& editor, const ExtrinsicReference& point)
{
    editor.findChild<QComboBox*>("surveyPointRole")->setCurrentIndex(point.check ? 1 : 0);
    CalibrationForm::setValue(editor.findChild<QLineEdit*>("surveyPointU"), point.image.u);
    CalibrationForm::setValue(editor.findChild<QLineEdit*>("surveyPointV"), point.image.v);
    CalibrationForm::setValue(editor.findChild<QLineEdit*>("surveyPointX"), point.world.x.value);
    CalibrationForm::setValue(editor.findChild<QLineEdit*>("surveyPointY"), point.world.y.value);
    auto* z = editor.findChild<QLineEdit*>("surveyPointZ");
    if (point.heightMeters) CalibrationForm::setValue(z, *point.heightMeters);
    else z->clear();
}
class NoopHomography final:public IWorkspaceHomographySolver {
    WorkspaceHomographyOutcome solve(const WorkspaceHomographyInput&) override { return {{},"unused"}; }
};
class NoopUndistorter final:public ICalibrationUndistorter {
    UndistortedPreviewOutcome undistort(const Frame& frame,const IntrinsicCalibration&) override { return {std::make_shared<Frame>(frame),{}}; }
};
class NoopDetector final : public ICalibrationDetector {
    CalibrationDetection detect(const Frame&, const CalibrationTarget&) override { return {}; }
};
class NoopIntrinsicSolver final : public IIntrinsicCalibrationSolver {
    IntrinsicCalibrationOutcome solve(const IntrinsicCalibrationInput&, const IntrinsicCalibrationConfig&) override { return {}; }
};

WorkspaceAcquisitionRecord measuredBoardRecord(WorkspaceCalibrationProfile profile, bool fitCapturesOnly = false)
{
    profile.localization.reset();
    profile.references.reset();
    profile.acquisitionId = "measured-board-record";
    WorkspaceAcquisitionRecord record{profile.acquisitionId, profile, {}, {}};
    std::uint64_t nextId = 1;
    const auto corners = workspaceCorners(profile.bounds);
    for (const auto world : corners)
        record.references.push_back({nextId++, {*unprojectWorkspacePoint(*profile.homography, world), world}, false, true, {}});
    WorkspaceBoundary boundary;
    for (std::size_t index = 0; index < boundary.size(); ++index) boundary[index] = record.references[index].point.image;
    record.profile.boundary = boundary;

    std::vector<std::pair<WorldPoint2D, bool>> placements{
        {{Meters{-.4}, Meters{-.15}}, false}, {{Meters{.05}, Meters{.06}}, true}};
    if (fitCapturesOnly) {
        placements = {
            {{Meters{-.48}, Meters{-.21}}, false}, {{Meters{-.24}, Meters{-.19}}, false},
            {{Meters{0}, Meters{-.17}}, false}, {{Meters{-.42}, Meters{.03}}, false},
            {{Meters{.16}, Meters{.05}}, false}};
    }
    for (const auto& [anchor, check] : placements) {
        WorkspaceBoardPlacement placement;
        placement.id = record.placements.size() + 1;
        placement.frameSequence = placement.id;
        placement.anchor = anchor;
        placement.columnAngle = Radians{0};
        placement.rowDirection = 1;
        placement.surfaceElevationMeters = .005;
        placement.elevationMethod = "Height gauge";
        for (const auto corner : calibrationObjectPoints(placement.target)) {
            const WorldPoint2D world{Meters{placement.anchor.x.value + corner.x}, Meters{placement.anchor.y.value + corner.y}};
            placement.detected.push_back(*unprojectWorkspacePoint(*profile.homography, world));
            placement.included.push_back(true);
            placement.reviewRejections.push_back(WorkspaceReferenceRejection::None);
        }
        const auto generated = generateWorkspaceBoard(placement, profile.bounds);
        for (std::size_t index = 0; index < generated.points.size(); ++index)
            record.references.push_back({nextId++, generated.points[index], check, false, WorkspaceBoardSource{placement.id, index}});
        record.placements.push_back(std::move(placement));
    }
    return record;
}
class MemoryWorkspace final:public IWorkspaceProfileStore {
public:
    WorkspaceCalibrationProfile stored=elevatedProfile();
    std::shared_ptr<WorkspaceAcquisitionRecord> acquisition;
    WorkspaceProfileLoadOutcome load(std::string_view,const IntrinsicCalibration&) override { return {ProfileLoadState::Loaded,stored,{},acquisition}; }
    std::string save(const WorkspaceCalibrationProfile& p) override { stored=p; return {}; }
};
class GatedExtrinsics final:public IExtrinsicsSolver {
public:
    std::shared_future<void> gate;
    std::atomic<int> calls{};
    std::atomic<bool> offGui{};
    ExtrinsicSolveOutcome solve(const WorkspaceCalibrationProfile& p,const ExtrinsicSolveInput& input) override {
        ++calls; offGui=QThread::currentThread()!=QApplication::instance()->thread();
        if (gate.valid()) gate.wait();
        auto e=*elevatedProfile().localization;
        e.tabletopBinding=tabletopProfileBinding(p); e.survey=input.survey; e.mounts=input.mounts; e.revision=input.revision;
        return {e,{}};
    }
    CameraPositionOutcome estimateCameraPosition(const WorkspaceCalibrationProfile& profile, ExtrinsicSurvey survey) override {
        offGui = QThread::currentThread() != QApplication::instance()->thread();
        return OpenCvExtrinsicsSolver{}.estimateCameraPosition(profile, std::move(survey));
    }
};
struct LocalFixture {
    Logger log;
    MemoryWorkspace* store{}; GatedExtrinsics* solver{};
    std::promise<void> release; bool released{};
    WorkspaceCalibrationController controller{std::make_unique<NoopHomography>(),std::make_unique<NoopUndistorter>(),makeStore(),log.channel("localization")};
    std::unique_ptr<MemoryWorkspace> makeStore() { auto s=std::make_unique<MemoryWorkspace>(); store=s.get(); s->stored.localization.reset(); return s; }
    LocalFixture() {
        controller.setInput(store->stored.intrinsics,true);
        controller.configure("elevated-table",1,.5,.5,.25);
        controller.load();
        EXPECT_TRUE(QTest::qWaitFor([&] { return !controller.busy(); }));
        EXPECT_TRUE(controller.draftProfile());
        auto s=std::make_unique<GatedExtrinsics>(); solver=s.get(); controller.setExtrinsicsSolver(std::move(s));
    }
    ExtrinsicSolveInput input(std::string rev="new-r2") { const auto e=*elevatedProfile().localization; return {e.survey,e.mounts,std::move(rev)}; }
    void unblock() { if (!released) { released=true; release.set_value(); } }
    ~LocalFixture() { unblock(); controller.shutdown(); (void)QTest::qWaitFor([&] { return controller.isStopped(); }); }
};
}
TEST(ElevatedLocalizationUiTest, WorkerCreatesDraftThenExplicitActivationAndSavePreserveBinding) {
    LocalFixture f;
    f.controller.calculateLocalization(f.input()); ASSERT_TRUE(QTest::qWaitFor([&]{return !f.controller.busy();}));
    ASSERT_TRUE(f.controller.draftProfile()->localization)<<f.controller.message().toStdString();
    EXPECT_TRUE(f.solver->offGui); EXPECT_FALSE(f.controller.profile());
    f.controller.activate(); ASSERT_TRUE(f.controller.profile()->localization);
    f.controller.save(); ASSERT_TRUE(QTest::qWaitFor([&]{return !f.controller.busy();}));
    EXPECT_EQ(f.store->stored.localization->revision,"new-r2");
    const auto loaded=parseWorkspaceProfile(serializeWorkspaceProfile(f.store->stored)); ASSERT_TRUE(loaded.profile)<<loaded.error;
    EXPECT_EQ(loaded.profile->localization->mounts[0].revision,"mount-r1");
}

TEST(ElevatedLocalizationUiTest, TabletopSurveyCarriesIntoRobotStageWithoutChangingActiveGeometry)
{
    LocalFixture f;
    const auto tabletopOnly = f.store->stored;
    f.controller.calculateLocalization(f.input());
    ASSERT_TRUE(QTest::qWaitFor([&] { return !f.controller.busy(); }));
    ASSERT_TRUE(f.controller.draftProfile()->localization);
    f.controller.activate();
    ASSERT_TRUE(f.controller.profile()->localization);
    const auto activeRevision = f.controller.profile()->localization->revision;

    WorkspaceCalibrationDialog tabletop(f.controller);
    tabletop.setStage(WorkspaceCalibrationDialog::Stage::Workspace);
    auto* surveyTabs = tabletop.findChild<QTabWidget*>("tabletopCalibrationTabs");
    ASSERT_NE(surveyTabs, nullptr);
    EXPECT_FALSE(surveyTabs->isTabVisible(2));
    tabletop.setStage(WorkspaceCalibrationDialog::Stage::Tabletop);
    EXPECT_TRUE(surveyTabs->isTabVisible(2));
    surveyTabs->setCurrentIndex(2);
    auto* group = surveyTabs->currentWidget();
    auto* method = group->findChild<QLineEdit*>("extrinsicSurveyMethod");
    auto* confirmed = group->findChild<QCheckBox*>("surveyMeasurementsConfirmed");
    auto* apply = group->findChild<QPushButton*>("applyCameraSurvey");
    auto* error = group->findChild<QLabel*>("cameraSurveyInputError");
    auto* result = group->findChild<QLabel*>("tabletopCameraSurveyResult");
    auto* tabletopPoints = group->findChild<SurveyPointEditor*>();
    ASSERT_TRUE(method && confirmed && apply && error && result && tabletopPoints);
    const auto originalSurvey = f.controller.cameraSurvey();
    ASSERT_TRUE(originalSurvey);
    EXPECT_EQ(method->text().toStdString(), originalSurvey->measurementMethod);
    EXPECT_TRUE(result->text().contains("Validated camera survey"));
    const auto originalPoints = tabletopPoints->snapshot();
    EXPECT_FALSE(apply->isEnabled());
    method->setText("Rechecked with a square");
    apply->click();
    EXPECT_TRUE(error->text().contains("Confirm"));
    EXPECT_EQ(f.controller.cameraSurvey(), originalSurvey);

    const auto answer = [](QMessageBox::StandardButton response) {
        QTimer::singleShot(0, [response] {
            auto* dialog = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
            ASSERT_NE(dialog, nullptr);
            dialog->button(response)->click();
        });
    };
    confirmed->setChecked(true);
    answer(QMessageBox::Cancel);
    apply->click();
    EXPECT_EQ(f.controller.cameraSurvey(), originalSurvey);
    answer(QMessageBox::Ok);
    apply->click();
    ASSERT_TRUE(f.controller.cameraSurvey());
    EXPECT_EQ(f.controller.cameraSurvey()->measurementMethod, "Rechecked with a square");
    EXPECT_FALSE(f.controller.draftProfile()->localization);
    EXPECT_TRUE(result->isHidden());
    EXPECT_TRUE(f.controller.canActivate());
    EXPECT_FALSE(apply->isEnabled());
    ASSERT_TRUE(f.controller.profile()->localization);
    EXPECT_EQ(f.controller.profile()->localization->revision, activeRevision);

    ElevatedLocalizationDialog robot(f.controller, nullptr, true);
    EXPECT_EQ(robot.findChild<QLineEdit*>("extrinsicSurveyMethod"), nullptr);
    EXPECT_EQ(robot.findChild<SurveyPointEditor*>(), nullptr);
    fillRobotGeometry(robot);
    auto* robotConfirmation = robot.findChild<QCheckBox*>("robotMeasurementsConfirmed");
    auto* estimate = robot.findChild<QPushButton*>("estimateExtrinsics");
    ASSERT_TRUE(robotConfirmation && estimate);
    robotConfirmation->setChecked(true);
    estimate->click();
    ASSERT_TRUE(QTest::qWaitFor([&] { return !f.controller.busy(); }));
    ASSERT_TRUE(f.controller.draftProfile()->localization) << f.controller.message().toStdString();
    EXPECT_EQ(f.controller.draftProfile()->localization->survey.measurementMethod, "Rechecked with a square");

    f.controller.save();
    ASSERT_TRUE(QTest::qWaitFor([&] { return !f.controller.busy(); }));
    ASSERT_TRUE(f.store->stored.localization);
    f.controller.load();
    ASSERT_TRUE(QTest::qWaitFor([&] { return !f.controller.busy(); }));
    ASSERT_TRUE(f.controller.cameraSurvey());
    EXPECT_EQ(method->text(), "Rechecked with a square");
    EXPECT_EQ(tabletopPoints->points().size(), originalSurvey->references.size());
    EXPECT_EQ(tabletopPoints->snapshot(), originalPoints);
    EXPECT_TRUE(result->text().contains("Camera position in workspace"));

    f.store->stored = tabletopOnly;
    f.controller.load();
    ASSERT_TRUE(QTest::qWaitFor([&] { return !f.controller.busy(); }));
    EXPECT_FALSE(f.controller.cameraSurvey());
    EXPECT_TRUE(method->text().isEmpty());
    EXPECT_TRUE(tabletopPoints->points().empty());
    EXPECT_TRUE(result->isHidden());
}

TEST(CalibrationProfileChainTest, LoadsAllStagesAsOneBoundDraftAndPreservesActiveOnFailedReload)
{
    QTemporaryDir directory;
    ASSERT_TRUE(directory.isValid());
    const auto cameraPath = directory.filePath("camera");
    const auto workspacePath = directory.filePath("workspace");
    const auto named = directory.filePath("measured table.workspace");
    QtCalibrationProfileStore cameraStore(cameraPath);
    QtWorkspaceProfileStore workspaceStore(workspacePath);

    auto full = commissionedReferenceProfile();
    const auto record = measuredBoardRecord(full);
    full.acquisitionId = record.id;
    full.boundary = record.profile.boundary;
    full.localization->tabletopBinding = tabletopProfileBinding(record.profile);
    full.references->tabletopBinding = full.localization->tabletopBinding;
    ASSERT_EQ(validateWorkspaceAcquisition(record), "");
    ASSERT_EQ(cameraStore.save(full.intrinsics), "");
    ASSERT_EQ(workspaceStore.saveFile(named.toStdString(), full, &record), "");

    Logger log;
    CalibrationController camera{std::make_unique<NoopDetector>(), std::make_unique<NoopIntrinsicSolver>(), log.channel("camera")};
    camera.setProfileServices(std::make_unique<QtCalibrationProfileStore>(cameraPath), std::make_unique<NoopUndistorter>());
    WorkspaceCalibrationController workspace{std::make_unique<NoopHomography>(), std::make_unique<NoopUndistorter>(),
        std::make_unique<QtWorkspaceProfileStore>(workspacePath), log.channel("workspace")};
    QObject::connect(&camera, &CalibrationController::changed, &workspace, [&] {
        workspace.setInput(camera.profile(), camera.persistentIdentity());
    });
    const auto& k = full.intrinsics;
    EXPECT_FALSE(workspace.canLoadFile());
    camera.setInput(QString::fromStdString(k.sourceId), true, true);
    camera.receiveFrame(captureFrame(1, k.width, k.height));
    ASSERT_TRUE(QTest::qWaitFor([&] { return !camera.profileBusy(); }));
    ASSERT_TRUE(workspace.canLoadFile());
    workspace.load(named);
    ASSERT_TRUE(QTest::qWaitFor([&] { return !workspace.busy(); }));
    ASSERT_TRUE(workspace.draftProfile()) << workspace.message().toStdString();
    EXPECT_FALSE(workspace.profile());
    ASSERT_TRUE(workspace.draftAcquisition());
    EXPECT_EQ(serializeWorkspaceProfile(*workspace.draftProfile()), serializeWorkspaceProfile(full));
    EXPECT_EQ(serializeWorkspaceAcquisition(*workspace.draftAcquisition()), serializeWorkspaceAcquisition(record));
    EXPECT_FALSE(workspace.frozenFrame());
    ASSERT_TRUE(workspace.canActivate());
    WorkspaceCalibrationDialog tabletop(workspace);
    tabletop.setStage(WorkspaceCalibrationDialog::Stage::Tabletop);
    auto* next = tabletop.findChild<QPushButton*>("workspaceCalibrationNext");
    ASSERT_TRUE(next && next->isEnabled());
    auto acceptLinked = [next](QMessageBox::StandardButton button) {
        QTimer::singleShot(0, [button] {
            auto* warning = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
            ASSERT_NE(warning, nullptr);
            EXPECT_TRUE(warning->text().contains("Robot and surveyed reference calibrations"));
            warning->button(button)->click();
        });
        next->click();
    };
    acceptLinked(QMessageBox::Cancel);
    EXPECT_FALSE(workspace.profile());
    acceptLinked(QMessageBox::Ok);
    ASSERT_TRUE(workspace.profile());
    const auto accepted = workspace.activeAcquisition();
    ASSERT_TRUE(accepted);

    camera.reloadProfile();
    EXPECT_EQ(workspace.activeAcquisition(), accepted);
    ASSERT_TRUE(QTest::qWaitFor([&] { return !camera.profileBusy(); }));
    EXPECT_EQ(workspace.activeAcquisition(), accepted);
    ASSERT_TRUE(camera.profile());

    const auto cameraFiles = QDir(cameraPath).entryList({"*.intrinsics"}, QDir::Files);
    ASSERT_EQ(cameraFiles.size(), 1);
    const auto savedCamera = QDir(cameraPath).filePath(cameraFiles.front());
    QFile damagedCamera(savedCamera);
    ASSERT_TRUE(damagedCamera.open(QIODevice::WriteOnly | QIODevice::Truncate));
    ASSERT_GT(damagedCamera.write("invalid profile"), 0);
    damagedCamera.close();
    camera.reloadProfile();
    ASSERT_TRUE(QTest::qWaitFor([&] { return !camera.profileBusy(); }));
    EXPECT_TRUE(camera.profileMessage().contains("rejected"));
    EXPECT_EQ(workspace.activeAcquisition(), accepted);

    const auto sidecars = QDir(directory.path()).entryList({"*.acquisition"}, QDir::Files);
    ASSERT_EQ(sidecars.size(), 1);
    ASSERT_TRUE(QFile::remove(directory.filePath(sidecars.front())));
    workspace.load(named);
    ASSERT_TRUE(QTest::qWaitFor([&] { return !workspace.busy(); }));
    EXPECT_TRUE(workspace.message().contains("rejected"));
    EXPECT_EQ(workspace.activeAcquisition(), accepted);
    ASSERT_TRUE(workspace.draftProfile());
    EXPECT_EQ(serializeWorkspaceProfile(*workspace.draftProfile()), serializeWorkspaceProfile(full));

    QWidget window;
    CalibrationFlow flow(camera, &window);
    flow.bindWorkspace(workspace);
    flow.open();
    auto* robot = window.findChild<QPushButton*>("chooseRobotCalibration");
    auto* references = window.findChild<QPushButton*>("chooseOtherCalibration");
    ASSERT_TRUE(robot && references);
    EXPECT_TRUE(robot->isEnabled());
    EXPECT_TRUE(references->isEnabled());

    auto revised = full;
    revised.references.reset();
    revised.localization->revision = "different-robot-revision";
    const auto alternate = directory.filePath("different robot.workspace");
    ASSERT_EQ(workspaceStore.saveFile(alternate.toStdString(), revised, &record), "");
    workspace.load(alternate);
    ASSERT_TRUE(QTest::qWaitFor([&] { return !workspace.busy(); }));
    ASSERT_TRUE(workspace.draftProfile() && workspace.draftProfile()->localization);
    EXPECT_EQ(workspace.draftProfile()->localization->revision, "different-robot-revision");
    EXPECT_TRUE(robot->isEnabled());
    EXPECT_FALSE(references->isEnabled());

    ASSERT_EQ(workspaceStore.saveFile(named.toStdString(), full, &record), "");
    workspace.load(named);
    ASSERT_TRUE(QTest::qWaitFor([&] { return !workspace.busy(); }));
    ASSERT_TRUE(workspace.draftProfile() && workspace.draftProfile()->references);
    auto* points = tabletop.findChild<QTreeView*>("workspacePoints");
    auto* remove = tabletop.findChild<QPushButton*>("workspaceRemovePoint");
    ASSERT_TRUE(points && remove);
    auto* model = qobject_cast<WorkspaceReferenceModel*>(points->model());
    ASSERT_NE(model, nullptr);
    const auto lastDetection = model->index(model->rowCount() - 1, 0);
    const auto checkPoint = model->index(0, 0, lastDetection);
    ASSERT_TRUE(checkPoint.isValid());
    points->selectionModel()->select(checkPoint, QItemSelectionModel::ClearAndSelect | QItemSelectionModel::Rows);
    ASSERT_TRUE(remove->isEnabled());
    QTimer::singleShot(0, [] {
        auto* warning = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
        ASSERT_NE(warning, nullptr);
        EXPECT_TRUE(warning->text().contains("1 calibration point"));
        EXPECT_TRUE(warning->text().contains("Robot and surveyed reference"));
        warning->button(QMessageBox::Ok)->click();
    });
    remove->click();
    ASSERT_TRUE(workspace.draftProfile() && workspace.draftProfile()->homography);
    EXPECT_FALSE(workspace.draftProfile()->localization);
    EXPECT_FALSE(workspace.draftProfile()->references);
    EXPECT_NE(workspace.draftProfile()->acquisitionId, record.id);
    EXPECT_FALSE(workspace.canActivate());
    EXPECT_EQ(workspace.activeAcquisition(), accepted);
    EXPECT_TRUE(workspace.profile()->localization && workspace.profile()->references);
    auto fresh = std::make_shared<Frame>(*captureFrame(2, k.width, k.height));
    fresh->capturedAt = MonotonicClock::now();
    workspace.receiveFrame(fresh);
    workspace.freezeBoard();
    ASSERT_TRUE(QTest::qWaitFor([&] { return !workspace.busy(); }));
    ASSERT_TRUE(workspace.canVerify());
    workspace.verify();
    ASSERT_TRUE(QTest::qWaitFor([&] { return !workspace.busy(); }));
    ASSERT_TRUE(workspace.canActivate()) << workspace.message().toStdString();
    ASSERT_TRUE(workspace.draftAcquisition());
    EXPECT_EQ(workspace.draftAcquisition()->references.size(), record.references.size() - 1);
    EXPECT_EQ(workspace.activeAcquisition(), accepted);

    auto different = full.intrinsics;
    different.distortion.front() = .02;
    ASSERT_EQ(cameraStore.save(different), "");
    camera.reloadProfile();
    ASSERT_TRUE(QTest::qWaitFor([&] { return !camera.profileBusy(); }));
    ASSERT_TRUE(camera.profile());
    EXPECT_EQ(camera.profile()->distortion, different.distortion);
    EXPECT_FALSE(workspace.profile());
    EXPECT_FALSE(workspace.draftProfile());
    EXPECT_FALSE(workspace.activeAcquisition());
    workspace.load(named);
    ASSERT_TRUE(QTest::qWaitFor([&] { return !workspace.busy(); }));
    EXPECT_TRUE(workspace.message().contains("optical model"));
    EXPECT_FALSE(workspace.draftProfile());
    camera.shutdown();
    workspace.shutdown();
    EXPECT_TRUE(QTest::qWaitFor([&] { return camera.isStopped() && workspace.isStopped(); }));
}

TEST(ElevatedLocalizationUiTest, PendingSurveySurvivesInvalidatedTabletopUntilExplicitReload)
{
    LocalFixture f;
    WorkspaceCalibrationDialog tabletop{f.controller};
    tabletop.setStage(WorkspaceCalibrationDialog::Stage::Tabletop);
    auto* tabs = tabletop.findChild<QTabWidget*>("tabletopCalibrationTabs");
    ASSERT_NE(tabs, nullptr);
    tabs->setCurrentIndex(2);
    auto* survey = tabs->currentWidget();
    auto* method = survey->findChild<QLineEdit*>("extrinsicSurveyMethod");
    auto* reload = survey->findChild<QPushButton*>("reloadCameraSurvey");
    ASSERT_TRUE(method && method->isEnabled() && reload && reload->isHidden());
    method->setText("unapplied survey notes");

    f.controller.configure("different-table", 1, .6);
    ASSERT_FALSE(f.controller.draftProfile());
    EXPECT_EQ(method->text(), "unapplied survey notes");
    EXPECT_FALSE(method->isEnabled());
    EXPECT_FALSE(reload->isHidden());

    auto respond = [&](QMessageBox::StandardButton answer) {
        bool prompted = false;
        QTimer timer;
        timer.setSingleShot(true);
        QObject::connect(&timer, &QTimer::timeout, &tabletop, [&] {
            auto* confirmation = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
            if (!confirmation) return;
            prompted = true;
            confirmation->button(answer)->click();
        });
        timer.start(0);
        reload->click();
        EXPECT_TRUE(prompted);
    };
    respond(QMessageBox::Cancel);
    EXPECT_EQ(method->text(), "unapplied survey notes");
    respond(QMessageBox::Ok);
    EXPECT_TRUE(method->text().isEmpty());
    EXPECT_TRUE(reload->isHidden());
}

TEST(ElevatedLocalizationUiTest, ImportsMeasuredTabletopPointsOnlyAfterConfirmationAndAvoidsDuplicates)
{
    LocalFixture f;
    const auto record = measuredBoardRecord(f.store->stored);
    ASSERT_EQ(validateWorkspaceAcquisition(record), "");
    f.store->stored = record.profile;
    f.store->acquisition = std::make_shared<WorkspaceAcquisitionRecord>(record);
    f.controller.load();
    ASSERT_TRUE(QTest::qWaitFor([&] { return !f.controller.busy(); }));
    ASSERT_TRUE(f.controller.draftAcquisition()) << f.controller.message().toStdString();

    WorkspaceCalibrationDialog tabletop{f.controller};
    tabletop.setStage(WorkspaceCalibrationDialog::Stage::Tabletop);
    auto* surveyTabs = tabletop.findChild<QTabWidget*>("tabletopCalibrationTabs");
    ASSERT_NE(surveyTabs, nullptr);
    surveyTabs->setCurrentIndex(2);
    auto* surveyGroup = surveyTabs->currentWidget();
    auto* import = surveyGroup->findChild<QPushButton*>("importTabletopSurveyPoints");
    auto* editor = surveyGroup->findChild<SurveyPointEditor*>();
    ASSERT_TRUE(import && editor && import->isEnabled());
    auto* surface = surveyGroup->findChild<QLineEdit*>("referenceSurfaceHeight");
    auto* importStatus = surveyGroup->findChild<QLabel*>("tabletopSurveyImportStatus");
    ASSERT_TRUE(surface && importStatus);
    surface->setText("bad height");
    import->click();
    EXPECT_TRUE(editor->points().empty());
    EXPECT_TRUE(importStatus->text().contains("valid reference surface height"));
    surface->clear();

    auto confirm = [&](QMessageBox::StandardButton response) {
        QTimer::singleShot(0, [response] {
            auto* dialog = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
            ASSERT_NE(dialog, nullptr);
            EXPECT_TRUE(dialog->text().contains("5 Fit and 1 Check"));
            EXPECT_TRUE(dialog->text().contains("C1–C4"));
            EXPECT_TRUE(dialog->text().contains("Z = 0 m"));
            EXPECT_TRUE(dialog->text().contains("independently"));
            dialog->button(response)->click();
        });
        import->click();
    };
    confirm(QMessageBox::Cancel);
    EXPECT_TRUE(editor->points().empty());
    confirm(QMessageBox::Yes);
    ASSERT_EQ(editor->points().size(), 6U);
    EXPECT_FALSE(editor->points()[0].check);
    EXPECT_EQ(editor->points()[0].heightMeters, 0.0);
    EXPECT_TRUE(editor->points()[5].check);
    EXPECT_EQ(editor->points()[5].heightMeters, .005);
    import->click();
    EXPECT_EQ(editor->points().size(), 6U);
    auto* status = surveyGroup->findChild<QLabel*>("tabletopSurveyImportStatus");
    ASSERT_NE(status, nullptr);
    EXPECT_TRUE(status->text().contains("No points added"));
    editor->findChild<QComboBox*>("surveyPointRole")->setCurrentIndex(0);
    import->click();
    EXPECT_TRUE(status->text().contains("current point entry"));

}

TEST(ElevatedLocalizationUiTest, SurveyImportUsesMeasuredSharedHeightOnlyAfterConfirmation)
{
    LocalFixture f;
    auto record = measuredBoardRecord(f.store->stored);
    for (auto& reference : record.references) reference.check = false;
    for (auto& placement : record.placements) {
        placement.surfaceElevationMeters.reset();
        placement.elevationMethod.clear();
    }
    ASSERT_EQ(validateWorkspaceAcquisition(record), "");
    f.store->stored = record.profile;
    f.store->acquisition = std::make_shared<WorkspaceAcquisitionRecord>(record);
    f.controller.load();
    ASSERT_TRUE(QTest::qWaitFor([&] { return !f.controller.busy(); }));
    ASSERT_TRUE(f.controller.draftAcquisition());

    WorkspaceCalibrationDialog tabletop{f.controller};
    tabletop.setStage(WorkspaceCalibrationDialog::Stage::Tabletop);
    auto* surveyTabs = tabletop.findChild<QTabWidget*>("tabletopCalibrationTabs");
    ASSERT_NE(surveyTabs, nullptr);
    surveyTabs->setCurrentIndex(2);
    auto* survey = surveyTabs->currentWidget();
    auto* import = survey->findChild<QPushButton*>("importTabletopSurveyPoints");
    auto* height = survey->findChild<QLineEdit*>("referenceSurfaceHeight");
    auto* method = survey->findChild<QLineEdit*>("extrinsicSurveyMethod");
    auto* status = survey->findChild<QLabel*>("tabletopSurveyImportStatus");
    auto* editor = survey->findChild<SurveyPointEditor*>();
    ASSERT_TRUE(import && height && method && status && editor && import->isEnabled());
    QTimer::singleShot(0, [] {
        auto* dialog = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
        ASSERT_NE(dialog, nullptr);
        EXPECT_TRUE(dialog->text().contains("4 Fit and 0 Check"));
        dialog->button(QMessageBox::Yes)->click();
    });
    import->click();
    EXPECT_TRUE(status->text().contains("measured shared corner height"));
    height->setText("0.012");
    import->click();
    EXPECT_TRUE(status->text().contains("survey method"));
    EXPECT_EQ(editor->points().size(), WorkspaceCornerCount);
    method->setText("Measured with calipers");
    auto confirm = [&](QMessageBox::StandardButton response) {
        QTimer::singleShot(0, [response] {
            auto* dialog = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
            ASSERT_NE(dialog, nullptr);
            EXPECT_TRUE(dialog->text().contains("2 Fit and 0 Check"));
            EXPECT_TRUE(dialog->text().contains("0.012 m"));
            EXPECT_TRUE(dialog->text().contains("Check-only placements"));
            dialog->button(response)->click();
        });
        import->click();
    };
    confirm(QMessageBox::Cancel);
    EXPECT_EQ(editor->points().size(), WorkspaceCornerCount);
    confirm(QMessageBox::Yes);
    ASSERT_EQ(editor->points().size(), 6U);
    EXPECT_FALSE(editor->points()[0].check);
    EXPECT_EQ(editor->points()[0].heightMeters, 0.0);
    EXPECT_FALSE(editor->points()[4].check);
    EXPECT_EQ(editor->points()[4].heightMeters, .012);
    EXPECT_FALSE(editor->points()[5].check);
    EXPECT_EQ(editor->points()[5].heightMeters, .012);
    ASSERT_TRUE(f.controller.draftAcquisition());
    EXPECT_FALSE(f.controller.draftAcquisition()->placements.front().surfaceElevationMeters);
    EXPECT_TRUE(status->text().contains("6 independent Check points"));
}

TEST(ElevatedLocalizationUiTest, SurveyImportOffersUnusedMeasuredFitCapturesAsCameraChecks)
{
    LocalFixture f;
    const auto record = measuredBoardRecord(f.store->stored, true);
    ASSERT_EQ(validateWorkspaceAcquisition(record), "");
    f.store->stored = record.profile;
    f.store->acquisition = std::make_shared<WorkspaceAcquisitionRecord>(record);
    f.controller.load();
    ASSERT_TRUE(QTest::qWaitFor([&] { return !f.controller.busy(); }));
    ASSERT_TRUE(f.controller.draftAcquisition());

    WorkspaceCalibrationDialog tabletop{f.controller};
    tabletop.setStage(WorkspaceCalibrationDialog::Stage::Tabletop);
    auto* tabs = tabletop.findChild<QTabWidget*>("tabletopCalibrationTabs");
    ASSERT_NE(tabs, nullptr);
    tabs->setCurrentIndex(2);
    auto* import = tabs->currentWidget()->findChild<QPushButton*>("importTabletopSurveyPoints");
    auto* editor = tabs->currentWidget()->findChild<SurveyPointEditor*>();
    ASSERT_TRUE(import && editor && import->isEnabled());
    QTimer::singleShot(0, [] {
        auto* dialog = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
        ASSERT_NE(dialog, nullptr);
        EXPECT_TRUE(dialog->text().contains("Import 6 Fit and 6 Check"));
        EXPECT_TRUE(dialog->text().contains("6 Check points come from board captures held out of the camera Fit"));
        dialog->button(QMessageBox::Yes)->click();
    });
    import->click();
    ASSERT_EQ(editor->points().size(), 12U);
    EXPECT_EQ(std::count_if(editor->points().begin(), editor->points().end(), [](const auto& point) { return point.check; }), 6);
    EXPECT_EQ(serializeWorkspaceAcquisition(*f.controller.draftAcquisition()), serializeWorkspaceAcquisition(record));
}

TEST(ElevatedLocalizationUiTest, CameraPositionPreviewWorksWithoutChecksAndClearsOnEdit)
{
    LocalFixture f;
    WorkspaceCalibrationDialog tabletop{f.controller};
    tabletop.setStage(WorkspaceCalibrationDialog::Stage::Tabletop);
    auto* tabs = tabletop.findChild<QTabWidget*>("tabletopCalibrationTabs");
    ASSERT_NE(tabs, nullptr);
    tabs->setCurrentIndex(2);
    const auto* survey = tabs->currentWidget();
    auto* estimate = survey->findChild<QPushButton*>("previewCameraPosition");
    auto* result = survey->findChild<QLabel*>("cameraPositionPreview");
    auto* editor = survey->findChild<SurveyPointEditor*>();
    auto* surface = survey->findChild<QLineEdit*>("referenceSurfaceHeight");
    auto* board = survey->findChild<QLineEdit*>("referenceBoardThickness");
    auto* backing = survey->findChild<QLineEdit*>("referenceBackingThickness");
    auto* method = survey->findChild<QLineEdit*>("extrinsicSurveyMethod");
    ASSERT_TRUE(estimate && result && editor && surface && board && backing && method);

    auto fit = f.input().survey.references;
    std::erase_if(fit, [](const auto& point) { return point.check; });
    editor->setPoints(std::move(fit));
    surface->setText("0.008");
    board->setText("0.008");
    backing->setText("0");
    method->setText("Measured with calipers");
    estimate->click();
    ASSERT_TRUE(QTest::qWaitFor([&] { return !f.controller.busy(); }));
    EXPECT_TRUE(f.solver->offGui);
    EXPECT_TRUE(result->text().contains("Y -0.45 m"));
    EXPECT_TRUE(result->text().contains("Z 0.75 m above the tabletop"));
    EXPECT_FALSE(f.controller.cameraSurvey());
    EXPECT_FALSE(f.controller.draftProfile()->localization);
    method->setText("Updated survey evidence");
    EXPECT_TRUE(result->isHidden());
    EXPECT_TRUE(result->text().isEmpty());
}

TEST(ElevatedLocalizationUiTest, SurveyImportPreservesExistingPointsAndRejectsAnOversizeBatchAtomically)
{
    std::vector<ExtrinsicReference> points(MaximumExtrinsicReferences - 1,
        {{20, 30}, {Meters{.1}, Meters{.1}}, false});
    SurveyPointEditor editor(std::move(points));
    const ExtrinsicReference samePixel{{20, 30}, {Meters{.2}, Meters{.2}}, true, .02};
    const ExtrinsicReference sameWorld{{100, 110}, {Meters{.1}, Meters{.1}}, true, .02};
    const ExtrinsicReference first{{40, 50}, {Meters{.2}, Meters{.2}}, true, .02};
    const ExtrinsicReference second{{60, 70}, {Meters{.3}, Meters{.3}}, false, .02};
    EXPECT_EQ(editor.appendPoints({samePixel, sameWorld}, .02), 0U);
    EXPECT_EQ(editor.appendPoints({first, second}, .02), 0U);
    ASSERT_EQ(editor.points().size(), MaximumExtrinsicReferences - 1);
    EXPECT_EQ(editor.appendPoints({first, first, samePixel, sameWorld}, .02), 1U);
    ASSERT_EQ(editor.points().size(), MaximumExtrinsicReferences);
    EXPECT_TRUE(editor.points().back().check);
}
TEST(ElevatedLocalizationUiTest, DraftEditAndCameraChangeFenceLateExtrinsicsWithoutRelabellingActiveSnapshot) {
    LocalFixture f;
    f.controller.calculateLocalization(f.input()); ASSERT_TRUE(QTest::qWaitFor([&]{return !f.controller.busy();})); f.controller.activate();
    f.solver->gate=f.release.get_future().share();
    f.controller.calculateLocalization(f.input("pending-r3")); ASSERT_TRUE(QTest::qWaitFor([&]{return f.solver->calls==2;}));
    f.controller.localizationInputsChanged(); f.unblock(); ASSERT_TRUE(QTest::qWaitFor([&]{return !f.controller.busy();}));
    ASSERT_TRUE(f.controller.draftProfile()); EXPECT_FALSE(f.controller.draftProfile()->localization);
    ASSERT_TRUE(f.controller.profile()->localization); EXPECT_EQ(f.controller.profile()->localization->revision,"new-r2");
    auto k=f.store->stored.intrinsics; k.cameraMatrix[0]+=1; f.controller.setInput(k,true);
    EXPECT_FALSE(f.controller.profile()); EXPECT_FALSE(f.controller.draftProfile());
}
TEST(ElevatedLocalizationUiTest, SurveyPointListValidatesAndKeepsPendingEntriesOutOfAppliedSurvey)
{
    LocalFixture f;
    WorkspaceCalibrationDialog dialog{f.controller};
    dialog.setStage(WorkspaceCalibrationDialog::Stage::Tabletop);
    auto* surveyTabs = dialog.findChild<QTabWidget*>("tabletopCalibrationTabs");
    ASSERT_NE(surveyTabs, nullptr);
    surveyTabs->setCurrentIndex(2);
    dialog.show();
    QApplication::processEvents();
    auto* apply = dialog.findChild<QPushButton*>("applyCameraSurvey");
    ASSERT_NE(apply, nullptr);

    auto* role = dialog.findChild<QComboBox*>("surveyPointRole");
    auto* u = dialog.findChild<QLineEdit*>("surveyPointU");
    auto* add = dialog.findChild<QPushButton*>("surveyPointAdd");
    auto* list = dialog.findChild<QTableWidget*>("surveyPointList");
    ASSERT_TRUE(role && u && add && list);
    EXPECT_FALSE(u->isEnabled());
    role->setCurrentIndex(0);
    EXPECT_TRUE(u->isEnabled());
    u->setText("invalid");
    add->click();
    EXPECT_EQ(list->rowCount(), 0);
    EXPECT_TRUE(dialog.findChild<QLabel*>("surveyPointError")->text().contains("U (px)"));

    enterSurveyPoint(dialog, {{135.5, 221}, {Meters{-0.2}, Meters{0.1}}, false});
    apply->click();
    EXPECT_FALSE(f.controller.cameraSurvey());
    EXPECT_TRUE(dialog.findChild<QLabel*>("cameraSurveyInputError")->text().contains("current survey point"));
    add->click();
    enterSurveyPoint(dialog, {{520, 415}, {Meters{0.17}, Meters{-0.1}}, true, 0.012});
    add->click();

    ASSERT_EQ(list->rowCount(), 2);
    EXPECT_EQ(list->item(0, 0)->text(), "Fit");
    EXPECT_EQ(list->item(1, 0)->text(), "Check");
    EXPECT_EQ(list->item(0, 3)->text(), "-0.2");
    EXPECT_TRUE(list->item(0, 5)->text().isEmpty());
    EXPECT_EQ(list->item(1, 5)->text(), "0.012");
    EXPECT_FALSE(f.controller.busy());
    dialog.resize(640,480);
    QApplication::processEvents();
    const auto screenshot = qEnvironmentVariable("MICRO_ROBOT_ELEVATED_SCREENSHOT");
    if (!screenshot.isEmpty()) EXPECT_TRUE(dialog.grab().save(screenshot));
}

TEST(ElevatedLocalizationUiTest, SurveyPointListLoadsEditsAndRemovesRowsAtCapacity)
{
    std::vector<ExtrinsicReference> points(MaximumExtrinsicReferences);
    points.front() = {{123, 456}, {Meters{-0.25}, Meters{0.1}}, false};
    SurveyPointEditor editor(std::move(points));
    auto* list = editor.findChild<QTableWidget*>("surveyPointList");
    auto* role = editor.findChild<QComboBox*>("surveyPointRole");
    auto* add = editor.findChild<QPushButton*>("surveyPointAdd");
    ASSERT_TRUE(list && role && add);
    EXPECT_FALSE(role->isEnabled());
    EXPECT_FALSE(add->isEnabled());

    list->selectRow(0);
    editor.findChild<QPushButton*>("surveyPointEdit")->click();
    EXPECT_FALSE(editor.hasPendingEdit());
    EXPECT_EQ(editor.findChild<QLineEdit*>("surveyPointU")->text(), "123");
    enterSurveyPoint(editor, {{130, 456}, {Meters{-0.25}, Meters{0.1}}, true, 0.016});
    EXPECT_TRUE(editor.hasPendingEdit());
    add->click();
    ASSERT_EQ(editor.points().size(), MaximumExtrinsicReferences);
    EXPECT_TRUE(editor.points().front().check);
    EXPECT_EQ(editor.points().front().heightMeters, 0.016);
    EXPECT_FALSE(editor.hasPendingEdit());

    list->selectionModel()->select(list->model()->index(0, 0), QItemSelectionModel::ClearAndSelect | QItemSelectionModel::Rows);
    list->selectionModel()->select(list->model()->index(2, 0), QItemSelectionModel::Select | QItemSelectionModel::Rows);
    QTimer::singleShot(0, [] {
        auto* warning = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
        ASSERT_NE(warning, nullptr);
        EXPECT_TRUE(warning->text().contains("2 survey points"));
        warning->button(QMessageBox::Ok)->click();
    });
    editor.findChild<QPushButton*>("surveyPointRemove")->click();
    ASSERT_EQ(editor.points().size(), MaximumExtrinsicReferences - 2);
    EXPECT_TRUE(role->isEnabled());
}
TEST(ElevatedLocalizationUiTest, GuidedFieldsValidateOnExitAndClosingConfirmsDiscard)
{
    LocalFixture f;
    WorkspaceCalibrationDialog dialog{f.controller};
    dialog.setStage(WorkspaceCalibrationDialog::Stage::Tabletop);
    auto* surveyTabs = dialog.findChild<QTabWidget*>("tabletopCalibrationTabs");
    ASSERT_NE(surveyTabs, nullptr);
    surveyTabs->setCurrentIndex(2);
    dialog.show();
    QApplication::processEvents();
    auto* surface = dialog.findChild<QLineEdit*>("referenceSurfaceHeight");
    auto* method = dialog.findChild<QLineEdit*>("extrinsicSurveyMethod");
    ASSERT_TRUE(surface && method);
    EXPECT_TRUE(surface->text().isEmpty());
    EXPECT_TRUE(surface->placeholderText().isEmpty());
    surface->setFocus();
    QTest::keyClicks(surface, "invalid");
    EXPECT_TRUE(surface->styleSheet().isEmpty());
    method->setFocus();
    EXPECT_FALSE(surface->styleSheet().isEmpty());

    const auto close = [&](QMessageBox::StandardButton response) {
        QTimer::singleShot(0, [response] {
            auto* warning = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
            ASSERT_NE(warning, nullptr);
            EXPECT_EQ(warning->icon(), QMessageBox::Warning);
            warning->button(response)->click();
        });
        dialog.reject();
    };
    close(QMessageBox::Cancel);
    EXPECT_TRUE(dialog.isVisible());
    EXPECT_EQ(surface->text(), "invalid");
    close(QMessageBox::Ok);
    EXPECT_FALSE(dialog.isVisible());
}

TEST(ElevatedLocalizationUiTest, GuidedNextAcceptsReviewedGeometryAndBlocksUnsubmittedEdits)
{
    LocalFixture f;
    f.controller.activate();
    ASSERT_FALSE(f.controller.profile()->localization);
    ElevatedLocalizationDialog dialog{f.controller, nullptr, true};
    auto* next = dialog.findChild<QPushButton*>("robotCalibrationNext");
    auto* estimate = dialog.findChild<QPushButton*>("estimateExtrinsics");
    auto* method = dialog.findChild<QLineEdit*>("robotMountMethod");
    ASSERT_TRUE(next && estimate && method);
    EXPECT_FALSE(next->isEnabled());
    EXPECT_FALSE(estimate->isEnabled());

    WorkspaceCalibrationDialog tabletop{f.controller};
    tabletop.setStage(WorkspaceCalibrationDialog::Stage::Tabletop);
    auto* surveyTabs = tabletop.findChild<QTabWidget*>("tabletopCalibrationTabs");
    ASSERT_NE(surveyTabs, nullptr);
    surveyTabs->setCurrentIndex(2);
    auto* group = surveyTabs->currentWidget();
    const auto survey = f.input().survey;
    CalibrationForm::setValue(group->findChild<QLineEdit*>("referenceSurfaceHeight"), survey.surfaceHeightMeters);
    CalibrationForm::setValue(group->findChild<QLineEdit*>("referenceBoardThickness"), survey.boardThicknessMeters);
    CalibrationForm::setValue(group->findChild<QLineEdit*>("referenceBackingThickness"), survey.backingThicknessMeters);
    group->findChild<QLineEdit*>("extrinsicSurveyMethod")->setText(QString::fromStdString(survey.measurementMethod));
    auto* add = group->findChild<QPushButton*>("surveyPointAdd");
    ASSERT_NE(add, nullptr);
    for (const auto& point : survey.references) {
        enterSurveyPoint(*group, point);
        add->click();
    }
    EXPECT_EQ(group->findChild<QTableWidget*>("surveyPointList")->rowCount(), static_cast<int>(survey.references.size()));
    group->findChild<QCheckBox*>("surveyMeasurementsConfirmed")->setChecked(true);
    group->findChild<QPushButton*>("applyCameraSurvey")->click();
    ASSERT_TRUE(f.controller.cameraSurvey());
    ASSERT_TRUE(estimate->isEnabled());

    fillRobotGeometry(dialog);
    EXPECT_TRUE(dialog.findChild<QLineEdit*>("robotMountCenterX")->text().isEmpty());
    EXPECT_TRUE(dialog.findChild<QLineEdit*>("robotMountCenterY")->text().isEmpty());
    dialog.findChild<QCheckBox*>("robotMeasurementsConfirmed")->setChecked(true);
    estimate->click();
    ASSERT_TRUE(QTest::qWaitFor([&]{ return next->isEnabled(); })) << f.controller.message().toStdString();
    ASSERT_TRUE(f.controller.draftProfile()->localization);
    const auto& mount = f.controller.draftProfile()->localization->mounts.front();
    ASSERT_TRUE(mount.cornerGeometry);
    EXPECT_DOUBLE_EQ(mount.cornerGeometry->lengthMeters, 0.12);
    EXPECT_DOUBLE_EQ(mount.cornerGeometry->widthMeters, 0.08);
    EXPECT_FALSE(mount.cornerGeometry->centerXMeters);
    EXPECT_FALSE(mount.cornerGeometry->centerYMeters);
    EXPECT_DOUBLE_EQ(mount.tagHeightMeters, 0.05);
    EXPECT_NEAR(mount.bodyForwardMeters, -0.01, 1e-12);
    EXPECT_NEAR(mount.bodyLeftMeters, -0.005, 1e-12);
    EXPECT_DOUBLE_EQ(mount.bodyHeadingOffsetRadians, -std::numbers::pi / 2);
    EXPECT_EQ(dialog.findChild<QTabWidget*>("robotCalibrationTabs")->currentIndex(), 1);
    EXPECT_TRUE(dialog.findChild<QLabel*>("robotCalibrationReview")->text().contains("(60, 40)"));
    const auto revision = f.controller.draftProfile()->localization->revision;
    const auto loadedMethod = method->text();
    method->setText("edited method");
    EXPECT_FALSE(next->isEnabled());
    EXPECT_EQ(f.controller.draftProfile()->localization->revision, revision);
    method->setText(loadedMethod);
    EXPECT_TRUE(next->isEnabled());
    next->click();
    EXPECT_EQ(dialog.result(), QDialog::Accepted);
    ASSERT_TRUE(f.controller.profile()->localization);
    EXPECT_EQ(f.controller.profile()->localization->revision, revision);
}
TEST(ElevatedLocalizationUiTest, RobotGeometryLoadsLegacyAndCornerMeasurementsWithoutRounding)
{
    auto legacy = elevatedProfile().localization->mounts.front();
    auto measured = legacy;
    measured.robotId = RobotId{2};
    const RobotCornerGeometry geometry{0.121017385134, 0.0810024, 0.0350001, {}, {}, 0.0421, -0.265001};
    ASSERT_TRUE(applyRobotCornerGeometry(measured, geometry));
    RobotMountEditor editor({legacy, measured});
    std::vector<RobotMount> read;
    EXPECT_TRUE(editor.readMounts(read).isEmpty());
    ASSERT_EQ(read.size(), 2U);
    EXPECT_FALSE(read[0].cornerGeometry);
    EXPECT_EQ(read[0].bodyForwardMeters, legacy.bodyForwardMeters);
    EXPECT_EQ(read[1].cornerGeometry, measured.cornerGeometry);
    EXPECT_EQ(read[1].bodyHeadingOffsetRadians, measured.bodyHeadingOffsetRadians);

    auto* selector = editor.findChild<QComboBox*>("robotMountSelector");
    ASSERT_NE(selector, nullptr);
    EXPECT_EQ(selector->itemText(1), "Robot 2");
    auto* add = editor.findChild<QPushButton*>("robotMountAdd");
    ASSERT_NE(add, nullptr);
    add->click();
    EXPECT_EQ(selector->count(), 3);
    read.clear();
    EXPECT_TRUE(editor.readMounts(read).contains("Robot ID"));
    EXPECT_TRUE(read.empty());
    EXPECT_EQ(selector->currentIndex(), 2);
}
TEST(ElevatedLocalizationUiTest, V4UpgradeResaveReloadLeavesOriginalV3AcquisitionBytesUntouched) {
    QTemporaryDir directory; ASSERT_TRUE(directory.isValid());
    auto p=elevatedProfile(); auto e=*p.localization; p.localization.reset(); p.acquisitionId="original-v3-evidence";
    WorkspaceAcquisitionRecord record{p.acquisitionId,p,{},{}};
    std::uint64_t id=1;
    // Acquisition records keep their original surface's uncorrected tabletop semantics.
    for(const auto& ref:e.survey.references) {
        const auto mapped=projectWorkspacePoint(*p.homography,ref.image); ASSERT_TRUE(mapped);
        record.references.push_back({id++,{ref.image,*mapped},ref.check,false,{}});
    }
    QtWorkspaceProfileStore store{directory.path()}; ASSERT_TRUE(store.saveAcquisition(p,record).empty());
    const auto files=QDir(directory.path()).entryList({"*.acquisition"},QDir::Files); ASSERT_EQ(files.size(),1);
    auto bytes=[&] { QFile file{directory.filePath(files[0])}; EXPECT_TRUE(file.open(QIODevice::ReadOnly)); return file.readAll(); };
    const auto original=bytes();
    e.tabletopBinding=tabletopProfileBinding(p); p.localization=e;
    ASSERT_TRUE(store.saveAcquisition(p,record).empty()); EXPECT_EQ(bytes(),original);
    const auto loaded=store.load(p.workspaceId,p.intrinsics); ASSERT_TRUE(loaded.profile)<<loaded.error;
    ASSERT_TRUE(loaded.profile->localization); ASSERT_TRUE(loaded.acquisition); EXPECT_FALSE(loaded.acquisition->profile.localization);
    EXPECT_EQ(loaded.acquisition->id,p.acquisitionId);
    auto changed=p; changed.localization->mounts[0].revision="new-mount"; changed.localization->mounts[0].tagHeightMeters=.07;
    EXPECT_TRUE(store.save(changed).empty()); EXPECT_EQ(bytes(),original);
}

TEST(ElevatedLocalizationUiTest, ChangedMountRequiresNewMountAndCalibrationRevisions) {
    LocalFixture f;
    f.controller.calculateLocalization(f.input()); ASSERT_TRUE(QTest::qWaitFor([&]{return !f.controller.busy();})); f.controller.activate();
    f.controller.localizationInputsChanged(); auto changed=f.input("changed-r3"); changed.mounts[0].tagHeightMeters=.07;
    f.controller.calculateLocalization(changed); EXPECT_FALSE(f.controller.busy()); EXPECT_EQ(f.solver->calls,1);
    EXPECT_TRUE(f.controller.message().contains("mounting revision"));
    changed.mounts[0].revision="mount-r2";
    f.controller.calculateLocalization(changed); ASSERT_TRUE(QTest::qWaitFor([&]{return !f.controller.busy();}));
    ASSERT_TRUE(f.controller.draftProfile()->localization); EXPECT_EQ(f.solver->calls,2);
    EXPECT_EQ(f.controller.draftProfile()->localization->mounts[0].tagHeightMeters,.07);
    EXPECT_EQ(f.controller.profile()->localization->mounts[0].tagHeightMeters,.05);
}
namespace {
class RevisionGateDetector final:public IMarkerDetector {
public:
    std::shared_future<void> gate; std::atomic<int> calls{};
    MarkerDetections detect(const Frame&) override { ++calls; if(gate.valid()) gate.wait(); return {}; }
};
class RevisionMetricConverter final:public IMetricObservationConverter {
public:
    MetricObservationBatch convert(const MarkerDetections& d,const std::string&,const RobotMarkerMap&,
        const std::optional<WorkspaceCalibrationProfile>& p) override {
        RobotObservation o{}; o.frameSequence=d.frameSequence; o.capturedAt=d.capturedAt;
        auto result=metricObservation(o,elevatedCorners(0,0,.05,0),p);
        MetricObservationBatch batch{result.status,{},{}};
        if(result.measurement) batch.measurements.push_back(*result.measurement);
        return batch;
    }
};
}
TEST(ElevatedLocalizationUiTest, MountReplacementClearsTrackingAndDropsOldWorkerRevisionBeforePublication) {
    using namespace std::chrono_literals;
    Logger log; WorldModel world; RobotTracker tracker{world,{500ms,2s}};
    Timestamp now=Timestamp{}+10s;
    auto detector=std::make_unique<RevisionGateDetector>(); auto* gateDetector=detector.get();
    std::promise<void> release; gateDetector->gate=release.get_future().share();
    VisionController vision{std::move(detector),log.channel("revision")};
    struct ReleaseOnExit { std::promise<void>& p; bool done{}; ~ReleaseOnExit(){if(!done) p.set_value();} } guard{release};
    vision.setMetricConverter(std::make_unique<RevisionMetricConverter>());
    auto p=elevatedProfile(); vision.setWorkspaceCalibration(p); vision.setInput(QString::fromStdString(p.intrinsics.sourceId),true);
    QObject context; int published=0; std::string revision;
    connectVisionTracking(vision,tracker,context,[]{},[&]{return now;});
    QObject::connect(&vision,&VisionController::metricObservationsAvailable,&context,[&](const QString&,MetricObservationBatchPtr b) {
        if(b && !b->measurements.empty()) { ++published; revision=b->measurements[0].mountingRevision; }
    });
    ASSERT_EQ(tracker.observe(RobotId{0},{Meters{.1},Meters{.1},Radians{0}},now+10ms,now+10ms),TrackerUpdate::Applied);
    auto frame=[&](std::uint64_t seq) {
        auto f=std::make_shared<Frame>(); f->sequence=seq; f->capturedAt=now;
        f->width=p.intrinsics.width; f->height=p.intrinsics.height; f->strideBytes=f->width; f->pixelFormat=PixelFormat::Gray8;
        f->pixels=std::make_shared<const std::vector<std::byte>>(static_cast<std::size_t>(f->width)*f->height); return f;
    };
    now+=20ms; vision.receiveFrame(frame(1)); ASSERT_TRUE(QTest::qWaitFor([&]{return gateDetector->calls==1;}));
    p.localization->revision="new-calibration"; p.localization->mounts[0].revision="new-mount"; p.localization->mounts[0].tagHeightMeters=.07;
    now+=20ms; vision.setWorkspaceCalibration(p);
    EXPECT_FALSE(world.robot(RobotId{0})->pose); EXPECT_EQ(world.tracking(RobotId{0},now).status,TrackingStatus::Unknown);
    guard.done=true; release.set_value(); ASSERT_TRUE(QTest::qWaitFor([&]{return !vision.busy();})); EXPECT_EQ(published,0);
    now+=20ms; vision.receiveFrame(frame(2)); ASSERT_TRUE(QTest::qWaitFor([&]{return !vision.busy();}));
    EXPECT_EQ(published,1); EXPECT_EQ(revision,"new-mount"); EXPECT_EQ(world.tracking(RobotId{0},now).status,TrackingStatus::Fresh);
    vision.shutdown(); ASSERT_TRUE(QTest::qWaitFor([&]{return vision.isStopped();}));
}

TEST(ElevatedLocalizationUiTest, VerifyLoadedV4PreservesBodyGeometryAndOriginalAcquisition) {
    LocalFixture f; auto p=elevatedProfile(); auto geometry=*p.localization;
    p.localization.reset(); p.acquisitionId="verification-evidence";
    WorkspaceBoundary boundary;
    const auto corners=workspaceCorners(p.bounds);
    auto record=std::make_shared<WorkspaceAcquisitionRecord>(WorkspaceAcquisitionRecord{p.acquisitionId,p,{},{}});
    for(std::size_t i=0;i<corners.size();++i) {
        const auto pixel=unprojectWorkspacePoint(*p.homography,corners[i]); ASSERT_TRUE(pixel);
        boundary[i]=*pixel; record->references.push_back({i+1,{*pixel,corners[i]},false,true,{}});
    }
    p.boundary=boundary; record->profile=p;
    std::uint64_t id=5;
    for(const auto& ref:geometry.survey.references) if(ref.check)
        record->references.push_back({id++,{ref.image,*projectWorkspacePoint(*p.homography,ref.image)},true,false,{}});
    geometry.tabletopBinding=tabletopProfileBinding(p); p.localization=geometry;
    f.store->stored=p; f.store->acquisition=record;
    f.controller.load(); ASSERT_TRUE(QTest::qWaitFor([&]{return !f.controller.busy();}));
    ASSERT_TRUE(f.controller.draftProfile())<<f.controller.message().toStdString(); f.controller.activate();
    auto frame=std::make_shared<Frame>(); frame->width=p.intrinsics.width; frame->height=p.intrinsics.height;
    frame->strideBytes=frame->width; frame->pixelFormat=PixelFormat::Gray8; frame->sequence=1; frame->capturedAt=MonotonicClock::now();
    frame->pixels=std::make_shared<const std::vector<std::byte>>(static_cast<std::size_t>(frame->width)*frame->height);
    f.controller.receiveFrame(frame); f.controller.freezeBoard(); ASSERT_TRUE(QTest::qWaitFor([&]{return !f.controller.busy();}));
    ASSERT_TRUE(f.controller.canVerify()); const auto original=serializeWorkspaceAcquisition(*record);
    f.controller.verify(); ASSERT_TRUE(QTest::qWaitFor([&]{return !f.controller.busy();}));
    EXPECT_TRUE(f.controller.message().startsWith("Independent check RMS"))<<f.controller.message().toStdString();
    EXPECT_EQ(serializeWorkspaceProfile(*f.controller.draftProfile()),serializeWorkspaceProfile(p));
    EXPECT_EQ(serializeWorkspaceProfile(*f.controller.profile()),serializeWorkspaceProfile(p));
    EXPECT_EQ(serializeWorkspaceAcquisition(*f.controller.draftAcquisition()),original);
}
