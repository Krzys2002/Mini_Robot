#include "calibration/WorkspaceAcquisition.hpp"
#include "calibration/WorkspaceProfile.hpp"
#include "HomographyFixtures.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <numbers>
using namespace micro_robot;
using namespace micro_robot::test;
namespace {
WorkspaceBoardPlacement board()
{
    WorkspaceBoardPlacement p; p.id=1; p.columnAngle=Radians{0}; p.rowDirection=1; p.anchor={Meters{0.2},Meters{0.2}};
    p.frameSequence=12; p.capturedTicksNanoseconds=12345; p.note="measured placement";
    for (int row=0;row<WorkspaceBoardTarget.rows;++row) for (int col=0;col<WorkspaceBoardTarget.columns;++col) {
        p.detected.push_back({100.0+col*20,100.0+row*20}); p.included.push_back(true);
    }
    return p;
}
}
TEST(WorkspaceAcquisitionTest, ExplicitAnchorOrientationAndReversalsDetermineEveryPair)
{
    auto p=board(); p.anchorIndex=13; p.columnAngle=Radians{std::numbers::pi/2}; p.rowDirection=-1;
    auto result=generateWorkspaceBoard(p);
    ASSERT_TRUE(result.error.empty())<<result.error; ASSERT_EQ(result.points.size(),54);
    EXPECT_DOUBLE_EQ(result.points[13].world.x.value,0.2);
    EXPECT_DOUBLE_EQ(result.points[13].world.y.value,0.2);
    EXPECT_NEAR(result.points[14].world.y.value,0.225,1e-14);
    EXPECT_NEAR(result.points[22].world.x.value,0.225,1e-14);
    const auto original=result.points[0].image;
    p.reverseColumns=true; p.reverseRows=true;
    result=generateWorkspaceBoard(p);
    ASSERT_TRUE(result.error.empty());
    EXPECT_DOUBLE_EQ(result.points[53].image.u,original.u);
    EXPECT_DOUBLE_EQ(result.points[53].image.v,original.v);
    p.rowDirection=0; EXPECT_FALSE(generateWorkspaceBoard(p).error.empty());
    p=board(); p.detected.pop_back(); EXPECT_FALSE(generateWorkspaceBoard(p).error.empty());
    p=board(); p.anchorIndex=54; EXPECT_FALSE(generateWorkspaceBoard(p).error.empty());
    p=board(); p.detected[1]=p.detected[0]; EXPECT_FALSE(generateWorkspaceBoard(p).error.empty());
    p=board(); for (auto& pixel:p.detected) pixel.v=pixel.u;
    EXPECT_FALSE(generateWorkspaceBoard(p).error.empty());
    p=board(); p.columnAngle=Radians{std::numeric_limits<double>::quiet_NaN()};
    EXPECT_FALSE(generateWorkspaceBoard(p).error.empty());
}
TEST(WorkspaceAcquisitionTest, SurveyReuseChoosesOneRetainedPointAndRequiresAnIndependentCheckAnchor)
{
    auto input = homographyInput();
    WorkspaceAcquisitionRecord record{"survey", input.profile, {}, {}};
    std::uint64_t nextId = 1;
    auto addPlacement = [&](bool check, bool measured) {
        auto placement = board();
        placement.id = record.placements.size() + 1;
        placement.frameSequence = placement.id;
        placement.anchorIndex = 3;
        placement.included.assign(placement.detected.size(), false);
        if (measured) {
            placement.surfaceElevationMeters = .005;
            placement.elevationMethod = "Measured with height gauge";
        }
        for (const auto index : {6U, 3U, 2U}) {
            placement.included[index] = true;
            record.references.push_back({nextId++, generateWorkspaceBoard(placement).points[index], check, false,
                WorkspaceBoardSource{placement.id, index}});
        }
        record.placements.push_back(std::move(placement));
    };
    addPlacement(false, true);
    addPlacement(true, true);
    addPlacement(false, false);
    addPlacement(true, true);
    record.placements.back().relativeReferenceId = 1;
    auto points = tabletopSurveyCandidates(record);
    ASSERT_EQ(points.size(), 2U);
    EXPECT_FALSE(points[0].check);
    EXPECT_EQ(points[0].image.u, record.references[2].point.image.u);
    EXPECT_TRUE(points[1].check);
    EXPECT_EQ(points[1].image.u, record.references[4].point.image.u);
    EXPECT_EQ(points[1].heightMeters, .005);

    const auto withSharedHeight = tabletopSurveyCandidates(record, .012);
    ASSERT_EQ(withSharedHeight.size(), 3U);
    EXPECT_EQ(withSharedHeight[0].heightMeters, .005);
    EXPECT_EQ(withSharedHeight[1].heightMeters, .005);
    EXPECT_TRUE(withSharedHeight[1].check);
    EXPECT_EQ(withSharedHeight[2].heightMeters, .012);
    EXPECT_FALSE(withSharedHeight[2].check);
    EXPECT_FALSE(record.placements[2].surfaceElevationMeters);
    EXPECT_EQ(tabletopSurveyCandidates(record, -.012).size(), 2U);

    // A Check candidate from a mixed role placement is held back even if its own corner is labelled Check.
    record.references[3].check = false;
    points = tabletopSurveyCandidates(record);
    ASSERT_EQ(points.size(), 2U);
    EXPECT_FALSE(points[1].check);
    EXPECT_EQ(points[1].image.u, record.references[3].point.image.u);

    record.references[3].check = true;
    record.references[4].point.world.x.value += .001;
    EXPECT_EQ(tabletopSurveyCandidates(record).size(), 1U);
    // Two groups recorded from the exact same frame cannot independently provide Fit and Check.
    record.placements[1].frameSequence = record.placements[0].frameSequence;
    EXPECT_TRUE(tabletopSurveyCandidates(record).empty());
}
TEST(WorkspaceAcquisitionTest, SurveyImportPrioritizesZeroHeightCornersAndLimitsEachRole)
{
    auto profile = homographyInput().profile;
    profile.boundary = WorkspaceBoundary{{{50, 50}, {800, 50}, {800, 530}, {50, 530}}};
    std::vector<ExtrinsicReference> candidates;
    for (bool check : {false, true}) {
        for (int i = 0; i < 10; ++i) {
            const auto y = check ? .2 : .1;
            candidates.push_back({{100.0 + i * 10, y * 1000}, {Meters{.02 * i}, Meters{y}}, check, .012});
        }
    }
    constexpr std::uint32_t seed = 42;
    const auto selection = selectTabletopSurveyImport(profile, candidates, {}, .012, seed);
    const auto repeated = selectTabletopSurveyImport(profile, candidates, {}, .012, seed);
    ASSERT_EQ(repeated.points.size(), selection.points.size());
    for (std::size_t i = 0; i < selection.points.size(); ++i) {
        EXPECT_DOUBLE_EQ(repeated.points[i].image.u, selection.points[i].image.u);
        EXPECT_DOUBLE_EQ(repeated.points[i].image.v, selection.points[i].image.v);
    }
    ASSERT_EQ(selection.boundaryCount, WorkspaceCornerCount);
    ASSERT_EQ(selection.points.size(), 12U);
    const auto corners = workspaceCorners(profile.bounds);
    for (std::size_t i = 0; i < corners.size(); ++i) {
        EXPECT_FALSE(selection.points[i].check);
        EXPECT_EQ(selection.points[i].heightMeters, 0.0);
        EXPECT_DOUBLE_EQ(selection.points[i].world.x.value, corners[i].x.value);
        EXPECT_DOUBLE_EQ(selection.points[i].world.y.value, corners[i].y.value);
        EXPECT_DOUBLE_EQ(selection.points[i].image.u, (*profile.boundary)[i].u);
        EXPECT_DOUBLE_EQ(selection.points[i].image.v, (*profile.boundary)[i].v);
    }
    for (std::size_t i = 4; i < selection.points.size(); ++i) {
        EXPECT_EQ(selection.points[i].check, i >= 6);
        EXPECT_EQ(selection.points[i].heightMeters, .012);
        for (std::size_t j = 0; j < i; ++j)
            EXPECT_FALSE(sameExtrinsicLocation(selection.points[i], selection.points[j], .012));
    }
    for (std::size_t i = 0; i < 4; ++i)
        EXPECT_DOUBLE_EQ(selection.points[6 + i].image.u, candidates[10 + i].image.u);
    EXPECT_TRUE(selectTabletopSurveyImport(profile, candidates, selection.points, .012).points.empty());
}

TEST(WorkspaceAcquisitionTest, SurveyImportHoldsOutWholeMeasuredCapturesAndPreservesTheirRolesOnReimport)
{
    WorkspaceAcquisitionRecord record{"survey", homographyInput().profile, {}, {}};
    std::uint64_t referenceId = 1;
    for (int index = 0; index < 5; ++index) {
        auto placement = board();
        placement.id = placement.frameSequence = index + 1;
        placement.anchor = {Meters{.15 * index}, Meters{.1}};
        for (auto& pixel : placement.detected) pixel.u += index * 190;
        placement.included.assign(placement.detected.size(), false);
        const auto generated = generateWorkspaceBoard(placement, record.profile.bounds);
        ASSERT_TRUE(generated.error.empty());
        for (const auto corner : {0U, 8U, 45U, 53U}) {
            placement.included[corner] = true;
            record.references.push_back({referenceId++, generated.points[corner], false, false,
                WorkspaceBoardSource{placement.id, corner}});
        }
        record.placements.push_back(std::move(placement));
    }

    const auto fitCandidates = tabletopSurveyCandidates(record, .012);
    ASSERT_EQ(fitCandidates.size(), 5U);
    const std::vector<ExtrinsicReference> fit{fitCandidates[0], fitCandidates[1]};
    EXPECT_TRUE(tabletopSurveyHeldOutCandidates(record, {}, fit).empty());
    const auto checkCandidates = tabletopSurveyHeldOutCandidates(record, .012, fit);
    ASSERT_EQ(checkCandidates.size(), 9U);
    EXPECT_TRUE(std::all_of(checkCandidates.begin(), checkCandidates.end(), [](const auto& point) {
        return point.check && point.heightMeters == .012 && point.image.u >= 480;
    }));
    const auto selected = selectTabletopSurveyImport(record.profile, checkCandidates, fit, .012);
    ASSERT_EQ(selected.points.size(), 6U);
    const auto remainingFit = tabletopSurveyCandidates(record, .012, selected.points);
    EXPECT_LE(remainingFit.size(), 3U);
    EXPECT_TRUE(std::none_of(record.references.begin(), record.references.end(), [](const auto& point) { return point.check; }));

    // A corrected pixel is still linked to its original Fit capture.
    record.references.front().point.image.u += .5;
    auto correctedFit = fit;
    correctedFit.front().image = record.references.front().point.image;
    EXPECT_EQ(tabletopSurveyHeldOutCandidates(record, .012, correctedFit).size(), 9U);

    record.placements[0].relativeReferenceId = 1;
    EXPECT_TRUE(tabletopSurveyHeldOutCandidates(record, .012, correctedFit).empty());
}

TEST(WorkspaceAcquisitionTest, Inclusive1525LocationLatticeUsesReviewedOverlappingPlacements)
{
    auto profile=homographyInput().profile;
    profile.bounds=WorkspaceBounds{Meters{1.5},Meters{0.6}};
    profile.acquisitionId="lattice-record";
    profile.boundary=WorkspaceBoundary{{{50,50},{800,50},{800,530},{50,530}}};
    profile.homography=WorkspaceHomography{{0.002,0,-0.1,0,0.00125,-0.0625,0,0,1}};
    WorkspaceAcquisitionRecord record{profile.acquisitionId,profile,{},{}};
    std::vector<WorkspaceCorrespondence> existing;
    const auto worldCorners=workspaceCorners(profile.bounds);
    std::uint64_t nextId=1;
    for (std::size_t i=0;i<WorkspaceCornerCount;++i) {
        WorkspaceCorrespondence pair{(*profile.boundary)[i],worldCorners[i]}; existing.push_back(pair);
        record.references.push_back({nextId++,pair,false,true,{}});
    }
    for (int y : {0,5,10,15,19}) for (int x : {0,8,16,24,32,40,48,52}) {
        auto p=board(); p.id=record.placements.size()+1;
        p.anchor={Meters{x*0.025},Meters{y*0.025}}; p.detected.clear();
        for (int row=0;row<WorkspaceBoardTarget.rows;++row) for (int col=0;col<WorkspaceBoardTarget.columns;++col)
            p.detected.push_back({50+500*(x+col)*0.025,50+800*(y+row)*0.025});
        auto generated=generateWorkspaceBoard(p,profile.bounds);
        ASSERT_TRUE(generated.error.empty());
        auto assessment=assessWorkspaceReferences(profile,existing,generated.points);
        ASSERT_TRUE(assessment.error.empty())<<assessment.error;
        p.reviewRejections=assessment.candidates;
        for (std::size_t i=0;i<generated.points.size();++i) {
            p.included[i]=assessment.candidates[i]==WorkspaceReferenceRejection::None;
            if (p.included[i]) {
                record.references.push_back({nextId++,generated.points[i],false,false,WorkspaceBoardSource{p.id,i}});
                existing.push_back(generated.points[i]);
            }
        }
        record.placements.push_back(std::move(p));
    }
    ASSERT_EQ(record.placements.size(),40);
    ASSERT_EQ(existing.size(),1525);
    ASSERT_TRUE(validateWorkspaceAcquisition(record).empty())<<validateWorkspaceAcquisition(record);
    record.placements.front().surfaceElevationMeters=0.004;
    record.placements.front().boardThicknessMeters=0.003;
    record.placements.front().backingThicknessMeters=0.001;
    record.placements.front().elevationMethod="caliper survey from tabletop";
    const auto text=serializeWorkspaceAcquisition(record);
    EXPECT_LT(text.size(),MaximumWorkspaceAcquisitionBytes);
    auto restored=parseWorkspaceAcquisition(text);
    ASSERT_TRUE(restored.record)<<restored.error;
    EXPECT_EQ(restored.record->references.size(),1525);
    EXPECT_EQ(restored.record->placements.size(),40);
    EXPECT_EQ(serializeWorkspaceAcquisition(*restored.record),text);
    EXPECT_EQ(restored.record->placements.front().surfaceElevationMeters,0.004);
    auto legacy=text;
    legacy.replace(legacy.find("acquisition 2"),std::string("acquisition 2").size(),"acquisition 1");
    for (auto at=legacy.find(" elevation "); at!=std::string::npos; at=legacy.find(" elevation "))
        legacy.erase(at,legacy.find('\n',at)-at);
    const auto old=parseWorkspaceAcquisition(legacy);
    ASSERT_TRUE(old.record)<<old.error;
    EXPECT_FALSE(old.record->placements.front().surfaceElevationMeters);
    EXPECT_FALSE(old.record->placements.front().boardThicknessMeters);
    auto mismatch=text;
    mismatch.replace(mismatch.find("acquisition 2"),std::string("acquisition 2").size(),"acquisition 1");
    EXPECT_FALSE(parseWorkspaceAcquisition(mismatch).record);
    record.placements.front().elevationMethod.clear();
    EXPECT_FALSE(validateWorkspaceAcquisition(record).empty());
    restored.record->references[4].point.world.x.value+=0.001; // Manual correction retains original placement/detection.
    EXPECT_TRUE(validateWorkspaceAcquisition(*restored.record).empty());
    EXPECT_EQ(restored.record->placements[0].detected.size(),54);
    EXPECT_FALSE(parseWorkspaceAcquisition(text+"garbage").record);
    restored.record->placements[0].included[0]=true; // Inconsistent duplicate-exclusion provenance.
    EXPECT_FALSE(validateWorkspaceAcquisition(*restored.record).empty());
}
TEST(WorkspaceAcquisitionTest, SpatialDuplicateAssessmentChecksNeighbourCellsAndBothDomains)
{
    auto profile=homographyInput().profile;
    const auto p=homographyInput().fitPoints.front();
    auto near=p; near.image.u+=0.5e-8*profile.intrinsics.width;
    near.world={Meters{0.2},Meters{0.2}};
    auto worldDuplicate=p; worldDuplicate.image={500,400};
    auto outside=p; outside.world.x=Meters{-0.01};
    auto result=assessWorkspaceReferences(profile,{p},{near,worldDuplicate,outside});
    ASSERT_TRUE(result.error.empty());
    EXPECT_EQ(result.candidates[0],WorkspaceReferenceRejection::Duplicate);
    EXPECT_EQ(result.candidates[1],WorkspaceReferenceRejection::Duplicate);
    EXPECT_EQ(result.candidates[2],WorkspaceReferenceRejection::OutsideDomain);
}

TEST(WorkspaceAcquisitionTest, VersionTwoProfilesKeepTheirFrameWithoutInventedProvenance)
{
    auto p=homographyInput().profile; p.homography=knownHomography();
    p.bounds=WorkspaceBounds{Meters{1},Meters{0.6},{Meters{-0.5},Meters{-0.3}}};
    auto text=serializeWorkspaceProfile(p);
    text.replace(text.find("workspace 3"),std::string("workspace 3").size(),"workspace 2");
    const auto begin=text.find("acquisition "); text.erase(begin,text.find('\n',begin)-begin+1);
    const auto migrated=parseWorkspaceProfile(text); ASSERT_TRUE(migrated.profile)<<migrated.error;
    EXPECT_TRUE(migrated.profile->bounds==p.bounds);
    EXPECT_EQ(migrated.profile->homography->imageToWorld,p.homography->imageToWorld);
    EXPECT_TRUE(migrated.profile->acquisitionId.empty());
    EXPECT_EQ(migrated.profile->version,WorkspaceCalibrationProfileVersion);
}
TEST(WorkspaceAcquisitionTest, RelativeAnchorSnapshotAndBoundsRoundoffAreExplicit)
{
    auto p=board(); p.anchor={Meters{0},Meters{0.47500000000000003}};
    const WorkspaceBounds bounds{Meters{1.5},Meters{0.6}};
    const auto generated=generateWorkspaceBoard(p,bounds); ASSERT_TRUE(generated.error.empty());
    EXPECT_DOUBLE_EQ(generated.points.back().world.y.value,0.6);
    p.anchor.y.value+=0.0001;
    const auto outside=generateWorkspaceBoard(p,bounds); ASSERT_TRUE(outside.error.empty());
    EXPECT_FALSE(bounds.contains(outside.points.back().world)); // No physical clamping.
    EXPECT_FALSE(parseWorkspaceAcquisition(std::string(MaximumWorkspaceAcquisitionBytes+1,'x')).record);
    EXPECT_FALSE(parseWorkspaceAcquisition("micro_robot_workspace_acquisition 99").record);
}

TEST(WorkspaceAcquisitionTest, RejectsMalformedIdentifiersCountsAndMismatchedBindings)
{
    auto input=homographyInput(); auto p=input.profile; p.acquisitionId="record"; p.homography=knownHomography();
    WorkspaceAcquisitionRecord record{p.acquisitionId,p,{},{}};
    std::uint64_t id=1; for (const auto& pair:input.fitPoints) record.references.push_back({id++,pair,false,false,{}});
    const auto text=serializeWorkspaceAcquisition(record);
    auto bad=text; bad.replace(bad.find("reference 1 "),std::string("reference 1 ").size(),"reference -2 ");
    EXPECT_FALSE(parseWorkspaceAcquisition(bad).record);
    bad=text; bad.replace(bad.find("references 4"),std::string("references 4").size(),"references 999999999999999999999");
    EXPECT_FALSE(parseWorkspaceAcquisition(bad).record);
    record.id="different"; EXPECT_FALSE(validateWorkspaceAcquisition(record).empty());
    record.id=p.acquisitionId; record.placements.resize(MaximumWorkspacePlacements+1);
    EXPECT_FALSE(validateWorkspaceAcquisition(record).empty());
}
