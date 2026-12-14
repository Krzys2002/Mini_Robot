#include "calibration/OpenCvExtrinsicsSolver.hpp"
#include "calibration/WorkspaceProfile.hpp"
#include <opencv2/core/version.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/geometry/3d.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif
#include <algorithm>
#include <cmath>

namespace micro_robot {
namespace {
struct PoseFit {
    ElevatedLocalization pose;
    double rmsPixels;
};
constexpr auto NoPhysicalPose = "No above-table camera solution with positive-depth reference rays. Check axes/point labels and surface height.";

std::optional<PoseFit> fitCameraPose(const WorkspaceCalibrationProfile& profile, const ExtrinsicSurvey& survey) {
    std::vector<cv::Point3d> object;
    std::vector<cv::Point2d> image;
    std::optional<double> plane; bool parallel=true;
    for(const auto& p:survey.references) if(!p.check) { const double z=p.heightMeters.value_or(survey.surfaceHeightMeters); if(plane && z!=*plane) parallel=false; else if(!plane) plane=z; }
    for (const auto& p:survey.references) if (!p.check) {
        // Solve on canonical z=0, then translate the measured surface back to world z.
        object.emplace_back(p.world.x.value,p.world.y.value,parallel?0:p.heightMeters.value_or(survey.surfaceHeightMeters));
        image.emplace_back(p.image.u,p.image.v);
    }
    const auto& k=profile.intrinsics.cameraMatrix;
    cv::Mat camera(3,3,CV_64F,const_cast<double*>(k.data()));
    std::vector<cv::Mat> rotations,translations;
    // Native pixels were already undistorted; never apply distortion twice.
    cv::solvePnPGeneric(object,image,camera,cv::noArray(),rotations,translations,false,parallel?cv::SOLVEPNP_IPPE:cv::SOLVEPNP_SQPNP);
    std::vector<PoseFit> candidates;
    for (std::size_t i=0;i<rotations.size();++i) {
        ElevatedLocalization e;
        cv::Mat rotation; cv::Rodrigues(rotations[i],rotation);
        for (std::size_t j=0;j<e.worldToCamera.size();++j) e.worldToCamera[j]=rotation.ptr<double>()[j];
        for (std::size_t j=0;j<e.translationMeters.size();++j) e.translationMeters[j]=translations[i].ptr<double>()[j];
        for (std::size_t j=0;j<3;++j) e.translationMeters[j]-=e.worldToCamera[j*3+2]*(parallel?*plane:0);
        const auto centre=cameraWorldPosition(e);
        if (!centre || (*centre)[2]<=survey.surfaceHeightMeters+RayTolerance) continue;
        double squares=0; bool supported=true;
        for (const auto& p:survey.references) {
            const double height = p.heightMeters.value_or(survey.surfaceHeightMeters);
            const auto projected=projectReference(e,profile.intrinsics,p.world,height);
            if (!projected || !intersectTagPlane(e,profile.intrinsics,p.image,height)) { supported=false; break; }
            if (!p.check) squares+=std::pow(projected->u-p.image.u,2)+std::pow(projected->v-p.image.v,2);
        }
        const double rms=std::sqrt(squares/static_cast<double>(object.size()));
        if (supported && std::isfinite(rms)) candidates.push_back({std::move(e),rms});
    }
    if (candidates.empty()) return {};
    std::sort(candidates.begin(),candidates.end(),[](const auto& a,const auto& b){return a.rmsPixels<b.rmsPixels;});
    auto result=std::move(candidates.front());
    if (candidates.size()>1) result.pose.alternativeGapPixels=candidates[1].rmsPixels-result.rmsPixels;
    return result;
}
}

ExtrinsicSolveOutcome OpenCvExtrinsicsSolver::solve(const WorkspaceCalibrationProfile& profile, const ExtrinsicSolveInput& input) {
    if (auto error=validateWorkspaceCalibrationProfile(profile); !error.empty()) return {{},error};
    if (!profile.homography) return {{},"Calculate/load a tabletop profile before estimating extrinsics."};
    if (auto error=validateExtrinsicSurvey(input.survey,profile.intrinsics); !error.empty()) return {{},error};
    if (auto error=validateRobotMounts(input.mounts); !error.empty()) return {{},error};
    if (input.revision.empty() || input.revision.size()>MaximumGeometryNoteBytes) return {{},"A new calibration revision is required."};
    try {
        auto fit=fitCameraPose(profile,input.survey);
        if (!fit) return {{},NoPhysicalPose};
        auto& result=fit->pose;
        result.revision=input.revision;
        result.tabletopBinding=tabletopProfileBinding(profile);
        result.survey=input.survey;
        result.mounts=input.mounts;
        if (auto error=validateElevatedLocalization(result,profile); !error.empty()) return {{},error};
        return {std::move(result),{}};
    } catch (const std::exception& e) { return {{},e.what()}; }
}
CameraPositionOutcome OpenCvExtrinsicsSolver::estimateCameraPosition(const WorkspaceCalibrationProfile& profile, ExtrinsicSurvey survey) {
    if (auto error=validateWorkspaceCalibrationProfile(profile); !error.empty()) return {{},error};
    if (!profile.homography) return {{},"Calculate/load a tabletop profile before estimating camera position."};
    if (auto error=validateCameraSurveyFit(survey,profile.intrinsics); !error.empty()) return {{},error};
    std::erase_if(survey.references, [](const auto& point) { return point.check; });
    try {
        const auto fit=fitCameraPose(profile,survey);
        if (!fit) return {{},NoPhysicalPose};
        if (fit->pose.alternativeGapPixels && *fit->pose.alternativeGapPixels<MinimumPoseSeparationPixels)
            return {{},"Planar camera pose is ambiguous. Spread Fit points across the workspace and verify point pairings."};
        const auto position=cameraWorldPosition(fit->pose);
        if (!position) return {{},NoPhysicalPose};
        return {CameraPositionEstimate{*position,fit->rmsPixels},{}};
    } catch (const std::exception& e) { return {{},e.what()}; }
}
} // namespace micro_robot
