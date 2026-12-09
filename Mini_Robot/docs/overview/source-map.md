# Source and documentation map

This map describes the implemented source tree. Planning catalogs and archived
reports are scope/history, not evidence that future modules are present.

| Source file | Behavior guide |
| --- | --- |
| [src/calibration/ReferenceMarkers.hpp](../../src/calibration/ReferenceMarkers.hpp) | [Surveyed references and placement consistency](reference-markers.md) |
| [src/calibration/ReferenceMarkers.cpp](../../src/calibration/ReferenceMarkers.cpp) | [Surveyed references and placement consistency](reference-markers.md) |
| [src/calibration/ReferencePersistence.cpp](../../src/calibration/ReferencePersistence.cpp) | [Surveyed references and placement consistency](reference-markers.md) |
| [src/vision/OpenCvReferenceMarkers.cpp](../../src/vision/OpenCvReferenceMarkers.cpp) | [Surveyed references and placement consistency](reference-markers.md) |
| [src/app/WorkspaceReferenceController.cpp](../../src/app/WorkspaceReferenceController.cpp) | [Surveyed references and placement consistency](reference-markers.md) |
| [src/ui/ReferenceMarkersDialog.cpp](../../src/ui/ReferenceMarkersDialog.cpp) | [Surveyed references and placement consistency](reference-markers.md) |
| [src/calibration/ElevatedLocalization.hpp](../../src/calibration/ElevatedLocalization.hpp) | [Elevated tag / axle-body localization](elevated-localization.md) |
| [src/calibration/ElevatedLocalization.cpp](../../src/calibration/ElevatedLocalization.cpp) | [Elevated tag / axle-body localization](elevated-localization.md) |
| [src/calibration/OpenCvExtrinsicsSolver.hpp](../../src/calibration/OpenCvExtrinsicsSolver.hpp) | [Elevated tag / axle-body localization](elevated-localization.md) |
| [src/calibration/OpenCvExtrinsicsSolver.cpp](../../src/calibration/OpenCvExtrinsicsSolver.cpp) | [Elevated tag / axle-body localization](elevated-localization.md) |
| [src/app/WorkspaceLocalizationController.cpp](../../src/app/WorkspaceLocalizationController.cpp) | [Elevated tag / axle-body localization](elevated-localization.md) |
| [src/ui/ElevatedLocalizationDialog.cpp](../../src/ui/ElevatedLocalizationDialog.cpp) | [Elevated tag / axle-body localization](elevated-localization.md) |
| [src/app/CameraSelectionController.cpp](../../src/app/CameraSelectionController.cpp) | [Camera selection](camera-selection.md) |
| [src/app/CameraSelectionController.hpp](../../src/app/CameraSelectionController.hpp) | [Camera selection](camera-selection.md) |
| [src/app/Info.plist.in](../../src/app/Info.plist.in) | [macOS discovery metadata](camera-discovery.md#macos-and-verification) |
| [src/app/DesktopController.cpp](../../src/app/DesktopController.cpp) | [app](desktop-demo.md) |
| [src/app/DesktopController.hpp](../../src/app/DesktopController.hpp) | [app](desktop-demo.md) |
| [src/app/LiveVisualController.hpp](../../src/app/LiveVisualController.hpp) | [Live visual coordination](live-visual-control.md) |
| [src/app/LiveVisualController.cpp](../../src/app/LiveVisualController.cpp) | [Live visual coordination](live-visual-control.md) |
| [src/app/ControlTraceWriter.hpp](../../src/app/ControlTraceWriter.hpp) | [Bounded trace logging](live-visual-control.md#per-run-experiment-export) |
| [src/app/ControlTraceWriter.cpp](../../src/app/ControlTraceWriter.cpp) | [Bounded trace logging](live-visual-control.md#per-run-experiment-export) |
| [src/ui/VisualControlPanel.hpp](../../src/ui/VisualControlPanel.hpp) | [Target/status presentation](live-visual-control.md) |
| [src/ui/VisualControlPanel.cpp](../../src/ui/VisualControlPanel.cpp) | [Target/status presentation](live-visual-control.md) |
| [src/app/ObstacleEditorController.hpp](../../src/app/ObstacleEditorController.hpp), [ObstacleEditorController.cpp](../../src/app/ObstacleEditorController.cpp) | [Obstacle draft ownership, frame sync and save/load](world-model.md#operator-editing) |
| [src/ui/ObstacleEditorPanel.hpp](../../src/ui/ObstacleEditorPanel.hpp), [ObstacleEditorPanel.cpp](../../src/ui/ObstacleEditorPanel.cpp) | [Obstacle tools and top-down world view](world-model.md#operator-editing) |
| [src/planning/MetricPath.hpp](../../src/planning/MetricPath.hpp), [src/planning/MetricPath.cpp](../../src/planning/MetricPath.cpp) | [Metric-only path geometry and editing](live-visual-control.md#metric-path-editing-81) |
| [src/control/PathTrackingController.hpp](../../src/control/PathTrackingController.hpp), [src/control/PathTrackingController.cpp](../../src/control/PathTrackingController.cpp) | [Pure pursuit for a finished drawing](live-visual-control.md#follow-a-finished-path) |
| [src/planning/ClearanceField.hpp](../../src/planning/ClearanceField.hpp), [ClearanceField.cpp](../../src/planning/ClearanceField.cpp) | [Robot footprint, conservative clearance field and inflated grid](clearance.md) |
| [src/planning/CollisionChecker.hpp](../../src/planning/CollisionChecker.hpp), [CollisionChecker.cpp](../../src/planning/CollisionChecker.cpp) | [Shared point, segment and arc collision rule](clearance.md#collision-checker) |
| [src/planning/PlanningMap.hpp](../../src/planning/PlanningMap.hpp), [PlanningMap.cpp](../../src/planning/PlanningMap.cpp) | [Immutable planning map and its key](clearance.md#planning-map-publication) |
| [src/app/PlanningMapController.hpp](../../src/app/PlanningMapController.hpp), [PlanningMapController.cpp](../../src/app/PlanningMapController.cpp) | `micro_robot_desktop_controller`: [coalescing map-build worker](clearance.md#planning-map-publication) |
| [src/vision/ObstacleDetection.hpp](../../src/vision/ObstacleDetection.hpp), [BackgroundDifferenceDetector.hpp](../../src/vision/BackgroundDifferenceDetector.hpp), [BackgroundDifferenceDetector.cpp](../../src/vision/BackgroundDifferenceDetector.cpp) | [Empty-table background segmentation](obstacle-detection.md#segmentation-94a) |
| [src/vision/CellLabelMap.hpp](../../src/vision/CellLabelMap.hpp), [CellLabelMap.cpp](../../src/vision/CellLabelMap.cpp), [src/calibration/TabletopProjection.hpp](../../src/calibration/TabletopProjection.hpp), [TabletopProjection.cpp](../../src/calibration/TabletopProjection.cpp) | [Pixel-to-cell projection](obstacle-detection.md#pixel-to-cell-projection-94b) |
| [src/vision/ObstacleObservation.hpp](../../src/vision/ObstacleObservation.hpp), [CameraCellEvidence.hpp](../../src/vision/CameraCellEvidence.hpp), [CameraCellEvidence.cpp](../../src/vision/CameraCellEvidence.cpp) | [Cell evidence, observations and robot masking](obstacle-detection.md#cell-evidence) |
| [src/world/ObstacleContours.hpp](../../src/world/ObstacleContours.hpp), [ObstacleContours.cpp](../../src/world/ObstacleContours.cpp) | [Derived world contours](obstacle-detection.md#derived-world-contours-94d) |
| [src/tracking/ObstacleTracker.hpp](../../src/tracking/ObstacleTracker.hpp), [ObstacleTracker.cpp](../../src/tracking/ObstacleTracker.cpp), [src/world/DetectedOccupancy.hpp](../../src/world/DetectedOccupancy.hpp) | `micro_robot_obstacle_tracking`: [exact temporal obstacle filter](obstacle-detection.md#temporal-persistence-95a) |
| [src/world/RobotBody.hpp](../../src/world/RobotBody.hpp), [src/tracking/RobotMasking.hpp](../../src/tracking/RobotMasking.hpp), [RobotMasking.cpp](../../src/tracking/RobotMasking.cpp) | `micro_robot_obstacle_tracking`: [matched-frame robot masks](obstacle-detection.md#matched-frame-masks) |
| [src/planning/RobotKeepOuts.hpp](../../src/planning/RobotKeepOuts.hpp), [RobotKeepOuts.cpp](../../src/planning/RobotKeepOuts.cpp) | `micro_robot_planning`: [robot keep-out discs and their release](obstacle-detection.md#keep-out-discs) |
| [src/app/RobotKeepOutController.hpp](../../src/app/RobotKeepOutController.hpp), [RobotKeepOutController.cpp](../../src/app/RobotKeepOutController.cpp), [src/ui/RobotKeepOutPanel.hpp](../../src/ui/RobotKeepOutPanel.hpp), [RobotKeepOutPanel.cpp](../../src/ui/RobotKeepOutPanel.cpp) | `micro_robot_desktop_controller`/`micro_robot_ui`: [keep-out service and diagnostics](obstacle-detection.md#diagnostics) |
| [src/app/ObstacleDetectionController.hpp](../../src/app/ObstacleDetectionController.hpp), [ObstacleDetectionController.cpp](../../src/app/ObstacleDetectionController.cpp), [src/ui/ObstacleDetectionPanel.hpp](../../src/ui/ObstacleDetectionPanel.hpp), [ObstacleDetectionPanel.cpp](../../src/ui/ObstacleDetectionPanel.cpp) | `micro_robot_desktop_controller`/`micro_robot_ui`: [detection worker and diagnostics](obstacle-detection.md#worker-generations-and-diagnostics-94c) |
| [src/ui/VisionDebugView.hpp](../../src/ui/VisionDebugView.hpp), [src/ui/VisionDebugView.cpp](../../src/ui/VisionDebugView.cpp) | [Shared preview input mode and raw path overlay](live-visual-control.md#metric-path-editing-81) |
| [src/app/CalibrationController.hpp](../../src/app/CalibrationController.hpp) | [Calibration capture](calibration-capture.md) |
| [src/app/CalibrationController.cpp](../../src/app/CalibrationController.cpp) | [Calibration capture](calibration-capture.md) |
| [src/calibration/CalibrationCapture.hpp](../../src/calibration/CalibrationCapture.hpp) | [Calibration capture](calibration-capture.md) |
| [src/calibration/CalibrationCapture.cpp](../../src/calibration/CalibrationCapture.cpp) | [Calibration capture](calibration-capture.md) |
| [src/calibration/IntrinsicCalibration.hpp](../../src/calibration/IntrinsicCalibration.hpp) | [Intrinsic result and validation](intrinsic-calibration.md) |
| [src/calibration/IntrinsicCalibration.cpp](../../src/calibration/IntrinsicCalibration.cpp) | [Intrinsic result and validation](intrinsic-calibration.md) |
| [src/calibration/OpenCvIntrinsicCalibrationSolver.hpp](../../src/calibration/OpenCvIntrinsicCalibrationSolver.hpp) | [Intrinsic solver](intrinsic-calibration.md) |
| [src/calibration/OpenCvIntrinsicCalibrationSolver.cpp](../../src/calibration/OpenCvIntrinsicCalibrationSolver.cpp) | [Intrinsic solver](intrinsic-calibration.md) |
| [src/calibration/OpenCvCalibrationDetector.hpp](../../src/calibration/OpenCvCalibrationDetector.hpp) | [Calibration capture](calibration-capture.md) |
| [src/calibration/OpenCvCalibrationDetector.cpp](../../src/calibration/OpenCvCalibrationDetector.cpp) | [Calibration capture](calibration-capture.md) |
| [src/calibration/CalibrationCornerTracker.hpp](../../src/calibration/CalibrationCornerTracker.hpp) | [Live preview modes](calibration-capture.md#live-preview-processing-policy) |
| [src/calibration/OpenCvCalibrationCornerTracker.hpp](../../src/calibration/OpenCvCalibrationCornerTracker.hpp) | [Live preview modes](calibration-capture.md#live-preview-processing-policy) |
| [src/calibration/OpenCvCalibrationCornerTracker.cpp](../../src/calibration/OpenCvCalibrationCornerTracker.cpp) | [Live preview modes](calibration-capture.md#live-preview-processing-policy) |
| [src/ui/CalibrationWizard.hpp](../../src/ui/CalibrationWizard.hpp) | [Calibration capture](calibration-capture.md) |
| [src/ui/CalibrationWizard.cpp](../../src/ui/CalibrationWizard.cpp) | [Calibration capture](calibration-capture.md) |
| [src/app/main.cpp](../../src/app/main.cpp) | [app](desktop-demo.md) |
| [src/camera/CameraSelection.cpp](../../src/camera/CameraSelection.cpp) | [Selection rules](camera-selection.md#architecture-and-api) |
| [src/camera/CameraSelection.hpp](../../src/camera/CameraSelection.hpp) | [Selection rules](camera-selection.md#architecture-and-api) |
| [src/camera/CameraTypes.hpp](../../src/camera/CameraTypes.hpp) | [camera](camera-source.md) |
| [src/camera/ICameraSource.hpp](../../src/camera/ICameraSource.hpp) | [camera](camera-source.md) |
| [src/camera/ICameraDeviceDiscovery.hpp](../../src/camera/ICameraDeviceDiscovery.hpp) | [Discovery contract](camera-discovery.md) |
| [src/camera/ICameraSourceFactory.hpp](../../src/camera/ICameraSourceFactory.hpp) | [Source factory](camera-selection.md#architecture-and-api) |
| [src/camera/QtCameraSource.hpp](../../src/camera/QtCameraSource.hpp) | [Native camera streaming](camera-streaming.md) |
| [src/camera/QtCameraSource.cpp](../../src/camera/QtCameraSource.cpp) | [Native camera streaming](camera-streaming.md) |
| [src/camera/QtCameraDeviceDiscovery.cpp](../../src/camera/QtCameraDeviceDiscovery.cpp) | [Qt discovery adapter](camera-discovery.md) |
| [src/camera/QtCameraDeviceDiscovery.hpp](../../src/camera/QtCameraDeviceDiscovery.hpp) | [Qt discovery adapter](camera-discovery.md) |
| [src/camera/V4l2Device.hpp](../../src/camera/V4l2Device.hpp) | [Linux discovery](camera-backends.md#linux-discovery) |
| [src/camera/V4l2Device.cpp](../../src/camera/V4l2Device.cpp) | [Linux discovery](camera-backends.md#linux-discovery) |
| [src/camera/V4l2CameraDeviceDiscovery.hpp](../../src/camera/V4l2CameraDeviceDiscovery.hpp) | [Linux discovery](camera-backends.md#linux-discovery) |
| [src/camera/V4l2CameraDeviceDiscovery.cpp](../../src/camera/V4l2CameraDeviceDiscovery.cpp) | [Linux discovery](camera-backends.md#linux-discovery) |
| [src/camera/V4l2CameraSource.hpp](../../src/camera/V4l2CameraSource.hpp) | [Linux capture](camera-backends.md#linux-capture-and-failures) |
| [src/camera/V4l2CameraSource.cpp](../../src/camera/V4l2CameraSource.cpp) | [Linux capture](camera-backends.md#linux-capture-and-failures) |
| [src/camera/RecordedVideoSource.cpp](../../src/camera/RecordedVideoSource.cpp) | [Replay adapter](recorded-video.md) |
| [src/camera/RecordedVideoSource.hpp](../../src/camera/RecordedVideoSource.hpp) | [Replay configuration and driving](recorded-video.md) |
| [src/common/Angle.hpp](../../src/common/Angle.hpp) | [Angle normalization](../vision/robot-observation.md#center-and-provisional-image-space-heading) |
| [src/common/Pose2D.hpp](../../src/common/Pose2D.hpp) | [common](architecture.md#domain-conventions) |
| [src/common/RobotId.hpp](../../src/common/RobotId.hpp) | [common](architecture.md#domain-conventions) |
| [src/common/Time.hpp](../../src/common/Time.hpp) | [common](architecture.md#domain-conventions) |
| [src/common/Types.hpp](../../src/common/Types.hpp) | [common](architecture.md#domain-conventions) |
| [src/common/Units.hpp](../../src/common/Units.hpp) | [common](architecture.md#domain-conventions) |
| [src/control/DifferentialDrive.hpp](../../src/control/DifferentialDrive.hpp) | [Differential-drive model](differential-drive.md) |
| [src/control/DifferentialDrive.cpp](../../src/control/DifferentialDrive.cpp) | [Differential-drive model](differential-drive.md) |
| [src/control/IController.hpp](../../src/control/IController.hpp) | [Supervisory controller boundary](supervisory-control.md) |
| [src/control/ControlLoop.hpp](../../src/control/ControlLoop.hpp) | [Supervisory control service](supervisory-control.md) |
| [src/control/ControlLoop.cpp](../../src/control/ControlLoop.cpp) | [Supervisory control service](supervisory-control.md) |
| [src/control/GoalPointController.hpp](../../src/control/GoalPointController.hpp) | [Goal-point controller](goal-point-controller.md) |
| [src/control/GoalPointController.cpp](../../src/control/GoalPointController.cpp) | [Goal-point controller](goal-point-controller.md) |
| [src/app/QtControlLoopScheduler.hpp](../../src/app/QtControlLoopScheduler.hpp) | [Qt control scheduler](supervisory-control.md#qt-adapter-and-observability) |
| [src/app/QtControlLoopScheduler.cpp](../../src/app/QtControlLoopScheduler.cpp) | [Qt control scheduler](supervisory-control.md#qt-adapter-and-observability) |
| [src/infrastructure/configuration/ApplicationConfig.hpp](../../src/infrastructure/configuration/ApplicationConfig.hpp) | [configuration](configuration.md) |
| [src/infrastructure/configuration/ConfigLoader.cpp](../../src/infrastructure/configuration/ConfigLoader.cpp) | [configuration](configuration.md) |
| [src/infrastructure/configuration/ConfigLoader.hpp](../../src/infrastructure/configuration/ConfigLoader.hpp) | [configuration](configuration.md) |
| [src/infrastructure/logging/LogRecord.hpp](../../src/infrastructure/logging/LogRecord.hpp) | [logging](logging.md) |
| [src/infrastructure/logging/LogSinks.cpp](../../src/infrastructure/logging/LogSinks.cpp) | [logging](logging.md) |
| [src/infrastructure/logging/LogSinks.hpp](../../src/infrastructure/logging/LogSinks.hpp) | [logging](logging.md) |
| [src/infrastructure/logging/Logger.cpp](../../src/infrastructure/logging/Logger.cpp) | [logging](logging.md) |
| [src/infrastructure/logging/Logger.hpp](../../src/infrastructure/logging/Logger.hpp) | [logging](logging.md) |
| [src/simulation/FakeCameraSource.cpp](../../src/simulation/FakeCameraSource.cpp) | [simulation](simulation.md) |
| [src/simulation/FakeCameraSource.hpp](../../src/simulation/FakeCameraSource.hpp) | [simulation](simulation.md) |
| [src/simulation/FakeCameraSourceFactory.cpp](../../src/simulation/FakeCameraSourceFactory.cpp) | [Stand-in capture backend](camera-selection.md#stand-in-capture-backend) |
| [src/simulation/FakeCameraSourceFactory.hpp](../../src/simulation/FakeCameraSourceFactory.hpp) | [Stand-in capture backend](camera-selection.md#stand-in-capture-backend) |
| [src/simulation/SimulationTransport.cpp](../../src/simulation/SimulationTransport.cpp) | [simulation](simulation.md) |
| [src/simulation/SimulationTransport.hpp](../../src/simulation/SimulationTransport.hpp) | [simulation](simulation.md) |
| [src/transport/IRobotDiscovery.hpp](../../src/transport/IRobotDiscovery.hpp) | [robot discovery](robot-communication.md#robot-discovery) |
| [src/transport/IRobotTransport.hpp](../../src/transport/IRobotTransport.hpp) | [transport](transport.md) |
| [src/transport/TransportTypes.hpp](../../src/transport/TransportTypes.hpp) | [transport](transport.md) |
| [src/transport/ble/BleTypes.hpp](../../src/transport/ble/BleTypes.hpp), [BleTypes.cpp](../../src/transport/ble/BleTypes.cpp) | [BLE identity/GATT validation](ble-connection.md) |
| [src/transport/ble/BleProtocol.hpp](../../src/transport/ble/BleProtocol.hpp), [BleProtocol.cpp](../../src/transport/ble/BleProtocol.cpp) | [Qt-free BLE wire codec and receive sequences](ble-messages.md) |
| [src/transport/ble/BleTransportProtocol.cpp](../../src/transport/ble/BleTransportProtocol.cpp) | [Bounded dispatch, telemetry, result correlation and adapter E-stop](ble-messages.md) |
| [src/transport/ble/IBleBackend.hpp](../../src/transport/ble/IBleBackend.hpp) | [Internal asynchronous BLE boundary](ble-connection.md) |
| [src/transport/ble/BleTransport.hpp](../../src/transport/ble/BleTransport.hpp), [BleTransport.cpp](../../src/transport/ble/BleTransport.cpp) | [BLE connection state, discovery and timeout policy](ble-connection.md) |
| [src/transport/ble/QtBleBackend.hpp](../../src/transport/ble/QtBleBackend.hpp), [QtBleBackend.cpp](../../src/transport/ble/QtBleBackend.cpp) | [Native Qt BLE Central adapter](ble-connection.md) |
| [src/ui/MainWindow.cpp](../../src/ui/MainWindow.cpp) | [ui](desktop-demo.md) |
| [src/ui/MainWindow.hpp](../../src/ui/MainWindow.hpp) | [ui](desktop-demo.md) |
| [src/world/Obstacle.hpp](../../src/world/Obstacle.hpp), [Obstacle.cpp](../../src/world/Obstacle.cpp) | [obstacles](world-model.md#obstacles) |
| [src/world/ObstacleMapFile.hpp](../../src/world/ObstacleMapFile.hpp), [ObstacleMapFile.cpp](../../src/world/ObstacleMapFile.cpp) | [obstacle save/load](world-model.md#save-and-load) |
| [src/world/QtObstacleMapStore.hpp](../../src/world/QtObstacleMapStore.hpp), [QtObstacleMapStore.cpp](../../src/world/QtObstacleMapStore.cpp) | `micro_robot_obstacle_store`: [atomic obstacle map storage](world-model.md#save-and-load) |
| [src/world/ObstacleDraft.hpp](../../src/world/ObstacleDraft.hpp), [ObstacleDraft.cpp](../../src/world/ObstacleDraft.cpp) | [obstacle draft tools](world-model.md#operator-editing) |
| [src/world/OccupancyGrid.hpp](../../src/world/OccupancyGrid.hpp), [OccupancyGrid.cpp](../../src/world/OccupancyGrid.cpp) | [occupancy grid layout](world-model.md#occupancy-grid) |
| [src/world/OccupancyMap.hpp](../../src/world/OccupancyMap.hpp), [OccupancyMap.cpp](../../src/world/OccupancyMap.cpp) | [manual occupancy map](world-model.md#occupancy-grid) |
| [src/world/RobotState.hpp](../../src/world/RobotState.hpp) | [world](world-model.md) |
| [src/world/WorldModel.cpp](../../src/world/WorldModel.cpp) | [world](world-model.md) |
| [src/world/WorldModel.hpp](../../src/world/WorldModel.hpp) | [world](world-model.md) |
| [src/world/WorldSnapshot.hpp](../../src/world/WorldSnapshot.hpp) | [world](world-model.md) |
| [src/CMakeLists.txt](../../src/CMakeLists.txt) | [Build targets](../development/build.md) |
| [cmake/MicroRobotBoundaries.cmake](../../cmake/MicroRobotBoundaries.cmake) | [Platform boundaries](platform-boundaries.md#enforcement) |
| [cmake/CheckPlatformBoundary.cmake](../../cmake/CheckPlatformBoundary.cmake) | [Platform boundaries](platform-boundaries.md#enforcement) |

### Vision sources

| Source | Guide |
| --- | --- |
| [src/vision/MarkerDetection.hpp](../../src/vision/MarkerDetection.hpp) | [Observation contract](../vision/apriltag-detection.md#api-and-coordinates) |
| [src/vision/OpenCvAprilTagDetector.hpp](../../src/vision/OpenCvAprilTagDetector.hpp), [OpenCvAprilTagDetector.cpp](../../src/vision/OpenCvAprilTagDetector.cpp) | [OpenCV detector](../vision/apriltag-detection.md#backend-and-resource-limits) |
| [src/vision/RobotObservation.hpp](../../src/vision/RobotObservation.hpp), [RobotObservation.cpp](../../src/vision/RobotObservation.cpp) | [Robot marker observations](../vision/robot-observation.md) |
| [src/app/VisionController.hpp](../../src/app/VisionController.hpp), [VisionController.cpp](../../src/app/VisionController.cpp) | [Bounded worker and lifecycle](../vision/apriltag-detection.md#application-worker-and-use) |

### Localization timing and provenance (#272)

- `common/MeasurementProvenance.hpp` (`micro_robot_common`): receipt/exposure clock metadata and immutable measurement binding.
- `vision/LocalizationMetrics.{hpp,cpp}` and `vision/LocalizationQuality.cpp` (`micro_robot_vision_observation`): bounded owner-thread latency/cadence distributions, unavailable metrics, quality gates and rejection names.
- `app/VisionController` and `app/VisionTracking.hpp`: worker timing, newest-pending counters, exact revision snapshots and applied WorldModel publication accounting. `tracking/RobotTracker` / `world/TrackingState.hpp` retain provenance alongside raw/filtered observation time.
- `ui/VisionDebugView`: sampling/age controls, load toggles and measured diagnostics/paint costs. See [metric definitions](localization-timing.md).

## Target boundaries

| Target | Direct dependencies |
| --- | --- |
| micro_robot_common | C++20 headers only |
| micro_robot_camera_api | micro_robot_common |
| micro_robot_camera_selection | camera API |
| micro_robot_transport_api | micro_robot_common |
| micro_robot_vision_api | camera API, C++20 only |
| micro_robot_vision_observation | vision API, C++20 only |
| micro_robot_obstacle_detection | vision API, vision observation (calibration, world); Qt- and OpenCV-free obstacle segmentation, pixel-to-cell map and cell evidence |
| micro_robot_vision_opencv | vision API, private OpenCV core/imgproc and aruco (4.2–4.6) or objdetect (4.7+) |
| micro_robot_ble_contract | transport API, C++20 only |
| micro_robot_ble_lifecycle (opt-in) | BLE contract, logging, Qt6::Core |
| micro_robot_ble_qt (opt-in) | BLE lifecycle, private Qt6::Bluetooth |
| micro_robot_calibration | camera API, C++20 only |
| micro_robot_calibration_opencv | calibration, private OpenCV core/imgproc and calib3d (4.x) or objdetect/calib/geometry (5.x) |
| micro_robot_control | micro_robot_common, micro_robot_transport_api (domain values only) |
| micro_robot_camera_discovery | camera API, Qt6::Multimedia |
| micro_robot_camera_v4l2 | camera API, Qt6::Core, private OpenCV core/imgproc/videoio; Linux only, when `MICRO_ROBOT_CAMERA_BACKEND=V4L2` |
| micro_robot_camera_replay | camera API, private OpenCV core/imgproc/videoio |
| micro_robot_world | micro_robot_common |
| micro_robot_obstacle_store | world, Qt6::Core; desktop builds only |
| micro_robot_planning | micro_robot_world; Qt-free metric path geometry, clearance field, collision checker and planning maps |
| micro_robot_logging | micro_robot_common |
| micro_robot_configuration | micro_robot_common, camera API (value types), micro_robot_logging |
| micro_robot_simulation | camera and transport API targets, logging |
| micro_robot_desktop_controller | camera API, camera selection, transport API, world, planning, obstacle detection, logging, calibration, vision API, Qt6::Core |
| micro_robot_ui | controller, Qt6::Widgets |
| micro_robot_desktop | UI, simulation, live camera adapter (camera V4L2 or camera discovery), calibration detector, vision detector, logging, configuration |

See [root configuration](../../CMakeLists.txt), [platform/toolchain module](../../cmake/MicroRobotPlatform.cmake), and [test targets](../../tests/CMakeLists.txt).
Desktop targets are omitted when MICRO_ROBOT_BUILD_DESKTOP=OFF.
Each target's layer and the configure/test-time checks that enforce it are listed
in [platform boundaries](platform-boundaries.md).

## Audit correction helpers

- [Calibration storage audit](../../../tools/calibration_storage_audit.py): temporary
  hardware-free baseline/current builds, repeated capture/cancel retained-capacity
  and process-RSS snapshots; [memory evidence](calibration-capture.md#memory-diagnosis-and-verification-245-2026-11-11).

- [V4L2 physical identity](../../src/camera/V4l2Identity.hpp),
  [implementation](../../src/camera/V4l2Identity.cpp): filesystem-only adapter helper
  used by Linux capture; [profile behavior](calibration-profiles.md#physical-camera-identity-and-review-corrections).
- [Firmware clock contract](../../firmware/codecell-c6/include/FirmwareClock.hpp) and
  [production runtime](../../firmware/codecell-c6/include/runtime/FirmwareRuntime.hpp)
  and [identity/configuration provisioning](../../firmware/codecell-c6/include/provisioning/ConfigStore.hpp)
  and [bounded drive](../../firmware/codecell-c6/include/drive/BoundedDriveOutput.hpp)
  and [v1 codec and command session](../../firmware/codecell-c6/include/protocol/V1CommandSession.hpp)
  and [BLE peripheral controller](../../firmware/codecell-c6/include/ble/PeripheralController.hpp)
  and [telemetry scheduler](../../firmware/codecell-c6/include/telemetry/TelemetryScheduler.hpp),
  [battery policy](../../firmware/codecell-c6/include/telemetry/BatteryMonitor.hpp) and
  [diagnostic report lines](../../firmware/codecell-c6/include/diagnostics/StatusReport.hpp):
  portable C6 firmware logic with independent host tests; the ESP-IDF/FreeRTOS
  adapters are only in `firmware/codecell-c6/src/`, and embedded production
  sources are not linked into desktop targets. See the
  [firmware guide](../../firmware/codecell-c6/README.md) and
  [runtime and threading](firmware-runtime.md) and
  [identity provisioning](firmware-provisioning.md) and
  [bounded drive](firmware-drive.md) and [v1 codec](firmware-protocol.md) and
  [safety enforcement](firmware-safety.md) and [BLE peripheral](firmware-ble.md) and
  [telemetry and diagnostics](firmware-telemetry.md).
- [Shared v1 byte vectors](../protocol/fixtures/v1-frames.txt): the #64 example frames
  plus derived sentinel/extrema frames, read by both the desktop and firmware codec tests.


## Implementation limits

The [current-capability summary](capabilities.md) owns implemented behavior and
remaining integration/acceptance. The source map describes target ownership; a
source/target entry is not physical verification. Intrinsic profile storage and
undistorted preview, BLE command/telemetry handling and the matched-frame debug
overlay and metric tracking are implemented; closed-loop control and structured
experiment recording remain separate. Physical localization is unverified.

## Documentation maintenance

When a public API changes, update its guide and source links, the architecture
overview, and relevant test instructions. Check behavior against implementation
and tests, not only declarations. Preserve historical reports as dated records.
New capabilities remain issue-scoped; documenting a planned module must not imply
that it already exists.

### Workspace acquisition and persistence

| Sources | Owning target / guide |
| --- | --- |
| [WorkspaceAcquisition.hpp](../../src/calibration/WorkspaceAcquisition.hpp), [WorkspaceAcquisition.cpp](../../src/calibration/WorkspaceAcquisition.cpp) | `micro_robot_calibration`: [flat-board generation/provenance](workspace-chessboard.md) |
| [WorkspaceCalibration.hpp](../../src/calibration/WorkspaceCalibration.hpp), [WorkspaceCalibration.cpp](../../src/calibration/WorkspaceCalibration.cpp) | `micro_robot_calibration`: [lightweight explicit frame/profile contract](workspace.md) |
| [WorkspaceProfile.hpp](../../src/calibration/WorkspaceProfile.hpp), [WorkspaceProfile.cpp](../../src/calibration/WorkspaceProfile.cpp) | `micro_robot_calibration`: [versioned frame/record links](workspace-chessboard.md#profile-v3-and-acquisition-record-v1) |
| [TabletopHomography.hpp](../../src/calibration/TabletopHomography.hpp), [TabletopHomography.cpp](../../src/calibration/TabletopHomography.cpp) | `micro_robot_calibration`: [bounded point validation](workspace-chessboard.md#capacity-and-the-requested-1525-locations) |
| [OpenCvWorkspaceHomographySolver.cpp](../../src/calibration/OpenCvWorkspaceHomographySolver.cpp) | `micro_robot_calibration_opencv`: [bounded DLT/SVD](workspace-chessboard.md#capacity-and-the-requested-1525-locations) |
| [QtWorkspaceProfileStore.hpp](../../src/calibration/QtWorkspaceProfileStore.hpp), [QtWorkspaceProfileStore.cpp](../../src/calibration/QtWorkspaceProfileStore.cpp) | `micro_robot_calibration_profiles`: [atomic profile/sidecar storage](workspace-chessboard.md#profile-v3-and-acquisition-record-v1) |
| [WorkspaceCalibrationController.hpp](../../src/app/WorkspaceCalibrationController.hpp), [WorkspaceCalibrationController.cpp](../../src/app/WorkspaceCalibrationController.cpp), [WorkspaceCalibrationControllerAcquisition.cpp](../../src/app/WorkspaceCalibrationControllerAcquisition.cpp) | `micro_robot_desktop_controller`: [exact-frame acquisition/lifecycle](workspace-chessboard.md#operator-procedure) |
| [WorkspaceCalibrationDialog.cpp](../../src/ui/WorkspaceCalibrationDialog.cpp), [WorkspaceBoardPanel.hpp](../../src/ui/WorkspaceBoardPanel.hpp), [WorkspaceBoardPanel.cpp](../../src/ui/WorkspaceBoardPanel.cpp) | `micro_robot_ui`: [boundary/board review and labelled zoom](workspace-chessboard.md#operator-procedure) |
| [WorkspaceReferenceModel.hpp](../../src/ui/WorkspaceReferenceModel.hpp), [WorkspaceReferenceModel.cpp](../../src/ui/WorkspaceReferenceModel.cpp) | `micro_robot_ui`: [large typed reference table](workspace-chessboard.md#capacity-and-the-requested-1525-locations) |

### Workspace diagnostics

| Sources | Owner / contract |
| --- | --- |
| [WorkspaceDiagnostics.hpp](../../src/calibration/WorkspaceDiagnostics.hpp), [WorkspaceDiagnostics.cpp](../../src/calibration/WorkspaceDiagnostics.cpp) | `micro_robot_calibration`: [scale, error interpolation and conditional prediction](workspace-diagnostics.md#reusable-prediction-contract-for-distance-reporting) |
| [WorkspaceDiagnosticsController.hpp](../../src/app/WorkspaceDiagnosticsController.hpp), [WorkspaceDiagnosticsController.cpp](../../src/app/WorkspaceDiagnosticsController.cpp) | `micro_robot_desktop_controller`: [bounded worker, identity/invalidation and export](workspace-diagnostics.md#bounded-work-invalidation-and-export) |
| [WorkspaceDiagnosticsDialog.hpp](../../src/ui/WorkspaceDiagnosticsDialog.hpp), [WorkspaceDiagnosticsDialog.cpp](../../src/ui/WorkspaceDiagnosticsDialog.cpp) | `micro_robot_ui`: [map rendering and explicit survey table/settings](workspace-diagnostics.md#evidence-and-operator-procedure) |

### Two-point workspace distance

| Sources | Owner / contract |
| --- | --- |
| [WorkspaceDistance.hpp](../../src/calibration/WorkspaceDistance.hpp), [WorkspaceDistance.cpp](../../src/calibration/WorkspaceDistance.cpp) | `micro_robot_calibration`: [pixel mapping, disk support and distance bounds](workspace-distance.md#distance-and-selection-propagation) |
| [WorkspaceDistanceController.hpp](../../src/app/WorkspaceDistanceController.hpp), [WorkspaceDistanceController.cpp](../../src/app/WorkspaceDistanceController.cpp) | `micro_robot_desktop_controller`: [endpoint lifecycle and active evidence](workspace-distance.md#pixel-and-frame-conventions) |
| [WorkspaceCalibrationControllerMeasurement.cpp](../../src/app/WorkspaceCalibrationControllerMeasurement.cpp) | `micro_robot_desktop_controller`: [separate measurement-frame capture](workspace-distance.md#pixel-and-frame-conventions) |
| [WorkspaceDistanceDialog.hpp](../../src/ui/WorkspaceDistanceDialog.hpp), [WorkspaceDistanceDialog.cpp](../../src/ui/WorkspaceDistanceDialog.cpp) | `micro_robot_ui`: [camera/world selection, editing and uncertainty display](workspace-distance.md#operator-procedure) |
