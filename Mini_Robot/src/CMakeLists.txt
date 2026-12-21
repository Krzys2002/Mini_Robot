# Targets registered with micro_robot_platform_boundary() are platform-independent:
# no OS APIs or device-backend libraries, and no dependency on concrete backends
# (cmake/MicroRobotBoundaries.cmake). Platform adapters and the composition root
# are deliberately not registered.
add_library(micro_robot_common INTERFACE)
target_include_directories(micro_robot_common INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_features(micro_robot_common INTERFACE cxx_std_${CMAKE_CXX_STANDARD})
target_sources(micro_robot_common INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/common/Types.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/common/RobotId.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/common/Pose2D.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/common/Units.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/common/Angle.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/common/Time.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/common/MeasurementProvenance.hpp"
)
micro_robot_platform_boundary(micro_robot_common)

add_library(micro_robot_camera_api INTERFACE)
target_link_libraries(micro_robot_camera_api INTERFACE micro_robot_common)
target_sources(micro_robot_camera_api INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/camera/CameraTypes.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/camera/FramePixelBufferPool.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/camera/ICameraSource.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/camera/ICameraDeviceDiscovery.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/camera/ICameraSourceFactory.hpp"
)
micro_robot_platform_boundary(micro_robot_camera_api)

# Qt-free selection rules shared by presentation code and core tests.
add_library(micro_robot_camera_selection STATIC
    camera/CameraSelection.hpp
    camera/CameraSelection.cpp
)
target_link_libraries(micro_robot_camera_selection PUBLIC micro_robot_camera_api)
micro_robot_target_defaults(micro_robot_camera_selection)
micro_robot_platform_boundary(micro_robot_camera_selection)

# Capture policy/state remains independent of widgets, hardware and OpenCV.
add_library(micro_robot_calibration STATIC
    calibration/CalibrationCapture.hpp
    calibration/CalibrationCornerTracker.hpp
    calibration/CalibrationCapture.cpp
    calibration/IntrinsicCalibration.hpp
    calibration/IntrinsicCalibration.cpp
    calibration/CalibrationProfile.hpp
    calibration/CalibrationProfile.cpp
    calibration/WorkspaceCalibration.hpp
    calibration/WorkspaceCalibration.cpp
    calibration/TabletopHomography.cpp
    calibration/TabletopHomography.hpp
    calibration/TabletopProjection.hpp
    calibration/TabletopProjection.cpp
    calibration/WorkspaceDistance.hpp
    calibration/WorkspaceDistance.cpp
    calibration/WorkspaceDiagnostics.hpp
    calibration/WorkspaceDiagnostics.cpp
    calibration/WorkspaceAcquisition.hpp
    calibration/WorkspaceAcquisition.cpp
    calibration/ElevatedLocalization.hpp
    calibration/ElevatedLocalization.cpp
    calibration/ReferenceMarkers.hpp
    calibration/ReferenceMarkers.cpp
    calibration/ReferencePersistence.cpp
    calibration/WorkspaceProfile.cpp
    calibration/WorkspaceProfile.hpp
)
target_link_libraries(micro_robot_calibration PUBLIC micro_robot_camera_api micro_robot_world)
micro_robot_target_defaults(micro_robot_calibration)
micro_robot_platform_boundary(micro_robot_calibration)

if(MICRO_ROBOT_BUILD_DESKTOP OR MICRO_ROBOT_BUILD_CALIBRATION)
    add_library(micro_robot_calibration_opencv STATIC
        calibration/OpenCvExtrinsicsSolver.cpp
        calibration/OpenCvExtrinsicsSolver.hpp
        calibration/OpenCvWorkspaceHomographySolver.cpp
        calibration/OpenCvWorkspaceHomographySolver.hpp
        calibration/OpenCvCalibrationDetector.hpp
        calibration/OpenCvCalibrationDetector.cpp
        calibration/OpenCvCalibrationCornerTracker.hpp
        calibration/OpenCvCalibrationCornerTracker.cpp
        calibration/OpenCvIntrinsicCalibrationSolver.hpp
        calibration/OpenCvIntrinsicCalibrationSolver.cpp
        calibration/OpenCvCalibrationUndistorter.hpp
        calibration/OpenCvCalibrationUndistorter.cpp
        vision/OpenCvMetricObservation.hpp
        vision/OpenCvMetricObservation.cpp
        vision/OpenCvReferenceMarkers.hpp
        vision/OpenCvReferenceMarkers.cpp
    )
    target_link_libraries(micro_robot_calibration_opencv PUBLIC micro_robot_calibration micro_robot_vision_observation
        PRIVATE ${OpenCV_LIBS})
    target_include_directories(micro_robot_calibration_opencv SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
    micro_robot_target_defaults(micro_robot_calibration_opencv)
endif()

# Observation values and detector interface expose neither OpenCV nor Qt types.
add_library(micro_robot_vision_api INTERFACE)
target_link_libraries(micro_robot_vision_api INTERFACE micro_robot_camera_api)
target_sources(micro_robot_vision_api INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/vision/MarkerDetection.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/vision/ObstacleDetection.hpp")
micro_robot_platform_boundary(micro_robot_vision_api)
# Robot identity and pixel measurements from raw markers; no detector backend.
add_library(micro_robot_vision_observation STATIC
    vision/RobotObservation.hpp vision/RobotObservation.cpp
    vision/MetricObservation.hpp vision/MetricObservation.cpp
    vision/VisionDebugFrame.hpp vision/VisionDebugFrame.cpp
    vision/LocalizationMetrics.hpp vision/LocalizationMetrics.cpp
    vision/LocalizationQuality.cpp)
target_link_libraries(micro_robot_vision_observation PUBLIC micro_robot_vision_api micro_robot_calibration)
micro_robot_target_defaults(micro_robot_vision_observation)
micro_robot_platform_boundary(micro_robot_vision_observation)
# Classical tabletop obstacle detection (#94): explicit-background segmentation,
# the camera-private pixel-to-cell map and sensor-neutral cell evidence;
# Qt- and OpenCV-free so the core preset tests it.
add_library(micro_robot_obstacle_detection STATIC
    vision/BackgroundDifferenceDetector.hpp vision/BackgroundDifferenceDetector.cpp
    vision/CellLabelMap.hpp vision/CellLabelMap.cpp
    vision/ObstacleObservation.hpp
    vision/CameraCellEvidence.hpp vision/CameraCellEvidence.cpp)
target_link_libraries(micro_robot_obstacle_detection PUBLIC micro_robot_vision_api micro_robot_vision_observation)
micro_robot_target_defaults(micro_robot_obstacle_detection)
micro_robot_platform_boundary(micro_robot_obstacle_detection)
if(MICRO_ROBOT_BUILD_DESKTOP OR MICRO_ROBOT_BUILD_VISION)
    add_library(micro_robot_vision_opencv STATIC
        vision/OpenCvAprilTagDetector.hpp vision/OpenCvAprilTagDetector.cpp)
    target_link_libraries(micro_robot_vision_opencv PUBLIC micro_robot_vision_api PRIVATE ${OpenCV_LIBS})
    target_include_directories(micro_robot_vision_opencv SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
    micro_robot_target_defaults(micro_robot_vision_opencv)
endif()

add_library(micro_robot_transport_api INTERFACE)
target_link_libraries(micro_robot_transport_api INTERFACE micro_robot_common)
target_sources(micro_robot_transport_api INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/transport/TransportTypes.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/transport/BatteryLevel.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/transport/IRobotTransport.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/transport/IRobotDiscovery.hpp"
)
micro_robot_platform_boundary(micro_robot_transport_api)

add_library(micro_robot_ble_contract STATIC transport/ble/BleTypes.hpp transport/ble/BleTypes.cpp
    transport/ble/BleProtocol.hpp transport/ble/BleProtocol.cpp
    transport/ble/BleSessionSecurity.hpp transport/ble/BleSessionSecurity.cpp)
target_link_libraries(micro_robot_ble_contract PUBLIC micro_robot_transport_api)
micro_robot_target_defaults(micro_robot_ble_contract)
micro_robot_platform_boundary(micro_robot_ble_contract)

if(MICRO_ROBOT_BUILD_BLE)
    add_library(micro_robot_ble_lifecycle STATIC
        transport/ble/IBleBackend.hpp
        transport/ble/BleTransport.hpp
        transport/ble/BleTransport.cpp)
    target_sources(micro_robot_ble_lifecycle PRIVATE transport/ble/BleTransportProtocol.cpp)
    set_target_properties(micro_robot_ble_lifecycle PROPERTIES AUTOMOC ON)
    target_link_libraries(micro_robot_ble_lifecycle PUBLIC micro_robot_ble_contract micro_robot_logging Qt6::Core)
    micro_robot_target_defaults(micro_robot_ble_lifecycle)
    micro_robot_platform_boundary(micro_robot_ble_lifecycle BACKEND ALLOW Qt6::Core)

    add_library(micro_robot_ble_qt STATIC transport/ble/QtBleBackend.hpp transport/ble/QtBleBackend.cpp
        transport/ble/QtBleErrorPolicy.hpp)
    target_link_libraries(micro_robot_ble_qt PUBLIC micro_robot_ble_lifecycle PRIVATE Qt6::Bluetooth)
    micro_robot_target_defaults(micro_robot_ble_qt)
endif()

add_library(micro_robot_control STATIC
    control/DifferentialDrive.hpp
    control/DifferentialDrive.cpp
    control/VelocityLimits.hpp
    control/VelocityLimits.cpp
)
target_link_libraries(micro_robot_control PUBLIC micro_robot_common micro_robot_transport_api)
micro_robot_target_defaults(micro_robot_control)
micro_robot_platform_boundary(micro_robot_control)

add_library(micro_robot_world STATIC
    world/Obstacle.hpp
    world/Obstacle.cpp
    world/ObstacleMapFile.hpp
    world/ObstacleMapFile.cpp
    world/ObstacleDraft.hpp
    world/ObstacleDraft.cpp
    world/ObstacleContours.hpp
    world/ObstacleContours.cpp
    world/DetectedOccupancy.hpp
    world/RobotBody.hpp
    world/OccupancyGrid.hpp
    world/OccupancyGrid.cpp
    world/OccupancyMap.hpp
    world/OccupancyMap.cpp
    world/RobotState.hpp
    world/TrackingState.hpp
    world/WorldSnapshot.hpp
    world/WorldModel.hpp
    world/WorldModel.cpp
    world/Workspace.hpp
    world/Workspace.cpp
)
target_link_libraries(micro_robot_world PUBLIC micro_robot_common)
micro_robot_target_defaults(micro_robot_world)
micro_robot_platform_boundary(micro_robot_world)

# Metric path geometry, clearance, collision queries and planning maps; independent of Qt, camera and motion.
add_library(micro_robot_planning STATIC
    planning/MetricPath.hpp planning/MetricPath.cpp
    planning/ClearanceField.hpp planning/ClearanceField.cpp
    planning/CollisionChecker.hpp planning/CollisionChecker.cpp
    planning/PlanningMap.hpp planning/PlanningMap.cpp
    planning/RobotKeepOuts.hpp planning/RobotKeepOuts.cpp)
target_link_libraries(micro_robot_planning PUBLIC micro_robot_world)
micro_robot_target_defaults(micro_robot_planning)
micro_robot_platform_boundary(micro_robot_planning)

add_library(micro_robot_tracking STATIC tracking/RobotTracker.hpp tracking/RobotTracker.cpp
    tracking/MetricTracking.hpp tracking/MetricTracking.cpp)
target_link_libraries(micro_robot_tracking PUBLIC micro_robot_world micro_robot_vision_observation)
micro_robot_target_defaults(micro_robot_tracking)
micro_robot_platform_boundary(micro_robot_tracking)

# Exact temporal filter for sensor-neutral obstacle evidence (#95 95a): integer
# hysteresis per cell; owner-thread, Qt- and OpenCV-free, no world-model writes.
add_library(micro_robot_obstacle_tracking STATIC
    tracking/ObstacleTracker.hpp tracking/ObstacleTracker.cpp
    tracking/RobotMasking.hpp tracking/RobotMasking.cpp)
target_link_libraries(micro_robot_obstacle_tracking PUBLIC micro_robot_world micro_robot_obstacle_detection)
micro_robot_target_defaults(micro_robot_obstacle_tracking)
micro_robot_platform_boundary(micro_robot_obstacle_tracking)

add_library(micro_robot_logging STATIC
    infrastructure/logging/LogRecord.hpp
    infrastructure/logging/Logger.hpp
    infrastructure/logging/Logger.cpp
    infrastructure/logging/LogSinks.hpp
    infrastructure/logging/LogSinks.cpp
)
target_link_libraries(micro_robot_logging PUBLIC micro_robot_common)
micro_robot_target_defaults(micro_robot_logging)
micro_robot_platform_boundary(micro_robot_logging)

# Transport-independent session/application service; no Qt or radio APIs.
add_library(micro_robot_robot_manager STATIC app/RobotManager.hpp app/RobotManager.cpp)
target_link_libraries(micro_robot_robot_manager PUBLIC
    micro_robot_transport_api micro_robot_world micro_robot_logging)
micro_robot_target_defaults(micro_robot_robot_manager)
micro_robot_platform_boundary(micro_robot_robot_manager)

add_library(micro_robot_control_loop STATIC control/IController.hpp
    control/ControlLoop.hpp control/ControlLoop.cpp
    control/GoalPointController.hpp control/GoalPointController.cpp
    control/PathTrackingController.hpp control/PathTrackingController.cpp)
target_link_libraries(micro_robot_control_loop PUBLIC micro_robot_robot_manager)
micro_robot_target_defaults(micro_robot_control_loop)
micro_robot_platform_boundary(micro_robot_control_loop)

add_library(micro_robot_configuration STATIC
    infrastructure/configuration/ApplicationConfig.hpp
    infrastructure/configuration/ConfigLoader.hpp
    infrastructure/configuration/ConfigLoader.cpp
)
target_link_libraries(micro_robot_configuration PUBLIC
    micro_robot_common micro_robot_camera_api micro_robot_logging
)
micro_robot_target_defaults(micro_robot_configuration)
micro_robot_platform_boundary(micro_robot_configuration)

add_library(micro_robot_simulation STATIC
    simulation/FakeCameraSource.hpp
    simulation/FakeCameraSource.cpp
    simulation/FakeCameraSourceFactory.hpp
    simulation/FakeCameraSourceFactory.cpp
    simulation/SimulationTransport.hpp
    simulation/SimulationTransport.cpp
)
target_link_libraries(micro_robot_simulation PUBLIC
    micro_robot_camera_api micro_robot_transport_api micro_robot_logging
)
micro_robot_target_defaults(micro_robot_simulation)
# Platform-independent, but a concrete backend: selected by composition/tests only.
micro_robot_platform_boundary(micro_robot_simulation BACKEND)

if(MICRO_ROBOT_BUILD_REPLAY)
    add_library(micro_robot_camera_replay STATIC
        camera/RecordedVideoSource.hpp
        camera/RecordedVideoSource.cpp
    )
    target_link_libraries(micro_robot_camera_replay PUBLIC micro_robot_camera_api
        PRIVATE ${OpenCV_LIBS}
    )
    target_include_directories(micro_robot_camera_replay SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
    micro_robot_target_defaults(micro_robot_camera_replay)
endif()

if(MICRO_ROBOT_BUILD_DESKTOP)
    add_library(micro_robot_calibration_profiles STATIC
        calibration/QtWorkspaceProfileStore.cpp
        calibration/QtWorkspaceProfileStore.hpp
        calibration/QtCalibrationProfileStore.hpp
        calibration/QtCalibrationProfileStore.cpp)
    target_link_libraries(micro_robot_calibration_profiles PUBLIC micro_robot_calibration Qt6::Core)
    micro_robot_target_defaults(micro_robot_calibration_profiles)

    add_library(micro_robot_obstacle_store STATIC
        world/QtObstacleMapStore.hpp
        world/QtObstacleMapStore.cpp)
    target_link_libraries(micro_robot_obstacle_store PUBLIC micro_robot_world Qt6::Core)
    micro_robot_target_defaults(micro_robot_obstacle_store)

    add_library(micro_robot_camera_discovery STATIC
        camera/QtCameraDeviceDiscovery.hpp
        camera/QtCameraDeviceDiscovery.cpp
        camera/QtCameraSource.hpp
        camera/QtCameraSource.cpp
    )
    target_link_libraries(micro_robot_camera_discovery PUBLIC
        micro_robot_camera_api Qt6::Multimedia
    )
    if(APPLE)
        find_package(PkgConfig QUIET)
        if(PkgConfig_FOUND)
            pkg_check_modules(MICRO_ROBOT_LIBUSB QUIET IMPORTED_TARGET libusb-1.0)
        endif()
        if(TARGET PkgConfig::MICRO_ROBOT_LIBUSB)
            target_sources(micro_robot_camera_discovery PRIVATE
                camera/MacUsbCameraExposure.cpp camera/MacUsbCameraExposure.hpp)
            target_link_libraries(micro_robot_camera_discovery PRIVATE PkgConfig::MICRO_ROBOT_LIBUSB)
            target_compile_definitions(micro_robot_camera_discovery PRIVATE MICRO_ROBOT_MAC_USB_EXPOSURE)
        endif()
    endif()
    micro_robot_target_defaults(micro_robot_camera_discovery)

    if(MICRO_ROBOT_CAMERA_BACKEND STREQUAL "V4L2")
        # Linux inventory from V4L2 device nodes; capture through OpenCV's V4L2 backend.
        # Qt Core provides the owner-thread event delivery and the capture worker.
        add_library(micro_robot_camera_v4l2 STATIC
            camera/V4l2Device.hpp
            camera/V4l2Device.cpp
        camera/V4l2Identity.cpp camera/V4l2Identity.hpp
            camera/V4l2CameraDeviceDiscovery.hpp
            camera/V4l2CameraDeviceDiscovery.cpp
            camera/V4l2Exposure.hpp
            camera/V4l2Exposure.cpp
            camera/V4l2CameraSource.hpp
            camera/V4l2CameraSource.cpp
        )
        target_link_libraries(micro_robot_camera_v4l2
            PUBLIC micro_robot_camera_api Qt6::Core
            PRIVATE ${OpenCV_LIBS}
        )
        target_include_directories(micro_robot_camera_v4l2 SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
        micro_robot_target_defaults(micro_robot_camera_v4l2)
        set(MICRO_ROBOT_LIVE_CAMERA_TARGET micro_robot_camera_v4l2)
    else()
        set(MICRO_ROBOT_LIVE_CAMERA_TARGET micro_robot_camera_discovery)
    endif()

    add_library(micro_robot_desktop_controller STATIC
        app/LiveVisualController.hpp app/LiveVisualController.cpp
        app/ControlTraceWriter.hpp app/ControlTraceWriter.cpp
        app/QtControlLoopScheduler.hpp
        app/QtControlLoopScheduler.cpp
        app/VisionController.hpp
        app/VisionController.cpp
        app/WorkspaceDistanceController.hpp
        app/WorkspaceDistanceController.cpp
        app/WorkspaceDiagnosticsController.hpp
        app/WorkspaceDiagnosticsController.cpp
        app/WorkspaceCalibrationControllerMeasurement.cpp
        app/WorkspaceCalibrationControllerAcquisition.cpp
        app/WorkspaceReferenceController.cpp
        app/WorkspaceLocalizationController.cpp
        app/WorkspaceCalibrationController.cpp
        app/WorkspaceCalibrationController.hpp
        app/CalibrationController.hpp
        app/CalibrationController.cpp
        app/CalibrationControllerProfiles.cpp
        app/DesktopController.hpp
        app/DesktopController.cpp
        app/CameraSelectionController.hpp
        app/CameraSelectionController.cpp
        app/ObstacleEditorController.hpp
        app/ObstacleEditorController.cpp
        app/PlanningMapController.hpp
        app/PlanningMapController.cpp
        app/ObstacleDetectionController.hpp
        app/ObstacleDetectionController.cpp
        app/RobotKeepOutController.hpp
        app/RobotKeepOutController.cpp
    )
    set_target_properties(micro_robot_desktop_controller PROPERTIES AUTOMOC ON)
    target_link_libraries(micro_robot_desktop_controller PUBLIC
        micro_robot_camera_api micro_robot_camera_selection micro_robot_transport_api
        micro_robot_world micro_robot_logging micro_robot_calibration micro_robot_vision_api
        micro_robot_vision_observation micro_robot_robot_manager micro_robot_tracking micro_robot_control_loop
        micro_robot_control micro_robot_planning micro_robot_obstacle_detection micro_robot_obstacle_tracking Qt6::Core
    )
    micro_robot_target_defaults(micro_robot_desktop_controller)
    # Application adapters use Qt Core only; device backends stay in adapter targets.
    micro_robot_platform_boundary(micro_robot_desktop_controller ALLOW Qt6::Core)

    add_library(micro_robot_ui STATIC
        ui/CalibrationFlow.hpp ui/CalibrationFlow.cpp
        ui/CalibrationForm.hpp
        ui/ProfileFileDialog.hpp
        ui/CalibrationImageView.hpp ui/CalibrationImageView.cpp
        ui/TopViewDialog.hpp ui/TopViewDialog.cpp
        ui/WorldModelCanvas.hpp ui/WorldModelCanvas.cpp
        ui/WorkspaceMapPainting.hpp ui/WorkspaceMapPainting.cpp
        ui/VisualControlPanel.hpp ui/VisualControlPanel.cpp
        ui/ObstacleEditorPanel.hpp ui/ObstacleEditorPanel.cpp
        ui/ObstacleDetectionPanel.hpp ui/ObstacleDetectionPanel.cpp
        ui/RobotKeepOutPanel.hpp ui/RobotKeepOutPanel.cpp
        ui/WorkspaceDistanceDialog.hpp
        ui/WorkspaceDistanceDialog.cpp
        ui/WorkspaceDiagnosticsDialog.hpp
        ui/WorkspaceDiagnosticsDialog.cpp
        ui/WorkspaceBoardPanel.hpp
        ui/WorkspaceBoardPanel.cpp
        ui/WorkspaceReferenceModel.hpp
        ui/WorkspaceReferenceModel.cpp
        ui/ReferenceMarkersDialog.cpp
        ui/ReferenceMarkersDialog.hpp
        ui/ReferenceRegistryEditor.hpp ui/ReferenceRegistryEditor.cpp
        ui/RobotMountEditor.hpp ui/RobotMountEditor.cpp
        ui/SurveyPointEditor.hpp ui/SurveyPointEditor.cpp
        ui/CameraSurveyEditor.hpp ui/CameraSurveyEditor.cpp
        ui/ElevatedLocalizationDialog.cpp
        ui/ElevatedLocalizationDialog.hpp
        ui/WorkspaceCalibrationDialog.cpp
        ui/WorkspaceCalibrationDialog.hpp
        ui/WorkspaceLengthUnit.hpp
        ui/CalibrationWizard.hpp
        ui/CalibrationWizard.cpp
        ui/RobotControlPanel.hpp
        ui/RobotControlPanel.cpp
        ui/MainWindow.cpp
        ui/MainWindow.hpp
        ui/VisionDebugView.hpp
        ui/VisionDebugView.cpp
    )
    set_target_properties(micro_robot_ui PROPERTIES AUTOMOC ON)
    target_include_directories(micro_robot_ui PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(micro_robot_ui PUBLIC Qt6::Widgets micro_robot_desktop_controller)
    target_link_libraries(micro_robot_ui PUBLIC micro_robot_planning)
    target_compile_definitions(micro_robot_ui PUBLIC
        $<$<CONFIG:Debug>:MICRO_ROBOT_DEBUG_CALIBRATION_PREVIEW>)
    micro_robot_target_defaults(micro_robot_ui)
    micro_robot_platform_boundary(micro_robot_ui ALLOW Qt6::Core Qt6::Widgets)

    # Qt finalization imports the macOS permission plugins selected by Info.plist.
    qt_add_executable(micro_robot_desktop app/main.cpp)
    target_link_libraries(micro_robot_desktop PRIVATE
        micro_robot_ui micro_robot_simulation ${MICRO_ROBOT_LIVE_CAMERA_TARGET} micro_robot_calibration_opencv
        micro_robot_logging micro_robot_configuration micro_robot_calibration_profiles micro_robot_obstacle_store micro_robot_vision_opencv
    )
    target_compile_definitions(micro_robot_desktop PRIVATE
        MICRO_ROBOT_VERSION="${PROJECT_VERSION}"
        $<$<STREQUAL:${MICRO_ROBOT_CAMERA_BACKEND},V4L2>:MICRO_ROBOT_CAMERA_BACKEND_V4L2>
    )
    if(MICRO_ROBOT_BUILD_BLE)
        target_link_libraries(micro_robot_desktop PRIVATE micro_robot_ble_qt)
        target_compile_definitions(micro_robot_desktop PRIVATE MICRO_ROBOT_HAS_BLE)
    endif()
    micro_robot_configure_desktop_executable(micro_robot_desktop
        "${CMAKE_CURRENT_SOURCE_DIR}/app/Info.plist.in"
    )
    micro_robot_target_defaults(micro_robot_desktop)
endif()

add_executable(micro_robot_path_simulation simulation/PathSimulationMain.cpp)
set_target_properties(micro_robot_path_simulation PROPERTIES
    OUTPUT_NAME path_simulation EXCLUDE_FROM_ALL "$<NOT:$<BOOL:${BUILD_TESTING}>>")
target_link_libraries(micro_robot_path_simulation PRIVATE micro_robot_control_loop micro_robot_control)
micro_robot_target_defaults(micro_robot_path_simulation)
micro_robot_platform_boundary(micro_robot_path_simulation)
