// Copyright 2025 Stereolabs
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "zed_camera_one_component.hpp"
#include "sl_logging.hpp"

#include <rclcpp/time.hpp>
#include <rclcpp/utilities.hpp>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include <iomanip>
#include <sstream>

using namespace std::chrono_literals;
using namespace std::placeholders;

namespace stereolabs
{
// Set while the grab thread updates the parameters to the values it applied
thread_local bool tOneMirroringAutoMode = false;

ZedCameraOne::ZedCameraOne(const rclcpp::NodeOptions & options)
: Node("zed_node_one", options),
  _threadStop(false),
  _qos(QOS_QUEUE_SIZE),
  _diagUpdater(this),
  _grabFreqTimer(get_clock()),
  _imuFreqTimer(get_clock()),
  _imuTfFreqTimer(get_clock()),
  _frameTimestamp(TIMEZERO_ROS),
  _lastTs_imu(TIMEZERO_ROS),
  _lastSeenTs_imu(TIMEZERO_ROS),
  _lastClock(TIMEZERO_ROS),
  _clockAvailable(false),
  _colorSubCount(0),
  _colorRawSubCount(0),
  _graySubCount(0),
  _grayRawSubCount(0),
  _imuSubCount(0),
  _imuRawSubCount(0),
  _streamingServerRequired(false),
  _streamingServerRunning(false),
  _triggerUpdateDynParams(true),
  _uptimer(get_clock()),
  _setSvoFrameCheckTimer(get_clock())
{
  _usingIPC = options.use_intra_process_comms();

  RCLCPP_INFO(get_logger(), "================================");
  RCLCPP_INFO(get_logger(), "    ZED Camera One Component    ");
  RCLCPP_INFO(get_logger(), "================================");
  RCLCPP_INFO(get_logger(), " * namespace: %s", get_namespace());
  RCLCPP_INFO(get_logger(), " * node name: %s", get_name());
  RCLCPP_INFO(get_logger(), " * IPC: %s", _usingIPC ? "enabled" : "disabled");
  RCLCPP_INFO(get_logger(), "================================");

  // Set the name of the main thread for easier identification in
  // system monitors
  pthread_setname_np(
    pthread_self(),
    (get_name() + std::string("_main")).c_str());

  if (((ZED_SDK_MAJOR_VERSION * 10000 + ZED_SDK_MINOR_VERSION * 100 + ZED_SDK_PATCH_VERSION) <
    (SDK_MAJOR_MIN_SUPP * 10000 + SDK_MINOR_MIN_SUPP * 100 + SDK_PATCH_MIN_SUPP)) ||
    ((ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >
    (SDK_MAJOR_MAX_SUPP * 10 + SDK_MINOR_MAX_SUPP)))
  {
    RCLCPP_ERROR_STREAM(
      get_logger(),
      "This version of the ZED ROS2 wrapper is designed to work with ZED SDK "
      "v" << static_cast<int>(SDK_MAJOR_MIN_SUPP)
          << "." << static_cast<int>(SDK_MINOR_MIN_SUPP)
          << "." << static_cast<int>(SDK_PATCH_MIN_SUPP)
          << " or newer up to v" << static_cast<int>(SDK_MAJOR_MAX_SUPP)
          << "." << static_cast<int>(SDK_MINOR_MAX_SUPP) << ".");
    RCLCPP_INFO_STREAM(
      get_logger(), "* Detected SDK v"
        << ZED_SDK_MAJOR_VERSION << "."
        << ZED_SDK_MINOR_VERSION << "."
        << ZED_SDK_PATCH_VERSION << "-"
        << ZED_SDK_BUILD_ID);
    // The container reports the failed load and keeps running
    throw std::runtime_error("unsupported ZED SDK version");
  }

  sl::setEnvironmentVariable("ZED_SDK_DISABLE_PROGRESS_BAR_LOG", "1");

// ----> Publishers/Subscribers options
#ifndef FOUND_FOXY
  _pubOpt.qos_overriding_options =
    rclcpp::QosOverridingOptions::with_default_policies();
  _subOpt.qos_overriding_options =
    rclcpp::QosOverridingOptions::with_default_policies();
#endif
  // <---- Publishers/Subscribers options

  // ----> Start a "one shot timer" to initialize the node
  // This is required to make `shared_from_this` available
  std::chrono::milliseconds init_msec(static_cast<int>(50.0));
  _initTimer = create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(init_msec),
    std::bind(&ZedCameraOne::initNode, this));
  // <---- Start a "one shot timer" to initialize the node
}

ZedCameraOne::~ZedCameraOne()
{
#ifndef FOUND_FOXY
  // A component can be unloaded before the shutdown: the callback must not run
  // on the destroyed node
  rclcpp::contexts::get_global_default_context()->remove_pre_shutdown_callback(
    _preShutdownHandle);
#endif
  deInitNode();
  DEBUG_STREAM_COMM(
    "ZED Component destroyed:" << this->get_fully_qualified_name());
}

void ZedCameraOne::stopOnFatalError(const std::string & reason)
{
  std::lock_guard<std::mutex> lock(_fatalErrMutex);
  // The first error wins; nothing to do while the node is being destroyed
  if (_fatalError.exchange(true) || _nodeDeinitialized) {
    return;
  }
  _fatalErrReason = reason;
  _threadStop = true;

  RCLCPP_ERROR_STREAM(get_logger(), reason << ". Stopping the node.");

  // `deInitNode` joins the data threads and waits for a camera reboot in
  // progress, and this function can be called from both: run it from the node
  // executor instead. Created under the lock, so the callback always sees it.
  try {
    _fatalErrTimer = create_wall_timer(
      std::chrono::milliseconds(1),
      std::bind(&ZedCameraOne::callback_fatalError, this));
  } catch (const std::exception & e) {
    // The context is shutting down: the pre-shutdown callback or the
    // destructor stops the node. Never throw from here (called in handlers).
    DEBUG_STREAM_COMM("Fatal error timer not created: " << e.what());
  }
}

void ZedCameraOne::callback_fatalError()
{
  {
    std::lock_guard<std::mutex> lock(_fatalErrMutex);
    _fatalErrTimer->cancel();
  }
  if (_fatalErrorHandled.exchange(true)) {
    return;
  }

  // Stop the threads and close the camera
  deInitNode();

  // ----> Leave an inert node: nothing can reach the closed camera anymore
  for (auto timer : {_initTimer, _tempPubTimer, _heartbeatTimer}) {
    if (timer) {
      timer->cancel();
    }
  }
  if (_paramChangeCallbackHandle) {
    remove_on_set_parameters_callback(_paramChangeCallbackHandle.get());
    _paramChangeCallbackHandle.reset();
  }
  _srvEnableStreaming.reset();
  _srvStartSvoRec.reset();
  _srvStopSvoRec.reset();
  _srvPauseSvoRec.reset();
  _srvPauseSvo.reset();
  _srvSetSvoFrame.reset();
  _srvReboot.reset();
  // <---- Leave an inert node

  if (_exitOnFailure) {
    RCLCPP_ERROR(
      get_logger(),
      "Stopping the process ('general.exit_on_failure' is true).");
    sl_tools::stopProcessWithFailure();
  } else {
    RCLCPP_ERROR(
      get_logger(),
      "The node is stopped, the other nodes of the process keep running. "
      "Unload it with 'ros2 component unload' before loading it again.");
  }
}

void ZedCameraOne::deInitNode()
{
  // Once only, also when called from two threads (pre-shutdown and destructor)
  if (_nodeDeinitialized.exchange(true)) {
    return;
  }

  // Wait for a camera reboot in progress: it stops when it sees the flag above
  std::lock_guard<std::mutex> reboot_lock(_rebootMutex);

  DEBUG_STREAM_SENS("Stopping temperatures timer");
  if (_tempPubTimer) {
    _tempPubTimer->cancel();
  }

  // ----> Verify that all the threads are not active
  DEBUG_STREAM_COMM("Stopping running threads");
  if (!_threadStop) {
    _threadStop = true;
  }

  DEBUG_STREAM_COMM("Waiting for grab thread...");
  try {
    if (_grabThread.joinable()) {
      _grabThread.join();
    }
  } catch (std::system_error & e) {
    DEBUG_STREAM_COMM("Grab thread joining exception: " << e.what());
  }
  DEBUG_STREAM_COMM("... grab thread stopped");

  DEBUG_STREAM_COMM("Waiting for image publish thread...");
  try {
    if (_vdThread.joinable()) {
      _vdThread.join();
    }
  } catch (std::system_error & e) {
    DEBUG_STREAM_COMM("Image publish thread joining exception: " << e.what());
  }
  DEBUG_STREAM_COMM("... image publish thread stopped");

  DEBUG_STREAM_COMM("Waiting for sensors thread...");
  try {
    if (_sensThread.joinable()) {
      _sensThread.join();
    }
  } catch (std::system_error & e) {
    DEBUG_STREAM_COMM("Sensors thread joining exception: " << e.what());
  }
  DEBUG_STREAM_COMM("... sensors thread stopped");
  // <---- Verify that all the threads are not active

  // ----> Close the ZED camera
  {
    // Waits for the executor callback that is using the camera, if any: the
    // callbacks started from now on see `_nodeDeinitialized` and do not use it
    std::lock_guard<std::mutex> cam_lock(_camUseMutex);
    closeCamera();
  }
  // <---- Close the ZED camera

  _clockSub.reset();
}

std::unique_lock<std::mutex> ZedCameraOne::lockCameraForCallback()
{
  std::unique_lock<std::mutex> lock(_camUseMutex);
  if (_nodeDeinitialized || _zed == nullptr) {
    lock.unlock();
  }
  return lock;
}

void ZedCameraOne::closeCamera()
{
  if (_zed == nullptr) {
    return;
  }

  RCLCPP_INFO(get_logger(), "=== CLOSING CAMERA ===");
  resetCudaBufferTransport();
  _zed->close();
  _zed.reset();
  RCLCPP_INFO(get_logger(), "=== CAMERA CLOSED ===");
}

void ZedCameraOne::initParameters()
{
  // First: it decides what happens when one of the parameters below is invalid
  sl_tools::getParam(
    shared_from_this(), "general.exit_on_failure", _exitOnFailure,
    _exitOnFailure, " * Exit the process on failure: ");

  // DEBUG parameters
  getDebugParams();

  // SIMULATION parameters
  getSimParams();

  // SVO parameters
  getSvoParams();

  // GENERAL parameters
  getGeneralParams();

  // TOPIC selection parameters
  getTopicEnableParams();

  // Image Parameters
  if (!_svoMode && (!_simMode || SIM_VIDEO_SETTINGS)) {
    getVideoParams();
  }

  // SENSORS parameters
  getSensorsParams();

  // STREAMING SERVER parameters
  getStreamingServerParams();

  // ADVANCED parameters
  getAdvancedParams();
}

void ZedCameraOne::getGeneralParams()
{
  rclcpp::Parameter paramVal;
  RCLCPP_INFO(get_logger(), "=== GENERAL parameters ===");

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  sl_tools::getEnumParam(
    shared_from_this(), "general.sdk_timestamp_clock", "SYSTEM_CLOCK",
    sl::TIMESTAMP_CLOCK::SYSTEM_CLOCK, sl::TIMESTAMP_CLOCK::LAST,
    _sdkTimestampClock, " * SDK timestamp clock: ");

  // 'general.sdk_use_monotonic_clock' is the boolean this parameter replaces: it
  // could only select MONOTONIC_CLOCK. Still honored so that existing
  // configuration files keep working.
  bool legacy_monotonic = false;
  sl_tools::getParam(
    shared_from_this(), "general.sdk_use_monotonic_clock",
    legacy_monotonic, legacy_monotonic);
  if (legacy_monotonic) {
    if (_sdkTimestampClock == sl::TIMESTAMP_CLOCK::SYSTEM_CLOCK) {
      _sdkTimestampClock = sl::TIMESTAMP_CLOCK::MONOTONIC_CLOCK;
      RCLCPP_WARN(
        get_logger(),
        "'general.sdk_use_monotonic_clock' is deprecated. Use "
        "'general.sdk_timestamp_clock: MONOTONIC_CLOCK' instead, or "
        "'MONOTONIC_RAW_CLOCK' to also be immune to NTP/PTP frequency slewing.");
    } else {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "'general.sdk_use_monotonic_clock' is deprecated and ignored: "
        "'general.sdk_timestamp_clock' is set to "
          << sl::toString(_sdkTimestampClock).c_str() << ".");
    }
  }

  _useSdkMonotonicClock = (_sdkTimestampClock != sl::TIMESTAMP_CLOCK::SYSTEM_CLOCK);

  sl_tools::getParam(
    shared_from_this(), "general.max_system_clock_step_ms",
    _maxSysClockStepMs, _maxSysClockStepMs,
    " * Max system clock step [ms]: ", false, -1.0, 1000.0);
#endif

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
  // Only 'IMAGE' and 'IMAGE_CENTER_OF_EXPOSURE' are valid here: 'CURRENT' is not a
  // frame reference, so `sl_tools::getEnumParam` cannot be used on the full enum.
  std::string ts_ref_str = "IMAGE";
  sl_tools::getParam(
    shared_from_this(), "general.timestamp_reference", ts_ref_str, ts_ref_str);
  if (sl_tools::toUpper(ts_ref_str) == "IMAGE_CENTER_OF_EXPOSURE") {
    _tsReference = sl::TIME_REFERENCE::IMAGE_CENTER_OF_EXPOSURE;
  } else {
    if (sl_tools::toUpper(ts_ref_str) != "IMAGE") {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "The value of the parameter 'general.timestamp_reference' is not valid: '"
          << ts_ref_str << "'. Valid values are 'IMAGE' and 'IMAGE_CENTER_OF_EXPOSURE'. "
          "Using the default value.");
    }
    _tsReference = sl::TIME_REFERENCE::IMAGE;
  }
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Timestamp reference: " << sl::toString(_tsReference).c_str());
#endif

  if (!_svoMode && !_simMode) {
    getStreamParams();
  }
  getCameraModelParams();
  getCameraInfoParams();
  getResolutionParams();
  getOpencvCalibrationParam();
}

void ZedCameraOne::getTopicEnableParams()
{
  RCLCPP_INFO(get_logger(), "=== TOPIC selection parameters ===");

  // General topics
  sl_tools::getParam(
    shared_from_this(), "general.publish_status",
    _publishStatus, _publishStatus, " * Publish Status: ");

  // Image topics
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
  sl_tools::getParam(
    shared_from_this(), "video.enable_24bit_output",
    _24bitMode, _24bitMode);
  if (_24bitMode) {
    RCLCPP_INFO(get_logger(), " * Image format: BGR 24-bit");
  } else {
    RCLCPP_INFO(get_logger(), " * Image format: BGRA 32-bit");
  }
#endif
  sl_tools::getParam(
    shared_from_this(), "video.publish_rgb", _publishImgRgb,
    _publishImgRgb, " * Publish RGB image: ");
  sl_tools::getParam(
    shared_from_this(), "video.publish_raw", _publishImgRaw,
    _publishImgRaw, " * Publish Raw images: ");
  sl_tools::getParam(
    shared_from_this(), "video.publish_gray", _publishImgGray,
    _publishImgGray, " * Publish Gray images: ");

  // Sensor topics
  sl_tools::getParam(
    shared_from_this(), "sensors.publish_imu", _publishSensImu,
    _publishSensImu, " * Publish IMU: ");
  sl_tools::getParam(
    shared_from_this(), "sensors.publish_imu_raw", _publishSensImuRaw,
    _publishSensImuRaw, " * Publish IMU Raw: ");
  sl_tools::getParam(
    shared_from_this(), "sensors.publish_cam_imu_transf", _publishSensImuTransf,
    _publishSensImuTransf, " * Publish Camera/IMU Transf.: ");
  sl_tools::getParam(
    shared_from_this(), "sensors.publish_temp", _publishSensTemp,
    _publishSensTemp, " * Publish Temperature: ");

}

void ZedCameraOne::getSvoParams()
{
  rclcpp::Parameter paramVal;

  RCLCPP_INFO(get_logger(), "=== SVO RECORDING parameters ===");

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  std::string enc_preset = "DEFAULT";
  sl_tools::getParam(
    shared_from_this(), "svo.svo_encoding_preset", enc_preset,
    enc_preset, " * SVO Encoding preset: ");
  if (enc_preset == "ULTRAFAST") {
    _svoRecEncodingPreset = sl::SVO_ENCODING_PRESET::ULTRAFAST;
  } else if (enc_preset == "FAST") {
    _svoRecEncodingPreset = sl::SVO_ENCODING_PRESET::FAST;
  } else if (enc_preset == "MEDIUM") {
    _svoRecEncodingPreset = sl::SVO_ENCODING_PRESET::MEDIUM;
  } else if (enc_preset == "SLOW") {
    _svoRecEncodingPreset = sl::SVO_ENCODING_PRESET::SLOW;
  } else {
    if (enc_preset != "DEFAULT") {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "Invalid 'svo.svo_encoding_preset' value: '"
          << enc_preset
          << "'. Valid values: DEFAULT, ULTRAFAST, FAST, MEDIUM, SLOW. Using 'DEFAULT'.");
    }
    _svoRecEncodingPreset = sl::SVO_ENCODING_PRESET::DEFAULT;
  }

  // Read without logging: the value is a secret. Only its presence is reported.
  sl_tools::getParam(
    shared_from_this(), "svo.encryption_key", std::string(),
    _svoRecEncryptionKey);
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * SVO Recording encryption: " <<
      (_svoRecEncryptionKey.empty() ? "DISABLED" : "ENABLED"));
#endif

  RCLCPP_INFO(get_logger(), "=== SVO INPUT parameters ===");

  sl_tools::getParam(
    shared_from_this(), "svo.svo_path", std::string(),
    _svoFilepath);
  if (_svoFilepath.compare("live") == 0) {
    _svoFilepath = "";
  }

  if (_svoFilepath == "") {
    _svoMode = false;
  } else if (_simMode) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "Simulation mode is enabled, the SVO input '"
        << _svoFilepath.c_str() << "' is ignored.");
    _svoFilepath = "";
    _svoMode = false;
  } else {
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * SVO: '" << _svoFilepath.c_str() << "'");
    _svoMode = true;
    sl_tools::getParam(
      shared_from_this(), "svo.use_svo_timestamps",
      _useSvoTimestamp, _useSvoTimestamp,
      " * Use SVO timestamp: ");
    if (_useSvoTimestamp) {
      sl_tools::getParam(
        shared_from_this(), "svo.publish_svo_clock",
        _publishSvoClock, _publishSvoClock,
        " * Publish SVO timestamp: ");
    }

    sl_tools::getParam(shared_from_this(), "svo.svo_loop", _svoLoop, _svoLoop);
    if (_useSvoTimestamp) {
      if (_svoLoop) {
        RCLCPP_WARN(
          get_logger(),
          "SVO Loop is not supported when using SVO timestamps. Loop "
          "playback disabled.");
        _svoLoop = false;
      }
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * SVO Loop: " << (_svoLoop ? "TRUE" : "FALSE"));
    }
    sl_tools::getParam(
      shared_from_this(), "svo.svo_realtime", _svoRealtime,
      _svoRealtime, " * SVO Realtime: ");

    sl_tools::getParam(
      shared_from_this(), "svo.play_from_frame",
      _svoFrameStart, _svoFrameStart,
      " * SVO start frame: ", false, 0);

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
    sl_tools::getParam(
      shared_from_this(), "svo.decryption_key", std::string(),
      _svoDecryptionKey);
#endif
  }
}

void ZedCameraOne::getSimParams()
{
  // SIMULATION active?
  sl_tools::getParam(
    shared_from_this(), "simulation.sim_enabled", _simMode,
    _simMode);

  if (!get_parameter("use_sim_time", _useSimTime)) {
    RCLCPP_WARN(
      get_logger(),
      "The parameter 'use_sim_time' is not available or is not "
      "valid, using the default value.");
  }

  if (_simMode) {
    RCLCPP_INFO(get_logger(), " === SIMULATION MODE ACTIVE ===");
    sl_tools::getParam(
      shared_from_this(), "simulation.sim_address", _simAddr,
      _simAddr, " * Sim. server address: ");
    sl_tools::getParam(
      shared_from_this(), "simulation.sim_port", _simPort,
      _simPort, " * Sim. server port: ");

    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Use Sim Time: " << (_useSimTime ? "TRUE" : "FALSE"));
  } else if (_useSimTime) {
    RCLCPP_WARN(
      get_logger(),
      "The parameter 'use_sim_time' is set to 'true', but simulation "
      "mode is not enabled. UNPREDICTABLE BEHAVIORS EXPECTED.");
  }
}

void ZedCameraOne::getStreamParams()
{
  _streamMode = false;
  if (!_svoMode) {
    sl_tools::getParam(shared_from_this(), "stream.stream_address", std::string(), _streamAddr);
    if (_streamAddr != "") {
#if ENABLE_STREAM_INPUT
      _streamMode = true;
      sl_tools::getParam(shared_from_this(), "stream.stream_port", _streamPort, _streamPort);
      RCLCPP_INFO_STREAM(
        get_logger(), " * Local stream input: " << _streamAddr << ":" << _streamPort);
#else
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "Local stream input is not enabled in this version. This feature will be available later");
      throw sl_tools::NodeFatalError("Invalid configuration");
#endif
    }
  }
}

void ZedCameraOne::getCameraModelParams()
{
  std::string camera_model = "zed";
  sl_tools::getParam(shared_from_this(), "general.camera_model", camera_model, camera_model);
  if (camera_model == "zedxonegs") {
    _camUserModel = sl::MODEL::ZED_XONE_GS;
    if (_svoMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Playing an SVO for " << sl::toString(
          _camUserModel) << " camera model.");
    } else if (_streamMode) {
      RCLCPP_INFO_STREAM(
        get_logger(),
        " + Playing a network stream from a " << sl::toString(_camUserModel) << " camera model.");
    } else if (_simMode) {
      RCLCPP_INFO_STREAM(
        get_logger(),
        " + Simulating a " << sl::toString(_camUserModel) << " camera model.");
    } else if (!IS_JETSON) {
      RCLCPP_ERROR_STREAM(
        get_logger(), "Camera model " << sl::toString(
          _camUserModel).c_str() << " is available only with NVIDIA Jetson devices.");
      throw sl_tools::NodeFatalError("Invalid configuration");
    }
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
  } else if (camera_model == "zedxonecore") {
    _camUserModel = sl::MODEL::ZED_XONE_CORE;
    if (_svoMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Playing an SVO for " << sl::toString(
          _camUserModel) << " camera model.");
    } else if (_streamMode) {
      RCLCPP_INFO_STREAM(
        get_logger(),
        " + Playing a network stream from a " << sl::toString(_camUserModel) << " camera model.");
    } else if (_simMode) {
      RCLCPP_INFO_STREAM(
        get_logger(),
        " + Simulating a " << sl::toString(_camUserModel) << " camera model.");
    } else if (!IS_JETSON) {
      RCLCPP_ERROR_STREAM(
        get_logger(), "Camera model " << sl::toString(
          _camUserModel).c_str() << " is available only with NVIDIA Jetson devices.");
      throw sl_tools::NodeFatalError("Invalid configuration");
    }
#endif
  } else if (camera_model == "zedxone4k") {
    _camUserModel = sl::MODEL::ZED_XONE_UHD;
    if (_svoMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Playing an SVO for " << sl::toString(
          _camUserModel) << " camera model.");
    } else if (_streamMode) {
      RCLCPP_INFO_STREAM(
        get_logger(),
        " + Playing a network stream from a " << sl::toString(_camUserModel) << " camera model.");
    } else if (_simMode) {
      RCLCPP_INFO_STREAM(
        get_logger(),
        " + Simulating a " << sl::toString(_camUserModel) << " camera model.");
    } else if (!IS_JETSON) {
      RCLCPP_ERROR_STREAM(
        get_logger(), "Camera model " << sl::toString(
          _camUserModel).c_str() << " is available only with NVIDIA Jetson devices.");
      throw sl_tools::NodeFatalError("Invalid configuration");
    }
  } else if (camera_model == "zedxonehdr") {
    _camUserModel = sl::MODEL::ZED_XONE_HDR;
    if (_svoMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Playing an SVO for "
          << sl::toString(_camUserModel)
          << " camera model.");
    } else if (_streamMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Playing a network stream from a "
          << sl::toString(_camUserModel)
          << " camera model.");
    } else if (_simMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Simulating a "
          << sl::toString(_camUserModel)
          << " camera model.");
    } else if (!IS_JETSON) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "Camera model " << sl::toString(_camUserModel).c_str()
                        << " is available only with NVIDIA Jetson devices.");
      throw sl_tools::NodeFatalError("Invalid configuration");
    }
  } else {
    RCLCPP_ERROR_STREAM(
      get_logger(),
      "Camera model not valid in parameter values: " << camera_model);
  }
  RCLCPP_INFO_STREAM(get_logger(), " * Camera model: " << camera_model << " - " << _camUserModel);
}

void ZedCameraOne::getCameraInfoParams()
{
  sl_tools::getParam(
    shared_from_this(), "general.camera_name", _cameraName, _cameraName, " * Camera name: ");
  if (_simMode) {
    // The framerate of a simulated camera is decided by the simulator (`FPS`
    // field of the `ZED Camera One Helper` Action Graph node), not by this
    // parameter. The value below is only used to size the diagnostic windows
    // until the real streamed rate is read in `processCameraInformation()`.
    sl_tools::getParam(
      shared_from_this(), "general.grab_frame_rate", _camGrabFrameRate, _camGrabFrameRate,
      " * Camera framerate: ", false, 15,
      120);
    RCLCPP_INFO(
      get_logger(),
      " * [Simulation mode] The streamed framerate is defined by the "
      "simulator and will replace the value above");
  } else if (!_svoMode) {
    sl_tools::getParam(
      shared_from_this(), "general.serial_number", _camSerialNumber, _camSerialNumber,
      " * Camera SN: ");
    sl_tools::getParam(shared_from_this(), "general.camera_id", _camId, _camId, " * Camera ID: ");
    sl_tools::getParam(
      shared_from_this(), "general.camera_timeout_sec", _camTimeoutSec, _camTimeoutSec,
      " * Camera timeout [sec]: ", false, 0, 9999);
    sl_tools::getParam(
      shared_from_this(), "general.camera_max_reconnect", _maxReconnectTemp, _maxReconnectTemp,
      " * Camera reconnection temptatives: ", false, 0, 9999);
    sl_tools::getEnumParam(
      shared_from_this(), "general.bus_type", "AUTO",
      sl::BUS_TYPE::USB, sl::BUS_TYPE::LAST, _camBusType,
      " * Camera bus type: ");
    sl_tools::getParam(
      shared_from_this(), "general.grab_frame_rate", _camGrabFrameRate, _camGrabFrameRate,
      " * Camera framerate: ", false, 15,
      120);
  }
  double pub_frame_rate = _pubFrameRate;
  sl_tools::getParam(
    shared_from_this(), "general.pub_frame_rate", pub_frame_rate, pub_frame_rate,
    " * Publish framerate [Hz]: ", true, 0.0, 120.0);
  _pubFrameRate = pub_frame_rate;
  sl_tools::getParam(
    shared_from_this(), "general.sync_pub_to_timestamp", _syncPubToTs, _syncPubToTs,
    " * Sync publishing to HW timestamp: ");
  sl_tools::getParam(
    shared_from_this(), "general.gpu_id", _gpuId, _gpuId, " * GPU ID: ", false, -1, 256);

  sl_tools::getParam(
    shared_from_this(), "general.buffer_backend", _bufferBackend, _bufferBackend,
    " * Buffer backend: ");
  if (_bufferBackend != "cuda" && _bufferBackend != "cpu") {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "Not valid 'general.buffer_backend' value: '" << _bufferBackend
                                                    << "'. Using 'cuda' instead.");
    _bufferBackend = "cuda";
  }
}

void ZedCameraOne::getResolutionParams()
{
  if (_simMode) {
    // `InitParameters::camera_resolution` is not used for a stream input: the
    // resolution is the one configured in the simulator (`Resolution` field of
    // the `ZED Camera One Helper` Action Graph node) and is read back from the
    // stream in `processCameraInformation()`.
    RCLCPP_INFO(
      get_logger(),
      " * [Simulation mode] The streamed resolution is defined by the "
      "simulator");
    _camResol = sl::RESOLUTION::AUTO;
  } else if (!_svoMode) {
    std::string resol = "AUTO";
    sl_tools::getParam(shared_from_this(), "general.grab_resolution", resol, resol);
    if (resol == "AUTO") {
      _camResol = sl::RESOLUTION::AUTO;
    } else if (resol == "HD4K" && _camUserModel == sl::MODEL::ZED_XONE_UHD) {
      _camResol = sl::RESOLUTION::HD4K;
    } else if (resol == "QHDPLUS" && _camUserModel == sl::MODEL::ZED_XONE_UHD) {
      _camResol = sl::RESOLUTION::QHDPLUS;
    } else if (resol == "HD1536" && _camUserModel == sl::MODEL::ZED_XONE_HDR) {
      _camResol = sl::RESOLUTION::HD1536;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
    } else if (resol == "XVGA" && _camUserModel == sl::MODEL::ZED_XONE_HDR) {
      _camResol = sl::RESOLUTION::XVGA;
    } else if (resol == "TXGA" && _camUserModel == sl::MODEL::ZED_XONE_HDR) {
      _camResol = sl::RESOLUTION::TXGA;
#endif
    } else if (resol == "HD1200" && _camUserModel != sl::MODEL::ZED_XONE_HDR) {
      _camResol = sl::RESOLUTION::HD1200;
    } else if (resol == "HD1080" && _camUserModel != sl::MODEL::ZED_XONE_HDR) {
      _camResol = sl::RESOLUTION::HD1080;
    } else if (resol == "SVGA" && _camUserModel != sl::MODEL::ZED_XONE_HDR &&
      _camUserModel != sl::MODEL::ZED_XONE_UHD)
    {
      _camResol = sl::RESOLUTION::SVGA;
    } else {
      RCLCPP_WARN(
        get_logger(), "Not valid 'general.grab_resolution' value: '%s'. Using 'AUTO' setting.",
        resol.c_str());
      _camResol = sl::RESOLUTION::AUTO;
    }
    RCLCPP_INFO_STREAM(get_logger(), " * Camera resolution: " << sl::toString(_camResol).c_str());
  }

  std::string out_resol = "NATIVE";
  sl_tools::getParam(shared_from_this(), "general.pub_resolution", out_resol, out_resol);
  if (out_resol == "NATIVE") {
    _pubResolution = PubRes::NATIVE;
  } else if (out_resol == "CUSTOM") {
    _pubResolution = PubRes::CUSTOM;
  } else {
    RCLCPP_WARN(
      get_logger(),
      "Not valid 'general.pub_resolution' value: '%s'. Using default setting instead.",
      out_resol.c_str());
    out_resol = "NATIVE";
    _pubResolution = PubRes::NATIVE;
  }
  RCLCPP_INFO_STREAM(get_logger(), " * Publishing resolution: " << out_resol.c_str());

  if (_pubResolution == PubRes::CUSTOM) {
    sl_tools::getParam(
      shared_from_this(), "general.pub_downscale_factor", _customDownscaleFactor,
      _customDownscaleFactor, " * Publishing downscale factor: ", false, 1.0,
      5.0);
  } else {
    _customDownscaleFactor = 1.0;
  }
}

void ZedCameraOne::getOpencvCalibrationParam()
{
  sl_tools::getParam(
    shared_from_this(), "general.optional_opencv_calibration_file", _opencvCalibFile,
    _opencvCalibFile,
    " * OpenCV custom calibration: ");
}

void ZedCameraOne::getStreamingServerParams()
{
  rclcpp::Parameter paramVal;

  rcl_interfaces::msg::ParameterDescriptor read_only_descriptor;
  read_only_descriptor.read_only = true;

  RCLCPP_INFO(get_logger(), "=== STREAMING SERVER parameters ===");

  bool stream_server = false;
  sl_tools::getParam(
    shared_from_this(), "stream_server.stream_enabled",
    stream_server, stream_server, " * Stream enabled: ");
  _streamingServerRequired = stream_server;

  std::string codec = "H264";
  sl_tools::getParam(shared_from_this(), "stream_server.codec", codec, codec);
  if (codec == "H264") {
    _streamingServerCodec = sl::STREAMING_CODEC::H264;
    RCLCPP_INFO(get_logger(), " * Stream codec: H264");
  } else if (codec == "H265") {
    _streamingServerCodec = sl::STREAMING_CODEC::H265;
    RCLCPP_INFO(get_logger(), " * Stream codec: H265");
  } else {
    _streamingServerCodec = sl::STREAMING_CODEC::H264;
    RCLCPP_WARN_STREAM(
      get_logger(),
      "Invalid value for the parameter 'stream_server.codec': " << codec <<
        ". Using the default value.");
    RCLCPP_INFO(get_logger(), " * Stream codec: H264");
  }

  sl_tools::getParam(
    shared_from_this(), "stream_server.port",
    _streamingServerPort, _streamingServerPort,
    " * Stream port:", false, 1024, 65535);
  sl_tools::getParam(
    shared_from_this(), "stream_server.bitrate",
    _streamingServerBitrate, _streamingServerBitrate,
    " * Stream bitrate:", false, 1000, 60000);
  sl_tools::getParam(
    shared_from_this(), "stream_server.gop_size",
    _streamingServerGopSize, _streamingServerGopSize,
    " * Stream GOP size:", false, -1, 256);
  sl_tools::getParam(
    shared_from_this(), "stream_server.chunk_size",
    _streamingServerChunckSize, _streamingServerChunckSize,
    " * Stream Chunk size:", false, 1024, 65000);
  sl_tools::getParam(
    shared_from_this(), "stream_server.adaptative_bitrate",
    _streamingServerAdaptiveBitrate,
    _streamingServerAdaptiveBitrate, " * Adaptative bitrate:");
  sl_tools::getParam(
    shared_from_this(), "stream_server.target_framerate",
    _streamingServerTargetFramerate,
    _streamingServerTargetFramerate, " * Target frame rate:");
}

void ZedCameraOne::getAdvancedParams()
{
  rclcpp::Parameter paramVal;

  rcl_interfaces::msg::ParameterDescriptor read_only_descriptor;
  read_only_descriptor.read_only = true;

  RCLCPP_INFO(get_logger(), "=== ADVANCED parameters ===");

  sl_tools::getParam(
    shared_from_this(), "advanced.change_thread_priority",
    _changeThreadSched, _changeThreadSched,
    " * Change thread priority: ");

  if (_changeThreadSched) {
    sl_tools::getParam(
      shared_from_this(), "advanced.thread_sched_policy",
      _threadSchedPolicy, _threadSchedPolicy,
      " * Thread sched. policy: ");

    if (_threadSchedPolicy == "SCHED_FIFO" || _threadSchedPolicy == "SCHED_RR") {
      if (!sl_tools::checkRoot()) {
        RCLCPP_WARN_STREAM(
          get_logger(),
          "'sudo' permissions required to set "
            << _threadSchedPolicy
            << " thread scheduling policy. Using Linux "
            "default [SCHED_OTHER]");
        _threadSchedPolicy = "SCHED_OTHER";
      } else {
        sl_tools::getParam(
          shared_from_this(), "advanced.thread_grab_priority",
          _threadPrioGrab, _threadPrioGrab,
          " * Grab thread priority: ");
        sl_tools::getParam(
          shared_from_this(), "advanced.thread_sensor_priority",
          _threadPrioSens, _threadPrioSens,
          " * Sensors thread priority: ");
      }
    }
  }
}

void ZedCameraOne::getDebugParams()
{
  rclcpp::Parameter paramVal;

  RCLCPP_INFO(get_logger(), "=== DEBUG parameters ===");

  sl_tools::getParam(
    shared_from_this(), "debug.sdk_verbose", _sdkVerbose,
    _sdkVerbose, " * SDK Verbose: ", false, 0, 1000);
  sl_tools::getParam(
    shared_from_this(), "debug.sdk_verbose_log_file",
    _sdkVerboseLogFile, _sdkVerboseLogFile,
    " * SDK Verbose File: ");
  sl_tools::getParam(
    shared_from_this(), "debug.use_pub_timestamps",
    _usePubTimestamps, _usePubTimestamps,
    " * Use Pub Timestamps: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_common", _debugCommon,
    _debugCommon, " * Debug Common: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_dyn_params",
    _debugDynParams, _debugDynParams,
    " * Debug Dynamic Parameters: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_video_depth",
    _debugVideoDepth, _debugVideoDepth,
    " * Debug Image/Depth: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_camera_controls",
    _debugCamCtrl, _debugCamCtrl,
    " * Debug Camera Controls: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_sensors", _debugSensors,
    _debugSensors, " * Debug Sensors: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_streaming",
    _debugStreaming, _debugStreaming, " * Debug Streaming: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_advanced", _debugAdvanced,
    _debugAdvanced, " * Debug Advanced: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_sim", _debugSim,
    _debugSim, " * Debug Simulation: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_tf", _debugTf, _debugTf,
    " * Debug TF: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_nitros", _debugNitros,
    _debugNitros, " * Debug Nitros: ");

  // Set debug mode

  _debugMode = _debugCommon || _debugDynParams || _debugVideoDepth ||
    _debugCamCtrl || _debugSensors || _debugStreaming ||
    _debugAdvanced || _debugTf || _debugNitros || _debugSim;

  if (_debugMode) {
    rcutils_ret_t res = rcutils_logging_set_logger_level(
      get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG);

    if (res != RCUTILS_RET_OK) {
      RCLCPP_INFO(get_logger(), "Error setting DEBUG level for logger");
    } else {
      RCLCPP_INFO(get_logger(), " + Debug Mode enabled +");
    }
  } else {
    rcutils_ret_t res = rcutils_logging_set_logger_level(
      get_logger().get_name(), RCUTILS_LOG_SEVERITY_INFO);

    if (res != RCUTILS_RET_OK) {
      RCLCPP_INFO(get_logger(), "Error setting INFO level for logger");
    }
  }

  DEBUG_STREAM_COMM(
    "[ROS2] Using RMW_IMPLEMENTATION "
      << rmw_get_implementation_identifier());

  const char * nitrosReason = "not_available";

#ifdef FOUND_ISAAC_ROS_NITROS
  nitrosReason = "enabled";

  sl_tools::getParam(
    shared_from_this(), "debug.disable_nitros",
    _nitrosDisabled, _nitrosDisabled);

  bool nitrosDisabledByParam = _nitrosDisabled;

  if (nitrosDisabledByParam) {
    nitrosReason = "param_debug.disable_nitros";
  }

  if (!_nitrosDisabled && _usingIPC) {
    RCLCPP_WARN(
      get_logger(),
      "NITROS transport is incompatible with ROS 2 Intra-Process Communication "
      "(IPC). NITROS will be disabled. To use NITROS, launch with "
      "enable_ipc:=false. NITROS provides its own zero-copy transport, "
      "so disabling IPC does not reduce performance.");
    _nitrosDisabled = true;
    nitrosReason = "auto_disabled_ipc_incompatibility";
  }

  if (nitrosDisabledByParam) {
    RCLCPP_WARN(
      get_logger(),
      "NITROS is available, but is disabled by 'debug.disable_nitros'");
  }
#else
  _nitrosDisabled = true;  // Force disable NITROS if not available
#endif

  RCLCPP_DEBUG(
    get_logger(),
    "Transport summary: IPC=%s, NITROS=%s, reason=%s",
    _usingIPC ? "enabled" : "disabled",
    _nitrosDisabled ? "disabled" : "enabled",
    nitrosReason);
}

void ZedCameraOne::initNode()
{
  // Stop the timer for "one shot" initialization
  _initTimer->cancel();

  // Never let an error escape: it would end the executor of the container,
  // and with it every other node of the process
  try {
    initNodeImpl();
  } catch (const sl_tools::NodeFatalError & e) {
    stopOnFatalError(e.what());
  } catch (const std::exception & e) {
    stopOnFatalError(std::string("Initialization error: ") + e.what());
  } catch (...) {
    stopOnFatalError("Unknown initialization error");
  }
}

void ZedCameraOne::initNodeImpl()
{
  // ----> Diagnostic initialization
  std::string info = sl::toString(_camUserModel).c_str();
  _diagUpdater.add(
    info, this,
    &ZedCameraOne::callback_updateDiagnostic);
  std::string hw_id = std::string("Stereolabs camera: ") + _cameraName;
  _diagUpdater.setHardwareID(hw_id);
  // <---- Diagnostic initialization

  // Parameters initialization
  initParameters();

  // Services initialization
  initServices();

  // ----> Start camera
  if (!startCamera()) {
    throw sl_tools::NodeFatalError("The camera could not be started");
  }
  // <---- Start camera

  // Callback when the node is destroyed
  // This is used to stop the camera when the node is destroyed
  // and to stop the timers

  // Close camera callback before shutdown
  using rclcpp::contexts::get_global_default_context;
#ifndef FOUND_FOXY
  _preShutdownHandle =
#endif
  get_global_default_context()->add_pre_shutdown_callback(
    [this]() {
      DEBUG_COMM("ZED X One Component is shutting down");
      deInitNode();
      DEBUG_COMM("ZED X One Component is shutting down - done");
    });

  // Dynamic parameters callback
  _paramChangeCallbackHandle = add_on_set_parameters_callback(
    std::bind(&ZedCameraOne::callback_dynamicParamChange, this, _1));
}

void ZedCameraOne::initServices()
{
  RCLCPP_INFO(get_logger(), "=== SERVICES ===");

  std::string srv_name;
  std::string srv_prefix = "~/";

  // Enable Streaming
  srv_name = srv_prefix + _srvEnableStreamingName;
  _srvEnableStreaming = create_service<std_srvs::srv::SetBool>(
    srv_name,
    std::bind(&ZedCameraOne::callback_enableStreaming, this, _1, _2, _3));
  RCLCPP_INFO(get_logger(), " * '%s'", _srvEnableStreaming->get_service_name());

  // Start SVO Recording
  srv_name = srv_prefix + _srvStartSvoRecName;
  _srvStartSvoRec = create_service<zed_msgs::srv::StartSvoRec>(
    srv_name, std::bind(&ZedCameraOne::callback_startSvoRec, this, _1, _2, _3));
  RCLCPP_INFO_STREAM(
    get_logger(), " * Advertised on service: '"
      << _srvStartSvoRec->get_service_name()
      << "'");
  // Stop SVO Recording
  srv_name = srv_prefix + _srvStopSvoRecName;
  _srvStopSvoRec = create_service<std_srvs::srv::Trigger>(
    srv_name, std::bind(&ZedCameraOne::callback_stopSvoRec, this, _1, _2, _3));
  RCLCPP_INFO_STREAM(
    get_logger(), " * Advertised on service: '"
      << _srvStopSvoRec->get_service_name()
      << "'");

  // Pause/resume SVO Recording
  srv_name = srv_prefix + _srvPauseSvoRecName;
  _srvPauseSvoRec = create_service<std_srvs::srv::SetBool>(
    srv_name, std::bind(&ZedCameraOne::callback_pauseSvoRec, this, _1, _2, _3));
  RCLCPP_INFO_STREAM(
    get_logger(), " * Advertised on service: '"
      << _srvPauseSvoRec->get_service_name()
      << "'");

  // Pause SVO (only if the realtime playing mode is disabled)
  if (_svoMode) {
    if (!_svoRealtime) {
      srv_name = srv_prefix + _srvToggleSvoPauseName;
      _srvPauseSvo = create_service<std_srvs::srv::Trigger>(
        srv_name,
        std::bind(&ZedCameraOne::callback_pauseSvoInput, this, _1, _2, _3));
      RCLCPP_INFO_STREAM(
        get_logger(), " * Advertised on service: '"
          << _srvPauseSvo->get_service_name()
          << "'");
    }
    // Set Service for SVO frame
    srv_name = srv_prefix + _srvSetSvoFrameName;
    _srvSetSvoFrame = create_service<zed_msgs::srv::SetSvoFrame>(
      srv_name, std::bind(&ZedCameraOne::callback_setSvoFrame, this, _1, _2, _3));
    RCLCPP_INFO_STREAM(
      get_logger(), " * Advertised on service: '"
        << _srvSetSvoFrame->get_service_name()
        << "'");
  }

  if (!_svoMode && !_simMode && !_streamMode) {
    // Reboot the camera
    srv_name = srv_prefix + _srvRebootName;
    _srvReboot = create_service<std_srvs::srv::Trigger>(
      srv_name, std::bind(&ZedCameraOne::callback_reboot, this, _1, _2, _3));
    RCLCPP_INFO_STREAM(
      get_logger(), " * Advertised on service: '"
        << _srvReboot->get_service_name()
        << "'");
  }
}

bool ZedCameraOne::startCamera()
{
  RCLCPP_INFO(get_logger(), "=== STARTING CAMERA ===");

  createZedObject();
  logSdkVersion();
  setupTf2();
  initSubscribers();
  configureZedInput();
  setZedInitParams();

  if (!openZedCamera()) {
    return false;
  }

  _uptimer.tic();

  // ----> Set SVO first frame if required
  if (_svoMode && _svoFrameStart != 0) {
    int svo_frames = _zed->getSVONumberOfFrames();

    if (_svoFrameStart > svo_frames) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "The SVO contains "
          << svo_frames
          << " frames. The requested starting frame ("
          << _svoFrameStart << ") is invalid.");
      return false;
    }

    {
      std::lock_guard<std::mutex> grab_lock(_grabMutex);
      _zed->setSVOPosition(_svoFrameStart);
    }
    RCLCPP_WARN_STREAM(
      get_logger(),
      "SVO playing from frame #" << _svoFrameStart);
  }
  // <---- Set SVO first frame if required

  processCameraInformation();
  initTFCoordFrameNames();
  setupCameraInfoMessages();
  initPublishers();
  initializeTimestamp();
  initializeDiagnosticStatistics();

  // Prepare the CUDA transport before starting the grab thread that uses it
  initCudaBufferTransport();

  initThreadsAndTimers();

  return true;
}

// Helper functions for startCamera()

void ZedCameraOne::createZedObject()
{
  _zed = std::make_shared<sl::CameraOne>();
}

void ZedCameraOne::logSdkVersion()
{
  RCLCPP_INFO(
    get_logger(), "ZED SDK Version: %d.%d.%d - Build %s",
    ZED_SDK_MAJOR_VERSION, ZED_SDK_MINOR_VERSION,
    ZED_SDK_PATCH_VERSION, ZED_SDK_BUILD_ID);
}

void ZedCameraOne::setupTf2()
{
  _tfBroadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  _staticImuTfPublished = false;
  // The static broadcaster works with intra-process communication: it
  // disables it for `/tf_static` (Humble), or the transient local durability
  // is supported in intra-process (Jazzy and newer). Not with Foxy.
#ifdef FOUND_FOXY
  _staticTfAvailable = !_usingIPC;
#else
  _staticTfAvailable = true;
#endif
  if (_staticTfAvailable) {
    _staticTfBroadcaster = std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);
  } else {
    _staticTfBroadcaster.reset();
  }
}

void ZedCameraOne::configureZedInput()
{
  if (_simMode) {
    RCLCPP_INFO_STREAM(
      get_logger(), "=== CONNECTING TO THE SIMULATION SERVER ["
        << _simAddr.c_str() << ":" << _simPort << "] ===");

    _initParams.input.setFromStream(
      _simAddr.c_str(),
      static_cast<unsigned short>(_simPort));
    return;
  }

  if (!_svoFilepath.empty()) {
    RCLCPP_INFO(get_logger(), "=== SVO OPENING ===");
    _initParams.input.setFromSVOFile(_svoFilepath.c_str());
    _initParams.svo_real_time_mode = _svoRealtime;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
    _initParams.svo_decryption_key = _svoDecryptionKey.c_str();
#endif
    _svoMode = true;
    return;
  }

  if (!_streamAddr.empty()) {
    RCLCPP_INFO(get_logger(), "=== LOCAL STREAMING OPENING ===");
    _initParams.input.setFromStream(
      _streamAddr.c_str(),
      static_cast<unsigned short>(_streamPort));
    _streamMode = true;
    return;
  }
  RCLCPP_INFO(get_logger(), "=== CAMERA OPENING ===");
  _initParams.camera_fps = _camGrabFrameRate;
  _initParams.camera_resolution = static_cast<sl::RESOLUTION>(_camResol);

  if (_camSerialNumber > 0) {
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 51
    _initParams.input.setFromSerialNumber(_camSerialNumber, sl::BUS_TYPE::GMSL);
#else
    _initParams.input.setFromSerialNumber(_camSerialNumber);
#endif
  } else if (_camId >= 0) {
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 51
    _initParams.input.setFromCameraID(_camId, sl::BUS_TYPE::GMSL, sl::CAMERA_TYPE::MONO);
#else
    // 'general.bus_type' decides where to look. GMSL was hard-coded here, which
    // filters out a camera reached over MIPI or through a Holoscan sensor bridge:
    // the ZED SDK matches the bus type against the camera transport exactly.
    _initParams.input.setFromCameraID(_camId, _camBusType);
#endif
  }
}

void ZedCameraOne::setZedInitParams()
{
  _initParams.async_grab_camera_recovery = true;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
  _initParams.imu_sampling_rate = _ImuSamplingRate;
  _initParams.imu_accelerometer_range = _ImuAccelRange;
  _initParams.imu_gyroscope_range = _ImuGyroRange;
#endif
  _initParams.camera_image_flip = sl::FLIP_MODE::OFF;
  _initParams.coordinate_system = ROS_COORDINATE_SYSTEM;
  _initParams.coordinate_units = ROS_MEAS_UNITS;
  // 'QHDPLUS' exists only in HDR mode: without HDR, the ZED SDK changes the
  // mode and does not open the camera
  if (_camResol == sl::RESOLUTION::QHDPLUS && !_enableHDR) {
    RCLCPP_WARN(
      get_logger(),
      "'general.grab_resolution' QHDPLUS is only available in HDR mode: HDR is enabled "
      "although 'video.enable_hdr' is false.");
    _enableHDR = true;
  }
  _initParams.enable_hdr = _enableHDR;
  if (!_opencvCalibFile.empty()) {
    _initParams.optional_opencv_calibration_file = _opencvCalibFile.c_str();
  }
  _initParams.sdk_verbose = _sdkVerbose;
  _initParams.sdk_verbose_log_file = _sdkVerboseLogFile.c_str();
}

bool ZedCameraOne::openZedCamera()
{
  _grabStatus = sl::ERROR_CODE::LAST;

  // Tell sl_tools whether timestamps come from a replay source (SVO or
  // simulation) so slTime2Ros bypasses the live monotonic-clock offset for
  // values that are not generated by the host monotonic clock.
  sl_tools::setSdkReplayMode(_svoMode || _simMode);

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  if (_useSdkMonotonicClock) {
    sl::Camera::setTimestampClock(_sdkTimestampClock);
    if (sl::Camera::getTimestampClock() != _sdkTimestampClock) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "Another node in this process already set the SDK timestamp clock to "
          << sl::toString(sl::Camera::getTimestampClock()).c_str()
          << "; this node's 'general.sdk_timestamp_clock' request was ignored.");
      _useSdkMonotonicClock = false;
    } else {
      RCLCPP_INFO_STREAM(
        get_logger(),
        "SDK timestamp clock set to " << sl::toString(_sdkTimestampClock).c_str()
                                      << " (process-wide).");
    }
  } else {
    // The step clamp only exists to keep SYSTEM_CLOCK timestamps coherent across a
    // backward host-clock adjustment: monotonic clocks never step. Applying it
    // there would be a no-op, and would warn for nothing when the
    // 'ZED_SDK_MAX_SYSTEM_CLOCK_STEP_MS' environment variable is in use.
    sl::setMaxSystemClockStepMs(static_cast<float>(_maxSysClockStepMs));
    RCLCPP_INFO_STREAM(
      get_logger(),
      "SDK max system clock step set to " << _maxSysClockStepMs << " ms (process-wide)"
                                          << (_maxSysClockStepMs <
      0.0 ? ": clamping disabled, steps land instantly." :
      (_maxSysClockStepMs == 0.0 ? ": the offset captured on first use is frozen." : ".")));
  }
#endif

  // Negative codes are warnings: the camera is open, but with a fallback.
  // Retrying `open()` would fail on an already opened camera. A warning can
  // also come with a camera that is not open: that is a failure,
  // the negative code is kept and not retried.
  auto openCamera = [this]() {
      _connStatus = _zed->open(_initParams);
      if (_connStatus < sl::ERROR_CODE::SUCCESS && !_zed->isOpened()) {
        RCLCPP_ERROR_STREAM(
          get_logger(),
          "The camera could not be opened with the requested settings (" << sl::toString(
            _connStatus).c_str() << "). Check the ZED SDK messages above.");
      } else if (_connStatus < sl::ERROR_CODE::SUCCESS) {
        RCLCPP_WARN_STREAM(
          get_logger(),
          "Camera opened with a warning (" << sl::toString(
            _connStatus).c_str()
                                           << "). Check the ZED SDK messages above for the setting that was changed.");
        _connStatus = sl::ERROR_CODE::SUCCESS;
      }
    };

  // A stereo camera makes `open()` fail with MODULE_NOT_COMPATIBLE: say that
  // the camera needs the stereo node instead of retrying
  if (!_simMode && !_svoMode && !_streamMode && _camSerialNumber > 0) {
    sl::MODEL model;
    if (!sl_tools::findDeviceBySerial(sl::CameraOne::getDeviceList(), _camSerialNumber, model) &&
      sl_tools::findDeviceBySerial(sl::Camera::getDeviceList(), _camSerialNumber, model))
    {
      const std::string launch_value = sl_tools::cameraModelLaunchValue(model);
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "The camera with S/N " << _camSerialNumber << " is a "
                               << sl::toString(
          model).c_str()
                               << ", a stereo camera that this node cannot open: set 'camera_model' to "
                               << (launch_value.empty() ? "its model" : "'" + launch_value + "'")
                               << " to start the stereo camera node.");
      return false;
    }
  }

  openCamera();

  // ----> Wait for the simulation server
  // The simulator is often not streaming yet when the node starts, so keep
  // retrying the connection until it is accepted, the timeout expires, or the
  // user stops the node.
  if (_simMode && _connStatus != sl::ERROR_CODE::SUCCESS) {
    const auto connectStart = std::chrono::steady_clock::now();

    while (_connStatus != sl::ERROR_CODE::SUCCESS) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "Error connecting to the simulation server: "
          << sl::toString(_connStatus).c_str() << ". Retrying...");
      _diagUpdater.force_update();
      rclcpp::sleep_for(std::chrono::seconds(SIM_CONN_RETRY_PERIOD_SEC));

      if (!rclcpp::ok() || _threadStop) {
        RCLCPP_INFO(get_logger(), "ZED activation interrupted by user.");
        return false;
      }

      const double elapsed_sec =
        std::chrono::duration<double>(
        std::chrono::steady_clock::now() - connectStart).count();

      if (elapsed_sec > SIM_CONN_TIMEOUT_SEC) {
        RCLCPP_ERROR_STREAM(
          get_logger(),
          "Simulation server connection timeout. Please verify that the "
          "simulator is running and that 'simulation.sim_address' ["
            << _simAddr.c_str() << "] and 'simulation.sim_port' [" << _simPort
            << "] are correct.");
        return false;
      }

      openCamera();
    }
  }
  // <---- Wait for the simulation server

  // ----> Wait for the camera
  // The camera can be busy for a few seconds, e.g. while another node of the
  // same device opens its own camera: retry as the stereo node does, for
  // `general.camera_timeout_sec` x `general.camera_max_reconnect` seconds
  auto retryable = [](sl::ERROR_CODE err) {
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
      if (err == sl::ERROR_CODE::DRIVER_FAILURE) {return false;}
#endif
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
      if (err == sl::ERROR_CODE::CAMERA_EXCEEDS_BANDWIDTH) {return false;}
#endif
      // A warning with a camera that is not open: the settings do not work
      if (err < sl::ERROR_CODE::SUCCESS) {return false;}
      return err != sl::ERROR_CODE::INVALID_CALIBRATION_FILE;
    };

  if (!_simMode && !_svoMode && !_streamMode) {
    const auto connectStart = std::chrono::steady_clock::now();
    const int timeout_sec = _camTimeoutSec * _maxReconnectTemp;

    while (_connStatus != sl::ERROR_CODE::SUCCESS && retryable(_connStatus)) {
      const double elapsed_sec =
        std::chrono::duration<double>(
        std::chrono::steady_clock::now() - connectStart).count();
      if (elapsed_sec + _camTimeoutSec > timeout_sec) {
        break;
      }

      RCLCPP_WARN_STREAM(
        get_logger(),
        "Error opening camera: " << sl::toString(_connStatus).c_str()
                                 << ". Retrying in " << _camTimeoutSec << " sec...");
      _diagUpdater.force_update();
      rclcpp::sleep_for(std::chrono::seconds(_camTimeoutSec));

      if (!rclcpp::ok()) {
        RCLCPP_INFO(get_logger(), "ZED activation interrupted by user.");
        return false;
      }

      openCamera();
    }
  }
  // <---- Wait for the camera

  if (_connStatus != sl::ERROR_CODE::SUCCESS) {

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
    if (_connStatus == sl::ERROR_CODE::DRIVER_FAILURE) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "ZED X Driver failure: " << sl::toVerbose(_connStatus)
                                 << ". Please verify that the ZED drivers "
          "are correctly installed.");
      return false;
    }
#endif

    if (_connStatus == sl::ERROR_CODE::INVALID_CALIBRATION_FILE) {
      if (_opencvCalibFile.empty()) {
        RCLCPP_ERROR_STREAM(
          get_logger(), "Calibration file error: "
            << sl::toVerbose(_connStatus));
      } else {
        RCLCPP_ERROR_STREAM(
          get_logger(),
          "If you are using a custom OpenCV calibration file, please check "
          "the correctness of the path of the calibration file "
          "in the parameter 'general.optional_opencv_calibration_file': '"
            << _opencvCalibFile << "'.");
        RCLCPP_ERROR(
          get_logger(),
          "If the file exists, it may contain invalid information.");
      }
      return false;
    }

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
    if (_connStatus == sl::ERROR_CODE::CAMERA_EXCEEDS_BANDWIDTH) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "GMSL PHY CSI bandwidth overflow detected: " << sl::toVerbose(
          _connStatus)
                                                     <<
          ". Please reduce the camera resolution or FPS, adjust GMSL branching/hardware, or consult the GMSL documentation for platform limits.");
      return false;
    }
#endif

    if (_svoMode) {
      RCLCPP_WARN(
        get_logger(), "Error opening SVO: %s",
        sl::toString(_connStatus).c_str());
      return false;
    } else if (_streamMode) {
      RCLCPP_WARN(
        get_logger(), "Error opening Local Stream: %s",
        sl::toString(_connStatus).c_str());
      return false;
    } else {
      RCLCPP_WARN(
        get_logger(), "Error opening camera: %s",
        sl::toString(_connStatus).c_str());
      RCLCPP_INFO(get_logger(), "Please verify the camera connection");
      return false;
    }
  } else {
    DEBUG_STREAM_COMM("Opening successfull");
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
    if (_useSdkMonotonicClock && !_svoMode && !_simMode) {
      const sl::Timestamp sdk_now = sl::getCurrentTimeStamp();
      const rclcpp::Time ros_now = get_clock()->now();
      const int64_t offset_ns =
        static_cast<int64_t>(ros_now.nanoseconds()) -
        static_cast<int64_t>(sdk_now.getNanoseconds());
      sl_tools::setSdkLiveTimeOffsetNs(offset_ns);
      RCLCPP_INFO_STREAM(
        get_logger(),
        "SDK monotonic-clock offset captured: "
          << (offset_ns / 1000000) << " ms");
    }
#endif
  }
  return true;
}

void ZedCameraOne::processCameraInformation()
{
  sl::CameraOneInformation camInfo = _zed->getCameraInformation();

  float realFps = camInfo.camera_configuration.fps;
  if (realFps != static_cast<float>(_camGrabFrameRate)) {
    if (_simMode) {
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * [Simulation mode] Camera framerate set to '" << realFps
                                                         << "' by the simulator");
    } else {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "!!! `general.grab_frame_rate` value is not valid: '"
          << _camGrabFrameRate
          << "'. Automatically replaced with '" << realFps
          << "'. Please fix the parameter !!!");
    }
    _camGrabFrameRate = realFps;
  }
  // 0 or more than the grab rate: publish every grabbed frame
  if (_pubFrameRate <= 0.0 || _pubFrameRate > _camGrabFrameRate) {
    _pubFrameRate = static_cast<double>(_camGrabFrameRate);
  }
  RCLCPP_INFO_STREAM(get_logger(), " * Publishing framerate: " << _pubFrameRate.load() << " Hz");

  cuCtxGetDevice(&_gpuId);
  RCLCPP_INFO_STREAM(get_logger(), "ZED SDK running on GPU #" << _gpuId);

  _camRealModel = camInfo.camera_model;

  if (_camRealModel != _camUserModel) {
    RCLCPP_WARN(get_logger(), "Camera model does not match user parameter.");

    if (_camRealModel == sl::MODEL::ZED_XONE_GS) {
      RCLCPP_WARN(get_logger(), "Please set the parameter 'general.camera_model' to 'zedxonegs'");
    } else if (_camRealModel == sl::MODEL::ZED_XONE_UHD) {
      RCLCPP_WARN(get_logger(), "Please set the parameter 'general.camera_model' to 'zedxone4k'");
    } else if (_camRealModel == sl::MODEL::ZED_XONE_HDR) {
      RCLCPP_WARN(get_logger(), "Please set the parameter 'general.camera_model' to 'zedxonehdr'");
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
    } else if (_camRealModel == sl::MODEL::ZED_XONE_CORE) {
      RCLCPP_WARN(get_logger(), "Please set the parameter 'general.camera_model' to 'zedxonecore'");
    }
#else
    }
#endif
  }

  RCLCPP_INFO_STREAM(
    get_logger(), " * Camera Model  -> "
      << sl::toString(_camRealModel).c_str());

  fitExposureTimeToCamera();
  _camSerialNumber = camInfo.serial_number;
  RCLCPP_INFO_STREAM(get_logger(), " * Serial Number -> " << _camSerialNumber);

  // ----> Update HW ID
  std::string hw_id = std::string("Stereolabs ");
  hw_id += sl::toString(_camRealModel).c_str();
  hw_id += " - '" + _cameraName + "'" + " - S/N: " + std::to_string(_camSerialNumber);
  _diagUpdater.setHardwareID(hw_id);
  _diagUpdater.force_update();
  // <---- Update HW ID

  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Focal Lenght -> "
      << camInfo.camera_configuration.calibration_parameters.focal_length_metric
      << " mm");

  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Input\t -> "
      << sl::toString(camInfo.input_type).c_str());

  if (_svoMode) {
    RCLCPP_INFO(
      get_logger(), " * SVO resolution\t-> %dx%d",
      camInfo.camera_configuration.resolution.width,
      camInfo.camera_configuration.resolution.height);
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * SVO framerate\t\t-> "
        << (camInfo.camera_configuration.fps));
  }

  if (!_svoMode) {
    _camFwVersion = camInfo.camera_configuration.firmware_version;
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Camera FW Version  -> " << _camFwVersion);
    _sensFwVersion = camInfo.sensors_configuration.firmware_version;
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Sensors FW Version -> " << _sensFwVersion);

    // Hardware IMU output data rate, used to decimate the drained IMU FIFO
    // down to the requested `sensors.sensors_pub_rate`.
    _imuOdr = camInfo.sensors_configuration.gyroscope_parameters.sampling_rate;
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * IMU sampling rate  -> " << _imuOdr << " Hz");
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * IMU ranges       -> accelerometer +/-"
        << camInfo.sensors_configuration.accelerometer_parameters.range.y << " "
        << sl::toString(camInfo.sensors_configuration.accelerometer_parameters.sensor_unit).c_str()
        << ", gyroscope +/-" << camInfo.sensors_configuration.gyroscope_parameters.range.y << " "
        << sl::toString(camInfo.sensors_configuration.gyroscope_parameters.sensor_unit).c_str());
  }

  _slCamImuTransf = camInfo.sensors_configuration.camera_imu_transform;
  DEBUG_SENS("Camera-IMU Transform:\n%s", _slCamImuTransf.getInfos().c_str());

  _camWidth = camInfo.camera_configuration.resolution.width;
  _camHeight = camInfo.camera_configuration.resolution.height;

  RCLCPP_INFO_STREAM(
    get_logger(), " * Camera grab frame size -> "
      << _camWidth << "x" << _camHeight);

  int pub_w, pub_h;
  pub_w = static_cast<int>(std::round(_camWidth / _customDownscaleFactor));
  pub_h = static_cast<int>(std::round(_camHeight / _customDownscaleFactor));

  if (pub_w > _camWidth || pub_h > _camHeight) {
    RCLCPP_WARN_STREAM(
      get_logger(), "The publishing resolution ("
        << pub_w << "x" << pub_h
        << ") cannot be higher than the grabbing resolution ("
        << _camWidth << "x" << _camHeight
        << "). Using grab resolution for output messages.");
    pub_w = _camWidth;
    pub_h = _camHeight;
  }

  _matResol = sl::Resolution(pub_w, pub_h);
  RCLCPP_INFO_STREAM(
    get_logger(), " * Publishing frame size  -> "
      << _matResol.width << "x"
      << _matResol.height);
}

void ZedCameraOne::initializeTimestamp()
{
  if (_svoMode) {
    if (_useSvoTimestamp) {
      _frameTimestamp = sl_tools::slTime2Ros(getFrameSdkTimestamp());
    } else {
      _frameTimestamp =
        sl_tools::slTime2Ros(_zed->getTimestamp(sl::TIME_REFERENCE::CURRENT));
    }
  } else if (_simMode && _useSimTime) {
    _frameTimestamp = get_clock()->now();
  } else {
    _frameTimestamp = sl_tools::slTime2Ros(getFrameSdkTimestamp());
  }
}

void ZedCameraOne::initializeDiagnosticStatistics()
{
  _elabPeriodMean_sec = std::make_unique<sl_tools::WinAvg>(_camGrabFrameRate);
  _grabPeriodMean_sec = std::make_unique<sl_tools::WinAvg>(_camGrabFrameRate);
  _imagePeriodMean_sec = std::make_unique<sl_tools::WinAvg>(_camGrabFrameRate);
  _imageElabMean_sec = std::make_unique<sl_tools::WinAvg>(_camGrabFrameRate);
  _imuPeriodMean_sec = std::make_unique<sl_tools::WinAvg>(20);
  _pubImuTF_sec = std::make_unique<sl_tools::WinAvg>(_sensPubRate);
  _pubImu_sec = std::make_unique<sl_tools::WinAvg>(_sensPubRate);
}

void ZedCameraOne::initThreadsAndTimers()
{
  // Start Heartbeat timer
  startHeartbeatTimer();

  // ----> Start CMOS Temperatures thread
  if (!_simMode) {
    startTempPubTimer();
  }
  // <---- Start CMOS Temperatures thread

  // Start sensor thread
  _sensThread = std::thread(&ZedCameraOne::threadFunc_pubSensorsData, this);

  // Start the image publish thread, then the grab thread that feeds it
  {
    std::lock_guard<std::mutex> lock(_vdMutex);
    _vdDataReady = false;
  }
  _vdThread = std::thread(&ZedCameraOne::threadFunc_pubVideo, this);
  _grabThread = std::thread(&ZedCameraOne::threadFunc_zedGrab, this);
}

void ZedCameraOne::callback_updateDiagnostic(
  diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  DEBUG_COMM("=== Update Diagnostic ===");

  if (_fatalError) {
    std::lock_guard<std::mutex> lock(_fatalErrMutex);
    stat.summaryf(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR,
      "Node stopped: %s", _fatalErrReason.c_str());
    return;
  }

  auto cam_lock = lockCameraForCallback();
  if (!cam_lock.owns_lock()) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "Node shutting down");
    return;
  }

  if (_camReboot.active()) {
    stat.summaryf(
      diagnostic_msgs::msg::DiagnosticStatus::WARN,
      "Camera rebooting (%.0f sec)", _camReboot.elapsedSec());
    stat.addf("Reboots", "%d", _camReboot.count());
    return;
  }

  if (_connStatus != sl::ERROR_CODE::SUCCESS) {
    stat.summary(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR,
      sl::toString(_connStatus).c_str());
    return;
  }

  stat.addf("Uptime", "%s", sl_tools::seconds2str(_uptimer.toc()).c_str());

  if (_camDisconn.count() > 0) {
    const std::string last_reconn = _camDisconn.lastReconnection();
    stat.addf(
      "Disconnections", "%d (last reconnection: %s)", _camDisconn.count(),
      last_reconn.empty() ? "none" : last_reconn.c_str());
  }

  if (_camReboot.count() > 0 && !_camReboot.active()) {
    stat.addf("Reboots", "%d (last: %s)", _camReboot.count(), _camReboot.last().c_str());
  }

  if (_grabStatus == sl::ERROR_CODE::SUCCESS) {
    updateCaptureDiagnostics(stat);
    updateInputModeDiagnostics(stat);
    updateImageDiagnostics(stat);
    updateSvoDiagnostics(stat);
    updateTfImuDiagnostics(stat);
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
    if (_sceneIlluminance >= 0) {
      stat.add("Scene Illuminance", _sceneIlluminance);
    }
#endif
  } else if (_grabStatus == sl::ERROR_CODE::LAST) {
    stat.summary(
      diagnostic_msgs::msg::DiagnosticStatus::OK,
      "Camera initializing");
  } else if (_camDisconn.active()) {
    stat.summaryf(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR,
      "Camera disconnected: waiting for it to come back (%.0f / %d sec)",
      _camDisconn.elapsedSec(), _camTimeoutSec * _maxReconnectTemp);
  } else {
    stat.summaryf(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR,
      "%s", sl::toString(_grabStatus).c_str());
  }

  updateImuDiagnostics(stat);
  updateTemperatureDiagnostics(stat);
  updateSvoRecordingDiagnostics(stat);
  updateStreamingServerDiagnostics(stat);
}

// --- Helper functions for diagnostics ---

void ZedCameraOne::updateCaptureDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  double freq = 1. / _grabPeriodMean_sec->getAvg();
  double freq_perc = 100. * freq / _camGrabFrameRate;
  stat.addf("Capture", "Mean Frequency: %.1f Hz (%.1f%%)", freq, freq_perc);

  double frame_proc_sec = _elabPeriodMean_sec->getAvg();
  double frame_grab_period = 1. / _camGrabFrameRate;
  stat.addf(
    "Capture", "Tot. Processing Time: %.6f sec (Max. %.3f sec)",
    frame_proc_sec, frame_grab_period);

  // The processing time includes the wait for the next frame: it equals the
  // grab period when the system keeps up. Warn after 10 consecutive updates
  // more than 10% above it, i.e. when frames are lost
  if (frame_proc_sec > 1.1 * frame_grab_period) {
    if (_sysOverloadCount < 10) {
      _sysOverloadCount++;
    }
  } else {
    _sysOverloadCount = 0;
  }

  if (_sysOverloadCount >= 10) {
    stat.summary(
      diagnostic_msgs::msg::DiagnosticStatus::WARN,
      _simMode ?
      "System overloaded. Consider reducing the `FPS` or `Resolution` "
      "fields of the `ZED Camera One Helper` Action Graph node" :
      "System overloaded. Consider reducing "
      "'general.grab_frame_rate' or 'general.grab_resolution'");
  } else {
    stat.summary(
      diagnostic_msgs::msg::DiagnosticStatus::OK,
      "Camera grabbing");
  }

  // ----> Frame drop count
  if (_zed && _zed->isOpened()) {
    auto dropped = _zed->getFrameDroppedCount();
    uint64_t total = dropped + _frameCount;
    auto perc_drop = 100. * static_cast<double>(dropped) / total;
    stat.addf(
      "Frame Drop rate", "%u/%lu (%g%%)",
      dropped, total, perc_drop);
  }
  // <---- Frame drop count
}

void ZedCameraOne::updateInputModeDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat)
{

  if (_svoMode) {
    stat.add("Input mode", "SVO");
    stat.addf("SVO file", "%s", _svoFilepath.c_str());
    return;
  }

  if (_simMode) {
    stat.add("Input mode", "SIMULATION");
  } else if (_streamMode) {
    stat.add("Input mode", "LOCAL STREAM");
  } else {
    stat.add("Input mode", "Live Camera");
  }
}

void ZedCameraOne::updateImageDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  if (_videoPublishing) {
    double freq = 1. / _imagePeriodMean_sec->getAvg();
    double freq_perc = 100. * freq / _pubFrameRate;
    double frame_grab_period = 1. / _camGrabFrameRate;
    stat.addf("Image", "Mean Frequency: %.1f Hz (%.1f%%)", freq, freq_perc);
    stat.addf(
      "Image", "Processing Time: %.6f sec (Max. %.3f sec)",
      _imagePeriodMean_sec->getAvg(), frame_grab_period);
  } else {
    stat.add("Image", "Topic not subscribed");
  }
}

void ZedCameraOne::updateSvoDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  if (_svoMode) {
    double svo_perc =
      100. * (static_cast<double>(_svoFrameId) / _svoFrameCount);

    stat.addf(
      "Playing SVO", "%sFrame: %d/%d (%.1f%%)",
      (_svoPause ? "PAUSED - " : ""), _svoFrameId, _svoFrameCount,
      svo_perc);
    stat.addf("SVO Loop", "%s", (_svoLoop ? "ON" : "OFF"));
    if (_svoLoop) {
      stat.addf("SVO Loop Count", "%d", _svoLoopCount);
    }
    stat.addf("SVO Real Time mode", "%s", (_svoRealtime ? "ON" : "OFF"));
  }
}

void ZedCameraOne::updateTfImuDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  if (_publishSensImuTF) {
    double freq = 1. / _pubImuTF_sec->getAvg();
    stat.addf("TF IMU", "Mean Frequency: %.1f Hz", freq);
  } else {
    stat.add("TF IMU", "DISABLED");
  }
}

void ZedCameraOne::updateImuDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  if (_imuPublishing) {
    double freq = 1. / _pubImu_sec->getAvg();
    stat.addf("IMU", "Mean Frequency: %.1f Hz", freq);
  } else {
    stat.add("IMU Sensor", "Topics not subscribed");
  }
}

void ZedCameraOne::updateTemperatureDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  if (_simMode) {
    return;
  }

  stat.addf("Camera Temp.", "%.1f °C", _tempImu);

  if (_tempImu > 70.f) {
    stat.summary(
      diagnostic_msgs::msg::DiagnosticStatus::WARN,
      "High Camera temperature");
  }
}

void ZedCameraOne::updateSvoRecordingDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  if (_recording) {
    if (!_recStatus.status) {
      stat.add("SVO Recording", "ERROR");
      stat.summary(
        diagnostic_msgs::msg::DiagnosticStatus::WARN,
        "Error adding frames to SVO file while recording. "
        "Check "
        "free disk space");
    } else {
      stat.add("SVO Recording", _recStatus.is_paused ? "PAUSED" : "ACTIVE");
      stat.addf(
        "SVO compression time", "%g msec",
        _recStatus.average_compression_time);
      stat.addf(
        "SVO compression ratio", "%.1f%%",
        _recStatus.average_compression_ratio);
      stat.addf("SVO Frame Encoded", "%d", _recStatus.number_frames_encoded);
      stat.addf("SVO Frame Ingested", "%d", _recStatus.number_frames_ingested);
    }
  } else {
    stat.add("SVO Recording", "NOT ACTIVE");
  }
}

void ZedCameraOne::updateStreamingServerDiagnostics(
  diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  if (_streamingServerRunning) {
    stat.add("Streaming Server", "ACTIVE");

    sl::StreamingParameters params;
    params = _zed->getStreamingParameters();

    stat.addf("Streaming port", "%d", static_cast<int>(params.port));
    stat.addf(
      "Streaming codec", "%s",
      (params.codec == sl::STREAMING_CODEC::H264 ? "H264" : "H265"));
    stat.addf("Streaming bitrate", "%d mbps", static_cast<int>(params.bitrate));
    stat.addf("Streaming chunk size", "%d B", static_cast<int>(params.chunk_size));
    stat.addf("Streaming GOP size", "%d", static_cast<int>(params.gop_size));
  } else {
    stat.add("Streaming Server", "NOT ACTIVE");
  }
}

rcl_interfaces::msg::SetParametersResult
ZedCameraOne::callback_dynamicParamChange(
  std::vector<rclcpp::Parameter> parameters)
{
  DEBUG_STREAM_COMM("=== Parameter change callback ===");

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  int count_ok = 0;
  int count = 0;

  DEBUG_STREAM_COMM("Modifying " << parameters.size() << " parameters");

  // An exposure time outside the range of the camera is refused before anything changes
  for (const auto & param : parameters) {
    const std::string & name = param.get_name();
    // An automatic mode requested after the manual value wins over the update of the grab thread
    if (tOneMirroringAutoMode && param.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
      const bool * current = nullptr;
      if (name == "video.auto_exposure") {
        current = &_camAutoExposure;
      } else if (name == "video.auto_analog_gain") {
        current = &_camAutoAnalogGain;
      } else if (name == "video.auto_digital_gain") {
        current = &_camAutoDigitalGain;
      } else if (name == "video.auto_whitebalance") {
        current = &_camAutoWB;
      }
      if (current && param.as_bool() != *current) {
        result.successful = false;
        result.reason = name + " changed meanwhile, the newer value is kept";
        DEBUG_STREAM_COMM(result.reason);
        return result;
      }
    }
    if ((name == "video.exposure_time" || name == "video.auto_exposure_time_range_min" ||
      name == "video.auto_exposure_time_range_max") &&
      param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
    {
      result.reason = sl_tools::checkExposureTime(
        name, static_cast<int>(param.as_int()), _camExpTimeLimitMin, _camExpTimeLimitMax);
      if (!result.reason.empty()) {
        result.successful = false;
        RCLCPP_WARN_STREAM(get_logger(), result.reason);
        return result;
      }
    }
  }

  for (const auto & param : parameters) {
    DEBUG_STREAM_COMM("Param #" << count << ": " << param.get_name());
    count++;

    std::string param_name = param.get_name();

    if (param_name == "general.pub_frame_rate") {
      if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
        result.successful = false;
        result.reason = param_name + " must be a double";
        RCLCPP_WARN_STREAM(get_logger(), result.reason);
        break;
      }
      double value = param.as_double();
      if (value < 0.0 || value > _camGrabFrameRate) {
        result.successful = false;
        result.reason = param_name + " must be >= 0 and <= `general.grab_frame_rate` (0 = no limit)";
        RCLCPP_WARN_STREAM(get_logger(), result.reason);
        break;
      }
      if (value <= 0.0) {
        value = static_cast<double>(_camGrabFrameRate);
      }
      _pubFrameRate = value;
      DEBUG_STREAM_COMM(" * " << param_name << " changed to " << value);
      continue;
    }

    if (param_name == "sensors.sensors_pub_rate") {
      double value = param.as_double();
      if (value != _sensPubRate) {
        _sensPubRate = value;
        _pubImuTF_sec->setNewSize(static_cast<int>(_sensPubRate));
        _pubImu_sec->setNewSize(static_cast<int>(_sensPubRate));
        DEBUG_STREAM_COMM(" * " << param_name << " changed to " << value);
      } else {
        DEBUG_STREAM_COMM(" * " << param_name << " not changed: " << value);
      }
      continue;
    }

    auto found = _camDynParMapChanged.find(param_name);
    if (found != _camDynParMapChanged.end()) {
      if (handleDynamicVideoParam(param, param_name, count_ok, result)) {
        continue;
      } else {
        result.successful = false;
        result.reason = "Parameter " + param_name + " not mapped";
        DEBUG_COMM(result.reason.c_str());
        break;
      }
    } else {
      result.successful = false;
      result.reason = "Parameter " + param_name + " not recognized";
      DEBUG_COMM(result.reason.c_str());
      break;
    }
  }

  DEBUG_STREAM_COMM("Updated parameters: " << count_ok << "/" << parameters.size());

  if (count_ok > 0) {
    // Never cleared here: settings changed before can still be waiting to be applied
    _triggerUpdateDynParams = true;

    if (_debugCommon) {
      DEBUG_COMM("Settings to be applied: ");
      for (auto & param: _camDynParMapChanged) {
        if (param.second) {DEBUG_STREAM_COMM(" * " << param.first);}
      }
    }
  }

  return result;
}

// Helper function for handling dynamic video parameters
bool ZedCameraOne::handleDynamicVideoParam(
  const rclcpp::Parameter & param,
  const std::string & param_name,
  int & count_ok,
  rcl_interfaces::msg::SetParametersResult & result)
{
  if (handleSaturationSharpnessGamma(param, param_name, count_ok)) {
    result.successful = true;
    return true;
  }
  if (handleWhiteBalance(param, param_name, count_ok)) {
    result.successful = true;
    return true;
  }
  if (handleExposure(param, param_name, count_ok)) {
    result.successful = true;
    return true;
  }
  if (handleAnalogGain(param, param_name, count_ok)) {
    result.successful = true;
    return true;
  }
  if (handleDigitalGain(param, param_name, count_ok)) {
    result.successful = true;
    return true;
  }
  return false;
}

// Helper for saturation, sharpness, gamma
bool ZedCameraOne::handleSaturationSharpnessGamma(
  const rclcpp::Parameter & param, const std::string & param_name, int & count_ok)
{
  auto updateIntParam = [this](const std::string & paramName, const int value, int & paramVal) {
      if (value != paramVal) {
        paramVal = value;
        _camDynParMapChanged[paramName] = true;
        DEBUG_STREAM_COMM(" * " << paramName << " changed to " << value);
      } else {
        _camDynParMapChanged[paramName] = false;
        DEBUG_STREAM_COMM(" * " << paramName << " not changed: " << value);
      }
      return _camDynParMapChanged[paramName];
    };

  if (param_name == "video.saturation") {
    if (updateIntParam(param_name, param.as_int(), _camSaturation)) {count_ok++;}
    return true;
  } else if (param_name == "video.sharpness") {
    if (updateIntParam(param_name, param.as_int(), _camSharpness)) {count_ok++;}
    return true;
  } else if (param_name == "video.gamma") {
    if (updateIntParam(param_name, param.as_int(), _camGamma)) {count_ok++;}
    return true;
  }
  return false;
}

// Helper for white balance
bool ZedCameraOne::handleWhiteBalance(
  const rclcpp::Parameter & param, const std::string & param_name, int & count_ok)
{
  auto updateIntParam = [this](const std::string & paramName, const int value, int & paramVal) {
      if (value != paramVal) {
        paramVal = value;
        _camDynParMapChanged[paramName] = true;
        DEBUG_STREAM_COMM(" * " << paramName << " changed to " << value);
      } else {
        _camDynParMapChanged[paramName] = false;
        DEBUG_STREAM_COMM(" * " << paramName << " not changed: " << value);
      }
      return _camDynParMapChanged[paramName];
    };
  auto updateBoolParam = [this](const std::string & paramName, const bool value, bool & paramVal) {
      if (value != paramVal) {
        paramVal = value;
        _camDynParMapChanged[paramName] = true;
        DEBUG_STREAM_COMM(" * " << paramName << " changed to " << value);
      } else {
        _camDynParMapChanged[paramName] = false;
        DEBUG_STREAM_COMM(" * " << paramName << " not changed: " << value);
      }
      return _camDynParMapChanged[paramName];
    };

  if (param_name == "video.auto_whitebalance") {
    if (updateBoolParam(param_name, param.as_bool(), _camAutoWB)) {count_ok++;}
    return true;
  } else if (param_name == "video.whitebalance_temperature") {
    if (updateIntParam(param_name, param.as_int(), _camWBTemp)) {
      count_ok++;
      updateBoolParam("video.auto_whitebalance", false, _camAutoWB);
    }
    return true;
  }
  return false;
}

// Helper for exposure
bool ZedCameraOne::handleExposure(
  const rclcpp::Parameter & param, const std::string & param_name, int & count_ok)
{
  auto updateIntParam = [this](const std::string & paramName, const int value, int & paramVal) {
      if (value != paramVal) {
        paramVal = value;
        _camDynParMapChanged[paramName] = true;
        DEBUG_STREAM_COMM(" * " << paramName << " changed to " << value);
      } else {
        _camDynParMapChanged[paramName] = false;
        DEBUG_STREAM_COMM(" * " << paramName << " not changed: " << value);
      }
      return _camDynParMapChanged[paramName];
    };
  auto updateBoolParam = [this](const std::string & paramName, const bool value, bool & paramVal) {
      if (value != paramVal) {
        paramVal = value;
        _camDynParMapChanged[paramName] = true;
        DEBUG_STREAM_COMM(" * " << paramName << " changed to " << value);
      } else {
        _camDynParMapChanged[paramName] = false;
        DEBUG_STREAM_COMM(" * " << paramName << " not changed: " << value);
      }
      return _camDynParMapChanged[paramName];
    };

  if (param_name == "video.auto_exposure") {
    if (updateBoolParam(param_name, param.as_bool(), _camAutoExposure)) {count_ok++;}
    return true;
  } else if (param_name == "video.exposure_compensation") {
    if (updateIntParam(param_name, param.as_int(), _camExposureComp)) {count_ok++;}
    return true;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  } else if (param_name == "video.ae_antibanding") {
    if (updateIntParam(param_name, param.as_int(), _camAEAntibanding)) {count_ok++;}
    return true;
#endif
  } else if (param_name == "video.exposure_time") {
    if (updateIntParam(param_name, param.as_int(), _camExpTime)) {
      count_ok++;
      updateBoolParam("video.auto_exposure", false, _camAutoExposure);
      updateIntParam("video.auto_exposure_time_range_min", _camExpTime, _camAutoExpTimeRangeMin);
      updateIntParam("video.auto_exposure_time_range_max", _camExpTime, _camAutoExpTimeRangeMax);
    }
    return true;
  } else if (param_name == "video.auto_exposure_time_range_min") {
    // -1: the camera limit, applied as the camera minimum when the camera range is known
    int value = static_cast<int>(param.as_int());
    if (_camExpTimeLimitMin > 0) {
      sl_tools::fitExposureTime(value, _camExpTimeLimitMin, _camExpTimeLimitMax, _camExpTimeLimitMin);
    }
    if (value != param.as_int()) {
      // The parameter must show the value in use instead of -1
      _autoExpRangeParamStale = true;
    }
    if (updateIntParam(param_name, value, _camAutoExpTimeRangeMin)) {
      count_ok++;
      // A single value is a manual exposure; -1 is the camera limit
      if (_camAutoExpTimeRangeMin <= 0 || _camAutoExpTimeRangeMin != _camAutoExpTimeRangeMax) {
        updateBoolParam("video.auto_exposure", true, _camAutoExposure);
      } else {
        updateBoolParam("video.auto_exposure", false, _camAutoExposure);
        updateIntParam("video.exposure_time", _camAutoExpTimeRangeMin, _camExpTime);
      }
    }
    return true;
  } else if (param_name == "video.auto_exposure_time_range_max") {
    // -1: the camera limit, applied as the camera maximum when the camera range is known
    int value = static_cast<int>(param.as_int());
    if (_camExpTimeLimitMin > 0) {
      sl_tools::fitExposureTime(value, _camExpTimeLimitMin, _camExpTimeLimitMax, _camExpTimeLimitMax);
    }
    if (value != param.as_int()) {
      // The parameter must show the value in use instead of -1
      _autoExpRangeParamStale = true;
    }
    if (updateIntParam(param_name, value, _camAutoExpTimeRangeMax)) {
      count_ok++;
      // A single value is a manual exposure; -1 is the camera limit
      if (_camAutoExpTimeRangeMin <= 0 || _camAutoExpTimeRangeMin != _camAutoExpTimeRangeMax) {
        updateBoolParam("video.auto_exposure", true, _camAutoExposure);
      } else {
        updateBoolParam("video.auto_exposure", false, _camAutoExposure);
        updateIntParam("video.exposure_time", _camAutoExpTimeRangeMax, _camExpTime);
      }
    }
    return true;
  }
  return false;
}

// Helper for analog gain
bool ZedCameraOne::handleAnalogGain(
  const rclcpp::Parameter & param, const std::string & param_name, int & count_ok)
{
  auto updateIntParam = [this](const std::string & paramName, const int value, int & paramVal) {
      if (value != paramVal) {
        paramVal = value;
        _camDynParMapChanged[paramName] = true;
        DEBUG_STREAM_COMM(" * " << paramName << " changed to " << value);
      } else {
        _camDynParMapChanged[paramName] = false;
        DEBUG_STREAM_COMM(" * " << paramName << " not changed: " << value);
      }
      return _camDynParMapChanged[paramName];
    };
  auto updateBoolParam = [this](const std::string & paramName, const bool value, bool & paramVal) {
      if (value != paramVal) {
        paramVal = value;
        _camDynParMapChanged[paramName] = true;
        DEBUG_STREAM_COMM(" * " << paramName << " changed to " << value);
      } else {
        _camDynParMapChanged[paramName] = false;
        DEBUG_STREAM_COMM(" * " << paramName << " not changed: " << value);
      }
      return _camDynParMapChanged[paramName];
    };

  if (param_name == "video.auto_analog_gain") {
    if (updateBoolParam(param_name, param.as_bool(), _camAutoAnalogGain)) {count_ok++;}
    return true;
  } else if (param_name == "video.analog_gain") {
    if (updateIntParam(param_name, param.as_int(), _camAnalogGain)) {
      count_ok++;
      updateBoolParam("video.auto_analog_gain", false, _camAutoAnalogGain);
      updateIntParam(
        "video.auto_analog_gain_range_min", _camAnalogGain,
        _camAutoAnalogGainRangeMin);
      updateIntParam(
        "video.auto_analog_gain_range_max", _camAnalogGain,
        _camAutoAnalogGainRangeMax);
    }
    return true;
  } else if (param_name == "video.auto_analog_gain_range_min") {
    if (updateIntParam(param_name, param.as_int(), _camAutoAnalogGainRangeMin)) {
      count_ok++;
      if (_camAutoAnalogGainRangeMin != _camAutoAnalogGainRangeMax) {
        updateBoolParam("video.auto_analog_gain", true, _camAutoAnalogGain);
      } else {
        updateBoolParam("video.auto_analog_gain", false, _camAutoAnalogGain);
        updateIntParam("video.analog_gain", _camAutoAnalogGainRangeMin, _camAnalogGain);
      }
    }
    return true;
  } else if (param_name == "video.auto_analog_gain_range_max") {
    if (updateIntParam(param_name, param.as_int(), _camAutoAnalogGainRangeMax)) {
      count_ok++;
      if (_camAutoAnalogGainRangeMin != _camAutoAnalogGainRangeMax) {
        updateBoolParam("video.auto_analog_gain", true, _camAutoAnalogGain);
      } else {
        updateBoolParam("video.auto_analog_gain", false, _camAutoAnalogGain);
        updateIntParam("video.analog_gain", _camAutoAnalogGainRangeMax, _camAnalogGain);
      }
    }
    return true;
  }
  return false;
}

// Helper for digital gain
bool ZedCameraOne::handleDigitalGain(
  const rclcpp::Parameter & param, const std::string & param_name, int & count_ok)
{
  auto updateIntParam = [this](const std::string & paramName, const int value, int & paramVal) {
      if (value != paramVal) {
        paramVal = value;
        _camDynParMapChanged[paramName] = true;
        DEBUG_STREAM_COMM(" * " << paramName << " changed to " << value);
      } else {
        _camDynParMapChanged[paramName] = false;
        DEBUG_STREAM_COMM(" * " << paramName << " not changed: " << value);
      }
      return _camDynParMapChanged[paramName];
    };
  auto updateBoolParam = [this](const std::string & paramName, const bool value, bool & paramVal) {
      if (value != paramVal) {
        paramVal = value;
        _camDynParMapChanged[paramName] = true;
        DEBUG_STREAM_COMM(" * " << paramName << " changed to " << value);
      } else {
        _camDynParMapChanged[paramName] = false;
        DEBUG_STREAM_COMM(" * " << paramName << " not changed: " << value);
      }
      return _camDynParMapChanged[paramName];
    };

  if (param_name == "video.auto_digital_gain") {
    if (updateBoolParam(param_name, param.as_bool(), _camAutoDigitalGain)) {count_ok++;}
    return true;
  } else if (param_name == "video.digital_gain") {
    if (updateIntParam(param_name, param.as_int(), _camDigitalGain)) {
      count_ok++;
      updateBoolParam("video.auto_digital_gain", false, _camAutoDigitalGain);
      updateIntParam(
        "video.auto_digital_gain_range_min", _camDigitalGain,
        _camAutoDigitalGainRangeMin);
      updateIntParam(
        "video.auto_digital_gain_range_max", _camDigitalGain,
        _camAutoDigitalGainRangeMax);
    }
    return true;
  } else if (param_name == "video.auto_digital_gain_range_min") {
    if (updateIntParam(param_name, param.as_int(), _camAutoDigitalGainRangeMin)) {
      count_ok++;
      if (_camAutoDigitalGainRangeMin != _camAutoDigitalGainRangeMax) {
        updateBoolParam("video.auto_digital_gain", true, _camAutoDigitalGain);
      } else {
        updateBoolParam("video.auto_digital_gain", false, _camAutoDigitalGain);
        updateIntParam("video.digital_gain", _camAutoDigitalGainRangeMin, _camDigitalGain);
      }
    }
    return true;
  } else if (param_name == "video.auto_digital_gain_range_max") {
    if (updateIntParam(param_name, param.as_int(), _camAutoDigitalGainRangeMax)) {
      count_ok++;
      if (_camAutoDigitalGainRangeMin != _camAutoDigitalGainRangeMax) {
        updateBoolParam("video.auto_digital_gain", true, _camAutoDigitalGain);
      } else {
        updateBoolParam("video.auto_digital_gain", false, _camAutoDigitalGain);
        updateIntParam("video.digital_gain", _camAutoDigitalGainRangeMax, _camDigitalGain);
      }
    }
    return true;
  }
  return false;
}

void ZedCameraOne::initTFCoordFrameNames()
{
  // ----> Coordinate frames
  _cameraLinkFrameId = _cameraName + "_camera_link";
  _cameraCenterFrameId = _cameraName + "_camera_center";
  _camImgFrameId = _cameraName + "_camera_frame";
  _camOptFrameId = _cameraName + "_camera_frame_optical";
  _imuFrameId = _cameraName + "_imu_link";

  // Print TF frames
  RCLCPP_INFO_STREAM(get_logger(), "=== TF FRAMES ===");
  RCLCPP_INFO_STREAM(get_logger(), " * Camera link\t-> " << _cameraLinkFrameId);
  RCLCPP_INFO_STREAM(get_logger(), " * Camera center\t-> " << _cameraCenterFrameId);
  RCLCPP_INFO_STREAM(get_logger(), " * Image\t\t-> " << _camImgFrameId);
  RCLCPP_INFO_STREAM(get_logger(), " * Optical\t-> " << _camOptFrameId);
  RCLCPP_INFO_STREAM(get_logger(), " * IMU\t\t-> " << _imuFrameId);
  // <---- Coordinate frames
}

void ZedCameraOne::initPublishers()
{
  RCLCPP_INFO(get_logger(), "=== PUBLISHED TOPICS ===");

  // Video
  initVideoPublishers();

  // Sensors
  initSensorPublishers();

  // ----> Camera/imu transform message
  if (_publishSensImuTransf) {
    std::string cam_imu_tr_topic = _topicRoot + "left_cam_imu_transform";
    // Published once, with TRANSIENT_LOCAL durability: the intra-process
    // communication is disabled for this topic, as it does not support this
    // durability on all the ROS 2 distributions
    auto qos = _qos;
    qos = qos.durability(rclcpp::DurabilityPolicy::TransientLocal);
    auto pub_opt = _pubOpt;
    pub_opt.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
    _pubCamImuTransf = create_publisher<geometry_msgs::msg::TransformStamped>(
      cam_imu_tr_topic, qos, pub_opt);

    RCLCPP_INFO_STREAM(
      get_logger(), "  * Advertised on topic: "
        << _pubCamImuTransf->get_topic_name());

    sl::Orientation sl_rot = _slCamImuTransf.getOrientation();
    sl::Translation sl_tr = _slCamImuTransf.getTranslation();
    RCLCPP_INFO(
      get_logger(), "  * Camera-IMU Translation: \n %g %g %g", sl_tr.x,
      sl_tr.y, sl_tr.z);
    RCLCPP_INFO(
      get_logger(), "  * Camera-IMU Rotation:\n%s",
      sl_rot.getRotationMatrix().getInfos().c_str());
  }
  // <---- Camera/imu transform message

  // Status topic names
  std::string status_root = _topicRoot + "status/";
  std::string svo_status_topic = status_root + "svo";
  std::string heartbeat_topic = status_root + "heartbeat";

  RCLCPP_INFO(get_logger(), " +++ STATUS TOPICS +++");

  // ----> SVO Status publisher
  if (_svoMode) {
    if (_publishStatus) {
      _pubSvoStatus = create_publisher<zed_msgs::msg::SvoStatus>(
        svo_status_topic, _qos, _pubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(), "  * Advertised on topic: "
          << _pubSvoStatus->get_topic_name());
    }
    if (_useSvoTimestamp && _publishSvoClock) {
      auto clock_qos = rclcpp::ClockQoS();
      clock_qos.reliability(rclcpp::ReliabilityPolicy::Reliable);  // REQUIRED
      _pubClock = create_publisher<rosgraph_msgs::msg::Clock>(
        "/clock", clock_qos, _pubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(), "  * Advertised on topic: "
          << _pubClock->get_topic_name());
    }
  }
  // <---- SVO Status publisher

  if (_publishStatus) {
    // ----> Heartbeat Status publisher
    _pubHeartbeatStatus = create_publisher<zed_msgs::msg::Heartbeat>(
      heartbeat_topic, _qos, _pubOpt);
    RCLCPP_INFO_STREAM(
      get_logger(),
      "  * Advertised on topic: " << _pubHeartbeatStatus->get_topic_name());
    // <---- Heartbeat Status publisher
  }
}

void ZedCameraOne::initSubscribers()
{
  if (!_useSimTime) {
    return;
  }

  RCLCPP_INFO(get_logger(), "=== SUBSCRIBED TOPICS ===");

  _clockAvailable = false;
  _clockSub = create_subscription<rosgraph_msgs::msg::Clock>(
    "/clock", _qos, std::bind(&ZedCameraOne::callback_clock, this, _1),
    _subOpt);

  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Sim Clock: '" << _clockSub->get_topic_name() << "'");
}

void ZedCameraOne::callback_clock(
  const rosgraph_msgs::msg::Clock::SharedPtr msg)
{
  DEBUG_SIM("=== CLOCK CALLBACK ===");
  rclcpp::Time msg_time(msg->clock, RCL_ROS_TIME);

  try {
    if (msg_time != _lastClock) {
      _clockAvailable = true;
      DEBUG_SIM("Received an updated '/clock' message.");
    } else {
      _clockAvailable = false;
      DEBUG_SIM("Received a NOT updated '/clock' message.");
    }
    _lastClock = msg_time;
  } catch (...) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "Error comparing clock messages: "
        << static_cast<int>(msg_time.get_clock_type())
        << " vs "
        << static_cast<int>(_lastClock.get_clock_type()));

    _clockAvailable = false;
  }
}

void ZedCameraOne::threadFunc_zedGrab()
{
  DEBUG_STREAM_COMM("Grab thread started");

  // Set the name of the zedGrab thread for easier identification in
  // system monitors
  pthread_setname_np(pthread_self(), (get_name() + std::string("_zedGrab")).c_str());

  setupThreadPolicy("GRAB", _threadPrioGrab);

  initializeGrabThreadStatus();

  while (1) {
    try {
      RCLCPP_INFO_STREAM_ONCE(get_logger(), "=== " << _cameraName << " started ===");

      sl_tools::StopWatch grabElabTimer(get_clock());

      if (checkGrabThreadInterruption()) {break;}

      if (_svoMode && _svoPause) {
        if (!_grabOnce) {
          rclcpp::sleep_for(100ms);
          continue;
        } else {
          _grabOnce = false;  // Reset the flag and grab once
        }
      }

      if (_useSimTime && !_clockAvailable) {
        rclcpp::Clock steady_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(
          get_logger(), steady_clock, 5000.0,
          "Waiting for a valid simulation time on the '/clock' topic...");
        rclcpp::sleep_for(1ms);
        continue;
      }

      handleDynamicSettings();

      updateGrabFrequency();

      if (!_svoPause) {
        grabElabTimer.tic();
        if (!performCameraGrab()) {break;}
        updateFrameTimestamp();
        if (_svoMode) {
          _svoFrameId = _zed->getSVOPosition();
          _svoFrameCount = _zed->getSVONumberOfFrames();

          publishSvoClock();
        }
        handleStreamingServer();
      }

      handleSvoRecordingStatus();

      if (_svoPause || isFrameToPublish()) {
        handleImageRetrievalAndPublishing();
      }

      const double elab_sec = grabElabTimer.toc();
      _elabPeriodMean_sec->addValue(elab_sec);

      if (!_svoPause) {
        paceSvoPlayback(elab_sec);
      }
    } catch (rclcpp::exceptions::ParameterNotDeclaredException & ex) {
      RCLCPP_ERROR_STREAM(get_logger(), "ParameterNotDeclaredException: " << ex.what());
      continue;
    } catch (const std::exception & e) {
      RCLCPP_ERROR_STREAM(get_logger(), "Exception: " << e.what());
      continue;
    } catch (...) {
      rcutils_reset_error();
      DEBUG_STREAM_COMM("threadFunc_zedGrab: Generic exception.");
      continue;
    }
  }

  _diagUpdater.broadcast(diagnostic_msgs::msg::DiagnosticStatus::STALE, "Grab thread stopped");
  _diagUpdater.force_update();

  // Stop the heartbeat
  _heartbeatTimer->cancel();

  DEBUG_STREAM_COMM("Grab thread finished");
}

// Helper functions for threadFunc_zedGrab

void ZedCameraOne::setupThreadPolicy(const std::string & thread_name, int priority)
{
  if (_changeThreadSched) {
    DEBUG_STREAM_ADV(thread_name << " thread settings");
    if (_debugAdvanced) {
      int policy;
      sched_param par;
      if (pthread_getschedparam(pthread_self(), &policy, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to get thread policy! - "
            << std::strerror(errno));
      } else {
        DEBUG_STREAM_ADV(
          " * Default " << thread_name << " thread (#"
            << pthread_self() << ") settings - Policy: "
            << sl_tools::threadSched2Str(policy).c_str()
            << " - Priority: " << par.sched_priority);
      }
    }

    sched_param par;
    par.sched_priority =
      (_threadSchedPolicy == "SCHED_FIFO" || _threadSchedPolicy == "SCHED_RR") ?
      priority :
      0;
    int policy = SCHED_OTHER;
    if (_threadSchedPolicy == "SCHED_BATCH") {
      policy = SCHED_BATCH;
    } else if (_threadSchedPolicy == "SCHED_FIFO") {
      policy = SCHED_FIFO;
    } else if (_threadSchedPolicy == "SCHED_RR") {
      policy = SCHED_RR;
    }
    if (pthread_setschedparam(pthread_self(), policy, &par)) {
      RCLCPP_WARN_STREAM(
        get_logger(), " ! Failed to set thread params! - "
          << std::strerror(errno));
    }

    if (_debugAdvanced) {
      if (pthread_getschedparam(pthread_self(), &policy, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to get thread policy! - "
            << std::strerror(errno));
      } else {
        DEBUG_STREAM_ADV(
          " * New " << thread_name << " thread (#"
            << pthread_self() << ") settings - Policy: "
            << sl_tools::threadSched2Str(policy).c_str()
            << " - Priority: " << par.sched_priority);
      }
    }
  }
}

void ZedCameraOne::initializeGrabThreadStatus()
{
  // `_threadStop` is cleared before the thread starts: clearing it here would
  // cancel a stop requested meanwhile (e.g. Ctrl+C during a camera reboot)
  _frameCount = 0;
}

bool ZedCameraOne::checkGrabThreadInterruption()
{
  if (!rclcpp::ok()) {
    DEBUG_STREAM_COMM("Ctrl+C received: stopping grab thread");
    _threadStop = true;
    return true;
  }
  if (_threadStop) {
    DEBUG_STREAM_COMM("Grab thread stopped");
    return true;
  }
  return false;
}

void ZedCameraOne::handleDynamicSettings()
{
  // Cleared before applying: a change requested meanwhile sets it again
  if (!_svoMode && (!_simMode || SIM_VIDEO_SETTINGS) && _triggerUpdateDynParams.exchange(false)) {
    applyDynamicSettings();
  }

  // A limit of the automatic exposure range set to -1 at runtime: the parameter shows the camera
  // limit in use, as at start
  if (_autoExpRangeParamStale.exchange(false)) {
    std::vector<rclcpp::Parameter> shown;
    const std::pair<const char *, int> limits[] = {
      {"video.auto_exposure_time_range_min", _camAutoExpTimeRangeMin},
      {"video.auto_exposure_time_range_max", _camAutoExpTimeRangeMax}};
    for (const auto & limit : limits) {
      // Only a parameter still at -1: a newer value set meanwhile is kept
      if (limit.second > 0 && get_parameter(limit.first).as_int() < 0) {
        shown.emplace_back(limit.first, limit.second);
      }
    }
    if (!shown.empty()) {
      set_parameters(shown);
      DEBUG_STREAM_COMM("Automatic exposure range parameters updated to the camera limits in use");
    }
  }
}

void ZedCameraOne::updateGrabFrequency()
{
  double elapsed_sec = _grabFreqTimer.toc();
  _grabPeriodMean_sec->addValue(elapsed_sec);
  _grabFreqTimer.tic();
}

bool ZedCameraOne::performCameraGrab()
{
  // Serialized with the SDK calls of the service threads (SVO seek): running
  // them concurrently corrupts the SVO reader state
  {
    std::lock_guard<std::mutex> grab_lock(_grabMutex);
    _grabStatus = _zed->grab();
  }
  if (_grabStatus != sl::ERROR_CODE::SUCCESS) {
    if (_svoMode && _grabStatus == sl::ERROR_CODE::END_OF_SVOFILE_REACHED) {
      // ----> Check SVO status
      if (_svoLoop) {
        _svoLoopCount++;
        {
          std::lock_guard<std::mutex> grab_lock(_grabMutex);
          _zed->setSVOPosition(_svoFrameStart);
        }
        RCLCPP_WARN_STREAM(
          get_logger(),
          "SVO reached the end and it has been restarted from frame #"
            << _svoFrameStart);
        rclcpp::sleep_for(
          std::chrono::microseconds(
            static_cast<int>(_grabPeriodMean_sec->getAvg() * 1e6)));
        return true;
      } else {
        // ----> Stop all the other threads and Timers
        _threadStop = true;
        if (_tempPubTimer) {
          _tempPubTimer->cancel();
        }
        // <---- Stop all the other threads and Timers

        RCLCPP_WARN(get_logger(), "SVO reached the end.");

        // Force SVO status update
        if (!publishSvoStatus(_frameTimestamp.nanoseconds())) {
          RCLCPP_WARN(get_logger(), "Node stopped. Press Ctrl+C to exit.");
          return false;
        } else {
          if (_pubSvoStatus) {
            RCLCPP_WARN_STREAM(
              get_logger(),
              "Waiting for SVO status subscribers to "
              "unsubscribe. Active subscribers: "
                << _pubSvoStatus->get_subscription_count());
          }
          _diagUpdater.force_update();
          rclcpp::sleep_for(1s);
          return true;
        }
      }
      //<---- Check SVO status
    } else if (_grabStatus == sl::ERROR_CODE::CAMERA_REBOOTING ||
      _grabStatus == sl::ERROR_CODE::CAMERA_NOT_DETECTED)
    {
      // The ZED SDK reopens a lost camera by itself: CAMERA_REBOOTING while it
      // does (GMSL restart), CAMERA_NOT_DETECTED when unplugged
      const int timeout_sec = _camTimeoutSec * _maxReconnectTemp;
      if (_camDisconn.start()) {
        RCLCPP_ERROR_STREAM(
          get_logger(),
          "Camera disconnected (" << sl::toString(_grabStatus).c_str()
                                  << "). Waiting up to " << timeout_sec
                                  << " sec for it to come back...");
      }
      if (_camDisconn.elapsedSec() > timeout_sec) {
        stopOnFatalError(
          "The camera did not come back within " + std::to_string(timeout_sec) +
          " sec ('general.camera_timeout_sec' x 'general.camera_max_reconnect')");
        return false;
      }
      rclcpp::sleep_for(1s);
      return true;
    } else if (_grabStatus == sl::ERROR_CODE::CAMERA_NOT_INITIALIZED ||
      _grabStatus == sl::ERROR_CODE::FAILURE)
    {
      RCLCPP_ERROR_STREAM(
        get_logger(), "Camera issue detected: "
          << sl::toString(_grabStatus).c_str() << ". " << sl::toVerbose(_grabStatus).c_str()
          << ". Trying to recover the connection...");
      rclcpp::sleep_for(1s);
      return true;
    } else {
      // The camera is closed by `deInitNode`, once the grab thread has stopped
      stopOnFatalError(
        std::string("Critical camera error: ") + sl::toString(_grabStatus).c_str() + ". " +
        sl::toVerbose(_grabStatus).c_str());
      return false;
    }
  }
  if (_camDisconn.stop()) {
    RCLCPP_INFO(get_logger(), "Camera reconnected.");
  }
  _frameCount++;
  return true;
}

bool ZedCameraOne::isFrameToPublish()
{
  // Read once: `general.pub_frame_rate` can be changed at runtime
  const double pub_rate = _pubFrameRate;
  if (pub_rate <= 0.0 || pub_rate >= _camGrabFrameRate) {
    return true;
  }

  if (_syncPubToTs) {
    // Publish the first frame of each publishing period of the image
    // timestamp: GMSL cameras capturing at the same instant share it, so they
    // all select the same captures. The raw image timestamp is used: the
    // published one can include a per-process clock offset and half of each
    // camera's exposure, which would make the cameras select different frames.
    const int64_t period_ns = static_cast<int64_t>(1.0e9 / pub_rate);
    const int64_t img_ts_ns = static_cast<int64_t>(
      _zed->getTimestamp(sl::TIME_REFERENCE::IMAGE).getNanoseconds());
    const int64_t bucket = img_ts_ns / period_ns;
    if (bucket == _lastPubBucket) {
      return false;
    }
    _lastPubBucket = bucket;
    return true;
  }

  // Free-running decimation on the grabbed frames: publishes
  // `pub_frame_rate` / `grab_frame_rate` of them, evenly spread, also when
  // the ratio is not an integer. Counting frames instead of measuring time
  // keeps the grab jitter out and also suits an SVO not played in real time.
  _pubDecimAccum += pub_rate / _camGrabFrameRate;
  if (_pubDecimAccum < 1.0) {
    return false;
  }
  _pubDecimAccum -= 1.0;
  return true;
}

void ZedCameraOne::paceSvoPlayback(double elapsed_sec)
{
  // A live camera is paced by `grab()`; an SVO not played in real time is read
  // as fast as possible, so it is slowed down to `general.grab_frame_rate`
  if (!_svoMode || _svoRealtime || _camGrabFrameRate <= 0) {
    return;
  }
  const double period_sec = 1.0 / _camGrabFrameRate;
  if (elapsed_sec < period_sec) {
    rclcpp::sleep_for(
      std::chrono::microseconds(static_cast<int64_t>((period_sec - elapsed_sec) * 1e6)));
  }
}

void ZedCameraOne::updateFrameTimestamp()
{
  _sdkGrabTS = getFrameSdkTimestamp();

  if (_svoMode) {
    if (_useSvoTimestamp) {
      _frameTimestamp = sl_tools::slTime2Ros(_sdkGrabTS);
    } else {
      _frameTimestamp = sl_tools::slTime2Ros(_zed->getTimestamp(sl::TIME_REFERENCE::CURRENT));
    }
  } else if (_simMode && _useSimTime) {
    _frameTimestamp = get_clock()->now();
  } else {
    _frameTimestamp = sl_tools::slTime2Ros(_sdkGrabTS);
  }
}

void ZedCameraOne::publishSvoClock()
{
  if (_svoMode) {
    // ----> Publish Clock if required
    if (_useSvoTimestamp && _publishSvoClock) {
      publishClock(_zed->getTimestamp(sl::TIME_REFERENCE::IMAGE));
    }
    // <---- Publish Clock if required
  }
}

sl::Timestamp ZedCameraOne::getFrameSdkTimestamp()
{
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
  if (_tsReference == sl::TIME_REFERENCE::IMAGE_CENTER_OF_EXPOSURE) {
    sl::Timestamp ts =
      _zed->getTimestamp(sl::TIME_REFERENCE::IMAGE_CENTER_OF_EXPOSURE);
    if (ts.data_ns != 0) {
      return ts;
    }
    // The input carries no per-frame exposure (USB and HDR camera models): the SDK
    // returns 0. Fall back for the rest of the session instead of publishing
    // zeroed timestamps.
    _tsReference = sl::TIME_REFERENCE::IMAGE;
    RCLCPP_WARN(
      get_logger(),
      "'general.timestamp_reference' is set to 'IMAGE_CENTER_OF_EXPOSURE', but this "
      "input does not provide a per-frame exposure. Falling back to 'IMAGE'.");
  }
#endif
  return _zed->getTimestamp(sl::TIME_REFERENCE::IMAGE);
}

void ZedCameraOne::publishClock(const sl::Timestamp & ts)
{
  DEBUG_COMM("Publishing clock");

  if (!_pubClock) {
    return;
  }

  size_t subCount = 0;
  try {
    subCount = _pubClock->get_subscription_count();
  } catch (...) {
    rcutils_reset_error();
    DEBUG_COMM("publishClock: Exception while counting subscribers");
    return;
  }

  if (subCount == 0) {
    return;
  }

  auto msg = std::make_unique<rosgraph_msgs::msg::Clock>();
  msg->clock = sl_tools::slTime2Ros(ts);

  if (_pubClock) {
    _pubClock->publish(std::move(msg));
  }
}

bool ZedCameraOne::publishSvoStatus(uint64_t frame_ts)
{
  if (!_svoMode) {
    return false;
  }

  if (!_pubSvoStatus) {
    return false;
  }

  size_t subCount = 0;
  try {
    subCount = _pubSvoStatus->get_subscription_count();
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_COMM("publishSvoStatus: Exception while counting subscribers");
    return false;
  }

  if (subCount > 0) {
    auto msg = std::make_unique<zed_msgs::msg::SvoStatus>();

    // ----> Fill the status message
    msg->file_name = _svoFilepath;
    msg->frame_id = _zed->getSVOPosition();
    msg->total_frames = _zed->getSVONumberOfFrames();
    msg->frame_ts = frame_ts;

    if (_svoPause) {
      msg->status = zed_msgs::msg::SvoStatus::STATUS_PAUSED;
    } else if (_grabStatus == sl::ERROR_CODE::END_OF_SVOFILE_REACHED) {
      msg->frame_id = msg->total_frames - 1;
      msg->status = zed_msgs::msg::SvoStatus::STATUS_END;
    } else {
      msg->status = zed_msgs::msg::SvoStatus::STATUS_PLAYING;
    }

    msg->loop_active = _svoLoop;
    msg->loop_count = _svoLoopCount;
    msg->real_time_mode = _svoRealtime;
    // <---- Fill the status message

    // Publish the message
    if (_pubSvoStatus) {
      _pubSvoStatus->publish(std::move(msg));
    }
    return true;
  }
  return false;
}

void ZedCameraOne::callback_pubHeartbeat()
{
  if (!_pubHeartbeatStatus) {
    return;
  }

  if (!_publishStatus) {
    return;
  }

  if (_threadStop) {
    return;
  }

  // ----> Count the subscribers
  size_t sub_count = 0;
  try {
    sub_count = _pubHeartbeatStatus->get_subscription_count();
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_COMM("publishHeartbeat: Exception while counting subscribers");
    return;
  }

  if (sub_count == 0) {
    return;
  }
  // <---- Count the subscribers

  // ----> Fill the message
  auto msg = std::make_unique<zed_msgs::msg::Heartbeat>();
  msg->beat_count = ++_heartbeatCount;
  msg->camera_sn = _camSerialNumber;
  msg->full_name = this->get_fully_qualified_name();
  msg->node_name = this->get_name();
  msg->node_ns = this->get_namespace();
  msg->simul_mode = _simMode;
  msg->svo_mode = _svoMode;
  // <---- Fill the message

  // Publish the heartbeat
  if (_pubHeartbeatStatus) {
    _pubHeartbeatStatus->publish(std::move(msg));
  }
}

void ZedCameraOne::handleStreamingServer()
{
  if (_streamingServerRequired && !_streamingServerRunning) {
    DEBUG_STR("Streaming server required, but not running");
    startStreamingServer();
  }
}

void ZedCameraOne::handleSvoRecordingStatus()
{
  {
    std::lock_guard<std::mutex> lock(_recMutex);
    if (_recording) {
      _recStatus = _zed->getRecordingStatus();
      if (!_recStatus.status) {
        rclcpp::Clock steady_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(get_logger(), steady_clock, 1000.0, "Error saving frame to SVO");
      }
    }
  }
}

bool ZedCameraOne::startStreamingServer()
{
  DEBUG_STR("Starting streaming server");

  if (_zed->isStreamingEnabled()) {
    _zed->disableStreaming();
    RCLCPP_WARN(get_logger(), "A streaming server was already running and has been stopped");
  }

  sl::StreamingParameters params;
  params.adaptative_bitrate = _streamingServerAdaptiveBitrate;
  params.bitrate = _streamingServerBitrate;
  params.chunk_size = _streamingServerChunckSize;
  params.codec = _streamingServerCodec;
  params.gop_size = _streamingServerGopSize;
  params.port = _streamingServerPort;
  params.target_framerate = _streamingServerTargetFramerate;

  sl::ERROR_CODE res;
  res = _zed->enableStreaming(params);
  if (res != sl::ERROR_CODE::SUCCESS) {
    RCLCPP_ERROR_STREAM(
      get_logger(), "Error starting the Streaming server: " << sl::toString(
        res) << " - " << sl::toVerbose(res));
    _streamingServerRunning = false;
  } else {
    _streamingServerRunning = true;
    RCLCPP_INFO(get_logger(), "Streaming server started");
  }
  return _streamingServerRunning;
}

void ZedCameraOne::stopStreamingServer()
{
  if (_zed->isStreamingEnabled()) {
    _zed->disableStreaming();
    RCLCPP_INFO(get_logger(), "Streaming server stopped");
  } else {
    RCLCPP_WARN(get_logger(), "A streaming server was not enabled.");
  }

  _streamingServerRunning = false;
  _streamingServerRequired = false;
}


void ZedCameraOne::callback_enableStreaming(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::SetBool_Request> req,
  std::shared_ptr<std_srvs::srv::SetBool_Response> res)
{
  (void)request_header;

  auto cam_lock = lockCameraForCallback();
  if (!cam_lock.owns_lock()) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  if (req->data) {
    if (_streamingServerRunning) {
      RCLCPP_WARN(get_logger(), "A Streaming Server is already running");
      res->message = "A Streaming Server is already running";
      res->success = false;
      return;
    }
    // Start
    if (startStreamingServer()) {
      res->message = "Streaming Server started";
      res->success = true;
      return;
    } else {
      res->message =
        "Error occurred starting the Streaming Server. Read the log for more "
        "info";
      res->success = false;
      return;
    }
  } else {
    // Stop
    if (!_streamingServerRunning) {
      RCLCPP_WARN(
        get_logger(),
        "There is no Streaming Server active to be stopped");
      res->message = "There is no Streaming Server active to be stopped";
      res->success = false;
      return;
    }

    RCLCPP_INFO(get_logger(), "Stopping the Streaming Server");
    stopStreamingServer();

    res->message = "Streaming Server stopped";
    res->success = true;
    return;
  }
}

void ZedCameraOne::callback_startSvoRec(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<zed_msgs::srv::StartSvoRec_Request> req,
  std::shared_ptr<zed_msgs::srv::StartSvoRec_Response> res)
{
  (void)request_header;

  auto cam_lock = lockCameraForCallback();
  if (!cam_lock.owns_lock()) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  RCLCPP_INFO(get_logger(), "** Start SVO Recording service called **");

  if (_svoMode) {
    RCLCPP_WARN(
      get_logger(),
      "Cannot start SVO recording while playing SVO as input");
    res->message = "Cannot start SVO recording while playing SVO as input";
    res->success = false;
    return;
  }

  std::lock_guard<std::mutex> lock(_recMutex);

  if (_recording) {
    RCLCPP_WARN(get_logger(), "SVO Recording is already enabled");
    res->message = "SVO Recording is already enabled";
    res->success = false;
    return;
  }

  _svoRecBitrate = req->bitrate;
  if ((_svoRecBitrate != 0) &&
    ((_svoRecBitrate < 1000) || (_svoRecBitrate > 60000)))
  {
    RCLCPP_WARN(
      get_logger(),
      "'bitrate' value not valid. Please use a value "
      "in range [1000,60000], or 0 for default");
    res->message =
      "'bitrate' value not valid. Please use a value in range "
      "[1000,60000], or 0 for default";
    res->success = false;
    return;
  }

  if (req->compression_mode < 0 || req->compression_mode > 5) {
    RCLCPP_WARN(
      get_logger(),
      "'compression_mode' mode not valid. Please use a value in "
      "range [0,5]");
    res->message =
      "'compression_mode' mode not valid. Please use a value in range "
      "[0,5]";
    res->success = false;
    return;
  }
  switch (req->compression_mode) {
    case 1:
      _svoRecCompression = sl::SVO_COMPRESSION_MODE::H264;
      break;
    case 3:
      _svoRecCompression = sl::SVO_COMPRESSION_MODE::H264_LOSSLESS;
      break;
    case 4:
      _svoRecCompression = sl::SVO_COMPRESSION_MODE::H265_LOSSLESS;
      break;
    case 5:
      _svoRecCompression = sl::SVO_COMPRESSION_MODE::LOSSLESS;
      break;
    default:
      _svoRecCompression = sl::SVO_COMPRESSION_MODE::H265;
      break;
  }
  _svoRecFramerate = req->target_framerate;
  _svoRecTranscode = req->input_transcode;
  _svoRecFilename = req->svo_filename;

  if (_svoRecFilename.empty()) {
    _svoRecFilename = "zed_one.svo2";
  }

  std::string err;

  if (!startSvoRecording(err)) {
    res->message = "Error starting SVO recording: " + err;
    res->success = false;
    return;
  }

  RCLCPP_INFO(get_logger(), "SVO Recording started: ");
  RCLCPP_INFO_STREAM(get_logger(), " * Bitrate: " << _svoRecBitrate);
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Compression mode: " << sl::toString(_svoRecCompression).c_str());
  RCLCPP_INFO_STREAM(get_logger(), " * Framerate: " << _svoRecFramerate);
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Input Transcode: " << (_svoRecTranscode ? "TRUE" : "FALSE"));
  RCLCPP_INFO_STREAM(
    get_logger(), " * Filename: " << (_svoRecFilename.empty() ?
    "zed_one.svo2" :
    _svoRecFilename));

  res->message = "SVO Recording started";
  res->success = true;
}

void ZedCameraOne::callback_stopSvoRec(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
  std::shared_ptr<std_srvs::srv::Trigger_Response> res)
{
  (void)request_header;
  (void)req;

  auto cam_lock = lockCameraForCallback();
  if (!cam_lock.owns_lock()) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  RCLCPP_INFO(get_logger(), "** Stop SVO Recording service called **");

  std::lock_guard<std::mutex> lock(_recMutex);

  if (!_recording) {
    RCLCPP_WARN(get_logger(), "SVO Recording is NOT enabled");
    res->message = "SVO Recording is NOT enabled";
    res->success = false;
    return;
  }

  stopSvoRecording();

  RCLCPP_INFO(get_logger(), "SVO Recording stopped");
  res->message = "SVO Recording stopped";
  res->success = true;
}

void ZedCameraOne::callback_pauseSvoRec(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::SetBool_Request> req,
  std::shared_ptr<std_srvs::srv::SetBool_Response> res)
{
  (void)request_header;

  auto cam_lock = lockCameraForCallback();
  if (!cam_lock.owns_lock()) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  RCLCPP_INFO_STREAM(
    get_logger(),
    "** " << (req->data ? "Pause" : "Resume") <<
      " SVO Recording service called **");

  std::lock_guard<std::mutex> lock(_recMutex);

  if (!_recording) {
    RCLCPP_WARN(get_logger(), "SVO Recording is NOT enabled");
    res->message = "SVO Recording is NOT enabled";
    res->success = false;
    return;
  }

  // The frames grabbed while paused are simply not written: the recording stays
  // open and resumes into the same file.
  _zed->pauseRecording(req->data);

  res->message = req->data ? "SVO Recording paused" : "SVO Recording resumed";
  res->success = true;
  RCLCPP_INFO_STREAM(get_logger(), res->message);
}

void ZedCameraOne::callback_pauseSvoInput(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
  std::shared_ptr<std_srvs::srv::Trigger_Response> res)
{
  (void)request_header;

  auto cam_lock = lockCameraForCallback();
  if (!cam_lock.owns_lock()) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  RCLCPP_INFO(get_logger(), "** Pause SVO Input service called **");

  std::lock_guard<std::mutex> lock(_recMutex);

  if (!_svoMode) {
    RCLCPP_WARN(get_logger(), "The node is not using an SVO as input");
    res->message = "The node is not using an SVO as inpu";
    res->success = false;
    return;
  }

  if (_svoRealtime) {
    RCLCPP_WARN(
      get_logger(),
      "SVO input can be paused only if SVO is not in RealTime mode");
    res->message =
      "SVO input can be paused only if SVO is not in RealTime mode";
    res->success = false;
    _svoPause = false;
    return;
  }

  if (!_svoPause) {
    RCLCPP_WARN(get_logger(), "SVO is paused");
    res->message = "SVO is paused";
    _svoPause = true;
  } else {
    RCLCPP_WARN(get_logger(), "SVO is playing");
    res->message = "SVO is playing";
    _svoPause = false;
  }
  res->success = true;
}

void ZedCameraOne::callback_setSvoFrame(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<zed_msgs::srv::SetSvoFrame_Request> req,
  std::shared_ptr<zed_msgs::srv::SetSvoFrame_Response> res)
{
  (void)request_header;

  auto cam_lock = lockCameraForCallback();
  if (!cam_lock.owns_lock()) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  RCLCPP_INFO(get_logger(), "** Set SVO Frame service called **");

  constexpr double SVO_FRAME_SET_MIN_INTERVAL =
    0.5;    // Minimum interval in seconds between frame changes to prevent
            // excessive seeking

  // ----> Check service call frequency
  if (_setSvoFrameCheckTimer.toc() < SVO_FRAME_SET_MIN_INTERVAL) {
    RCLCPP_WARN(get_logger(), "SVO frame set too fast");
    res->message = "SVO frame set too fast";
    res->success = false;
    return;
  }
  _setSvoFrameCheckTimer.tic();
  // <---- Check service call frequency

  std::lock_guard<std::mutex> lock(_recMutex);

  if (!_svoMode) {
    RCLCPP_WARN(get_logger(), "The node is not using an SVO as input");
    res->message = "The node is not using an SVO as input";
    res->success = false;
    return;
  }

  int frame = req->frame_id;
  int svo_frames = _zed->getSVONumberOfFrames();
  if (frame >= svo_frames) {
    std::stringstream ss;
    ss << "Frame number is out of range. SVO has " << svo_frames << " frames";
    RCLCPP_WARN(get_logger(), ss.str().c_str());
    res->message = ss.str();
    res->success = false;
    return;
  }

  // Guard the SDK call against a concurrent grab() in the grab thread
  {
    std::lock_guard<std::mutex> grab_lock(_grabMutex);
    _zed->setSVOPosition(frame);
  }
  RCLCPP_INFO_STREAM(get_logger(), "SVO frame set to " << frame);
  res->message = "SVO frame set to " + std::to_string(frame);

  // if svo is paused, ensure one grab can update topics
  if (_svoPause) {
    _grabOnce = true;
    _grabImuOnce = true;
  }

  res->success = true;
}

bool ZedCameraOne::startSvoRecording(std::string & errMsg)
{
  sl::RecordingParameters params;

  params.bitrate = _svoRecBitrate;
  params.compression_mode = _svoRecCompression;
  params.target_framerate = _svoRecFramerate;
  params.transcode_streaming_input = _svoRecTranscode;
  params.video_filename = _svoRecFilename.c_str();
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  params.encoding_preset = _svoRecEncodingPreset;
  // AES-256-CTR encryption of the SVO file. The same value must be given as
  // 'svo.decryption_key' to play the recording back. Needs OpenSSL at runtime.
  params.encryption_key = _svoRecEncryptionKey.c_str();
#endif

  sl::ERROR_CODE err = _zed->enableRecording(params);
  errMsg = sl::toString(err);

  if (err != sl::ERROR_CODE::SUCCESS) {
    RCLCPP_ERROR_STREAM(
      get_logger(),
      "Error starting SVO recording: " << errMsg);
    return false;
  }

  _recording = true;

  return true;
}

void ZedCameraOne::stopSvoRecording()
{
  if (_recording) {
    _recording = false;
    _zed->disableRecording();
  }
}

void ZedCameraOne::callback_reboot(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
  std::shared_ptr<std_srvs::srv::Trigger_Response> res)
{
  (void)request_header;
  (void)req;

  RCLCPP_INFO(get_logger(), "** Reboot camera service called **");

  // Every callback of the node that uses the camera (timers, services,
  // parameters, diagnostic) belongs to the default mutually exclusive callback
  // group, like this one: none of them runs before this callback returns. The
  // data threads are stopped and started again here.
  std::lock_guard<std::mutex> lock(_rebootMutex);

  if (_nodeDeinitialized || _zed == nullptr) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  try {
    rebootCamera(res);
  } catch (const std::exception & e) {
    // The camera and the data threads are in an unknown state: stop the node
    // instead of leaving it running without data
    _camReboot.stop("failed");
    res->success = false;
    const std::string reason = std::string("The camera reboot failed (") + e.what() + ")";
    res->message = reason + ": the node is stopped.";
    stopOnFatalError(reason);
  }
}

void ZedCameraOne::rebootCamera(std::shared_ptr<std_srvs::srv::Trigger_Response> res)
{
  if (_zed->getCameraInformation().input_type != sl::INPUT_TYPE::GMSL) {
    res->message = "Only the GMSL cameras can be rebooted.";
    res->success = false;
    RCLCPP_WARN_STREAM(get_logger(), res->message);
    return;
  }

  RCLCPP_WARN(
    get_logger(),
    "Rebooting the camera: no data is published until it is reopened.");
  RCLCPP_WARN(
    get_logger(),
    "The other GMSL cameras of this device can stop for a few seconds.");
  const auto reboot_start = std::chrono::steady_clock::now();
  _camReboot.start();
  _diagUpdater.force_update();

  // ----> Stop the data threads
  _threadStop = true;
  for (std::thread * th : {&_grabThread, &_vdThread, &_sensThread}) {
    try {
      if (th->joinable()) {
        th->join();
      }
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Thread joining exception: " << e.what());
    }
  }
  if (_tempPubTimer) {
    _tempPubTimer->cancel();
  }
  // <---- Stop the data threads

  // ----> Close the camera
  std::string rec_msg;
  {
    std::lock_guard<std::mutex> rec_lock(_recMutex);
    if (_recording) {
      stopSvoRecording();
      rec_msg = " The SVO recording has been stopped.";
      RCLCPP_WARN(get_logger(), "SVO recording stopped by the camera reboot.");
    }
  }

  // The streaming server is started again with the camera
  const bool streaming = _streamingServerRunning;
  if (streaming) {
    _zed->disableStreaming();
    _streamingServerRunning = false;
  }

  closeCamera();
  // <---- Close the camera

  sl::ERROR_CODE reboot_err = sl::CameraOne::reboot();
  if (reboot_err != sl::ERROR_CODE::SUCCESS) {
    RCLCPP_WARN_STREAM(
      get_logger(), "The camera could not be rebooted ("
        << sl::toString(reboot_err).c_str() << "): reopening it.");
  }

  // ----> Reopen the camera
  createZedObject();
  if (!reopenCamera()) {
    res->success = false;
    if (_nodeDeinitialized) {
      _camReboot.stop("interrupted by the node shutdown");
      res->message = "The node is shutting down.";
      return;
    }
    _camReboot.stop("the camera did not come back");
    res->message = "The camera did not come back after the reboot: the node is stopped.";
    stopOnFatalError("The camera did not come back after the reboot");
    return;
  }
  if (_nodeDeinitialized) {
    // Ctrl+C during the reopening: `deInitNode` closes the camera
    _camReboot.stop("interrupted by the node shutdown");
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }
  // A disconnection in progress before the reboot is over: its timeout must
  // not apply to the reopened camera
  _camDisconn.stop();
  _grabStatus = sl::ERROR_CODE::LAST;
  _uptimer.tic();

  // The self-calibration can refine the calibration at each opening
  setupCameraInfoMessages();

  // The reboot restored the default video settings: apply all of them again
  for (auto & param : _camDynParMapChanged) {
    param.second = true;
  }
  _triggerUpdateDynParams = true;

  if (streaming) {
    startStreamingServer();
  }

  initCudaBufferTransport();

  _threadStop = false;
  initThreadsAndTimers();
  // <---- Reopen the camera

  const double elapsed_sec = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - reboot_start).count();

  std::ostringstream msg;
  if (reboot_err == sl::ERROR_CODE::SUCCESS) {
    msg << "Camera rebooted and reopened in " << std::fixed << std::setprecision(1)
        << elapsed_sec << " sec.";
  } else {
    msg << "The camera could not be rebooted (" << sl::toString(reboot_err).c_str()
        << "): it has been closed and reopened.";
  }
  std::ostringstream result;
  if (reboot_err != sl::ERROR_CODE::SUCCESS) {
    result << "not rebooted (" << sl::toString(reboot_err).c_str() << "), ";
  }
  result << "reopened in " << std::fixed << std::setprecision(1) << elapsed_sec << " sec";
  _camReboot.stop(result.str());
  _diagUpdater.force_update();

  msg << rec_msg;
  res->message = msg.str();
  res->success = (reboot_err == sl::ERROR_CODE::SUCCESS);
  RCLCPP_INFO_STREAM(get_logger(), res->message);
}

bool ZedCameraOne::reopenCamera()
{
  // Open the same camera again, also if it was selected by ID: the IDs can
  // change when the cameras restart
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 51
  _initParams.input.setFromSerialNumber(_camSerialNumber, sl::BUS_TYPE::GMSL);
#else
  _initParams.input.setFromSerialNumber(_camSerialNumber);
#endif

  // The camera is waited for as after a disconnection
  const int timeout_sec = _camTimeoutSec * _maxReconnectTemp;
  const auto start = std::chrono::steady_clock::now();

  while (!_nodeDeinitialized) {
    // Wait for the camera to be listed again before opening it, so that the
    // ZED SDK does not log an error for each attempt while it restarts
    const auto devices = sl::CameraOne::getDeviceList();
    const bool listed = std::any_of(
      devices.begin(), devices.end(), [this](const sl::DeviceProperties & dev) {
        return dev.serial_number == static_cast<unsigned int>(_camSerialNumber) &&
        dev.camera_state == sl::CAMERA_STATE::AVAILABLE;
      });
    _connStatus = listed ? _zed->open(_initParams) : sl::ERROR_CODE::CAMERA_NOT_DETECTED;

    // Negative codes are warnings: the camera is open, with a fallback
    if (_connStatus <= sl::ERROR_CODE::SUCCESS && _zed->isOpened()) {
      _connStatus = sl::ERROR_CODE::SUCCESS;
      return true;
    }
    if (_connStatus < sl::ERROR_CODE::SUCCESS) {
      // The settings that opened the camera before the reboot do not work anymore
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "The camera could not be opened again (" << sl::toString(_connStatus).c_str()
                                                 << "). Check the ZED SDK messages above.");
      return false;
    }

    const double elapsed_sec = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start).count();
    if (elapsed_sec > timeout_sec) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "The camera is not available " << timeout_sec
                                       << " sec after the reboot ('general.camera_timeout_sec' x "
          "'general.camera_max_reconnect'): " << sl::toString(_connStatus).c_str());
      return false;
    }

    _diagUpdater.force_update();
    DEBUG_STREAM_COMM(
      "Camera not available yet after the reboot: " << sl::toString(_connStatus).c_str());
    rclcpp::sleep_for(1s);
  }

  return false;
}

void ZedCameraOne::startHeartbeatTimer()
{
  if (_heartbeatTimer != nullptr) {
    _heartbeatTimer->cancel();
  }

  std::chrono::milliseconds pubPeriod_msec(HEARTBEAT_INTERVAL_MS);
  _heartbeatTimer = create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(pubPeriod_msec),
    std::bind(&ZedCameraOne::callback_pubHeartbeat, this));
}

}  // namespace stereolabs

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable
// when its library is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(stereolabs::ZedCameraOne)
