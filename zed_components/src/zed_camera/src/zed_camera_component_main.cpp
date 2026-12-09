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

#include "zed_camera_component.hpp"

#include <sl/CameraOne.hpp>

#include <sys/resource.h>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <limits>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/utilities.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <algorithm>
#include <cstdlib>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <vector>
#include <sstream>
#include <filesystem>
#include <iomanip>

#include "sl_logging.hpp"

#ifdef FOUND_HUMBLE
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#elif defined FOUND_JAZZY
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#elif defined FOUND_ROLLING
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#elif defined FOUND_LYRICAL
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#elif defined FOUND_FOXY
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#else
// Default to the modern header for any other ROS 2 distro (e.g. non-LTS such as
// Iron/Kilted, or future releases). These are not officially tested.
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#endif

#include <sl/Camera.hpp>

#include "sl_tools.hpp"

using namespace std::chrono_literals;
using namespace std::placeholders;

// Used for simulation data input
#define ZED_SDK_PORT 30000

namespace stereolabs
{

ZedCamera::ZedCamera(const rclcpp::NodeOptions & options)
: Node("zed_node", options),
  mDepthDisabled(false),                   // 530
  mStreamingServerRequired(false),         // 647
  mQos(QOS_QUEUE_SIZE),                    // 693
  mThreadStop(false),                      // 954
  mNodeDeinitialized(false),               // 955
  mStreamingServerRunning(false),          // 1020
  mUptimer(get_clock()),                   // 1046
  mDiagUpdater(this),                      // 1075
  mImuTfFreqTimer(get_clock()),            // 1077
  mGrabFreqTimer(get_clock()),             // 1078
  mImuFreqTimer(get_clock()),              // 1079
  mBaroFreqTimer(get_clock()),             // 1080
  mMagFreqTimer(get_clock()),              // 1081
  mOdomFreqTimer(get_clock()),             // 1082
  mPoseFreqTimer(get_clock()),             // 1083
  mPcPubFreqTimer(get_clock()),            // 1084
  mVdPubFreqTimer(get_clock()),            // 1085
  mOdFreqTimer(get_clock()),               // 1087
  mBtFreqTimer(get_clock()),               // 1088
  mPcFreqTimer(get_clock()),               // 1089
  mGnssFixFreqTimer(get_clock()),          // 1090
  mFrameTimestamp(TIMEZERO_ROS),           // 1097
  mGnssTimestamp(TIMEZERO_ROS),            // 1098
  mLastTs_imu(TIMEZERO_ROS),               // 1099
  mLastSeenTs_imu(TIMEZERO_ROS),           // 1099
  mLastTs_baro(TIMEZERO_ROS),              // 1100
  mLastTs_mag(TIMEZERO_ROS),               // 1101
  mLastTs_odom(TIMEZERO_ROS),              // 1102
  mLastTs_pose(TIMEZERO_ROS),              // 1103
  mLastTs_pc(TIMEZERO_ROS),                // 1104
  mPrevTs_pc(TIMEZERO_ROS),                // 1105
  mLastClock(TIMEZERO_ROS),                // 1107
  mSetSvoFrameCheckTimer(get_clock())      // 1136
{
  try {
    mUsingIPC = options.use_intra_process_comms();

    RCLCPP_INFO(get_logger(), "================================");
    RCLCPP_INFO(get_logger(), "      ZED Camera Component ");
    RCLCPP_INFO(get_logger(), "================================");
    RCLCPP_INFO(get_logger(), " * IPC: %s", mUsingIPC ? "enabled" : "disabled");

    auto context = options.context();

    rclcpp::contexts::get_global_default_context()->is_valid();

    if (!rclcpp::contexts::get_global_default_context() ||
      !rclcpp::contexts::get_global_default_context()->is_valid())
    {
      throw std::runtime_error("the global ROS context is not valid");
    }

    if (!context || !context->is_valid()) {
      throw std::runtime_error("the node ROS context is not valid");
    }

    // Set the name of the main thread for easier identification in
    // system monitors
    pthread_setname_np(pthread_self(), (get_name() + std::string("_main")).c_str());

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
            << "." << static_cast<int>(SDK_PATCH_MIN_SUPP) << " or newer up to v" <<
          static_cast<int>(SDK_MAJOR_MAX_SUPP) << "." << static_cast<int>(SDK_MINOR_MAX_SUPP) <<
          ".");
      RCLCPP_INFO_STREAM(
        get_logger(), "* Detected SDK v"
          << ZED_SDK_MAJOR_VERSION << "."
          << ZED_SDK_MINOR_VERSION << "."
          << ZED_SDK_PATCH_VERSION << "-"
          << ZED_SDK_BUILD_ID);
      throw std::runtime_error("unsupported ZED SDK version");
    }

    sl::setEnvironmentVariable("ZED_SDK_DISABLE_PROGRESS_BAR_LOG", "1");

    // ----> Start a "one shot timer" to initialize the node and make `shared_from_this` available
    DEBUG_COMM("Creating one-shot initialization timer...");
    mInitTimer = create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&ZedCamera::initNode, this));
    // <---- Start a "one shot timer" to initialize the node and make `shared_from_this` available

    DEBUG_COMM("Waiting for node initialization...");
  } catch (const std::exception & e) {
    // Rethrown: the container reports the failed load and keeps running
    RCLCPP_ERROR_STREAM(
      get_logger(),
      "The ZED node cannot be created: " << e.what());
    throw;
  }
}

void ZedCamera::initNode()
{
  RCLCPP_INFO(get_logger(), " * namespace: %s", get_namespace());
  RCLCPP_INFO(get_logger(), " * node name: %s", get_name());
  RCLCPP_INFO(get_logger(), "================================");

  RCLCPP_INFO(get_logger(), "Starting node initialization...");

  // Stop the timer for "one shot" initialization
  mInitTimer->cancel();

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

void ZedCamera::initNodeImpl()
{
  // ----> Publishers/Subscribers options
#ifndef FOUND_FOXY
  mPubOpt.qos_overriding_options =
    rclcpp::QosOverridingOptions::with_default_policies();
  mSubOpt.qos_overriding_options =
    rclcpp::QosOverridingOptions::with_default_policies();
#endif
  // <---- Publishers/Subscribers options

  // Parameters initialization
  initParameters();

  // ----> Diagnostic initialization
  std::string info = sl::toString(mCamUserModel).c_str();
  mDiagUpdater.add(
    info, this,
    &ZedCamera::callback_updateDiagnostic);
  std::string hw_id = std::string("Stereolabs camera: ") + mCameraName;
  mDiagUpdater.setHardwareID(hw_id);
  // <---- Diagnostic initialization

  // Services initialization
  initServices();

  // ----> Start camera
  if (!startCamera()) {
    throw sl_tools::NodeFatalError("The camera could not be started");
  }
  // <---- Start camera

  // Services that run in their own callback group: they need the open camera
  initModuleServices();

  // Callback when the node is destroyed
  // This is used to stop the camera when the node is destroyed
  // and to stop the timers

  // Close camera callback before shutdown
  using rclcpp::contexts::get_global_default_context;
#ifndef FOUND_FOXY
  mPreShutdownHandle =
#endif
  get_global_default_context()->add_pre_shutdown_callback(
    [this]() {
      DEBUG_COMM("ZED Component is shutting down");
      deInitNode();
      DEBUG_COMM("ZED Component is shutting down - done");
    });

  // Dynamic parameters callback
  mParamChangeCallbackHandle = add_on_set_parameters_callback(
    std::bind(&ZedCamera::callback_dynamicParamChange, this, _1));
}

void ZedCamera::stopOnFatalError(const std::string & reason)
{
  std::lock_guard<std::mutex> lock(mFatalErrMutex);
  // The first error wins; nothing to do while the node is being destroyed
  if (mFatalError.exchange(true) || mNodeDeinitialized) {
    return;
  }
  mFatalErrReason = reason;
  mThreadStop = true;

  RCLCPP_ERROR_STREAM(get_logger(), reason << ". Stopping the node.");

  // `deInitNode` joins the data threads and waits for a camera reboot in
  // progress, and this function can be called from both: run it from the node
  // executor instead. Created under the lock, so the callback always sees it.
  try {
    mFatalErrTimer = create_wall_timer(
      std::chrono::milliseconds(1),
      std::bind(&ZedCamera::callback_fatalError, this));
  } catch (const std::exception & e) {
    // The context is shutting down: the pre-shutdown callback or the
    // destructor stops the node. Never throw from here (called in handlers).
    DEBUG_STREAM_COMM("Fatal error timer not created: " << e.what());
  }
}

void ZedCamera::callback_fatalError()
{
  {
    std::lock_guard<std::mutex> lock(mFatalErrMutex);
    mFatalErrTimer->cancel();
  }
  if (mFatalErrorHandled.exchange(true)) {
    return;
  }

  // Stop the threads and close the camera
  deInitNode();

  // ----> Leave an inert node: nothing can reach the closed camera anymore
  for (auto timer : {mInitTimer, mPathTimer, mFusedPcTimer, mTempPubTimer,
      mGnssPubCheckTimer, mHeartbeatTimer})
  {
    if (timer) {
      timer->cancel();
    }
  }
  if (mParamChangeCallbackHandle) {
    remove_on_set_parameters_callback(mParamChangeCallbackHandle.get());
    mParamChangeCallbackHandle.reset();
  }
  mEnableDepthSrv.reset();
  mResetOdomSrv.reset();
  mResetPosTrkSrv.reset();
  mSetPoseSrv.reset();
  mSaveAreaMemorySrv.reset();
  mEnableObjDetSrv.reset();
  mEnableBodyTrkSrv.reset();
  mEnableMappingSrv.reset();
  mStartSvoRecSrv.reset();
  mStopSvoRecSrv.reset();
  mPauseSvoRecSrv.reset();
  mPauseSvoSrv.reset();
  mSetSvoFrameSrv.reset();
  mSetRoiSrv.reset();
  mResetRoiSrv.reset();
  mToLlSrv.reset();
  mFromLlSrv.reset();
  mEnableStreamingSrv.reset();
  mRebootSrv.reset();
  // <---- Leave an inert node

  if (mExitOnFailure) {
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

void ZedCamera::deInitNode()
{
  // Once only, also when called from two threads (pre-shutdown and destructor)
  if (mNodeDeinitialized.exchange(true)) {
    return;
  }

  // Wait for a camera reboot in progress: it stops when it sees the flag above
  std::lock_guard<std::mutex> reboot_lock(mRebootMutex);

  DEBUG_COMM("De-initializing ZED Component");

  // ----> Stop subscribers
  DEBUG_COMM("Stopping subscribers");
  mClickedPtSub.reset();
  mGnssFixSub.reset();
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
  mMotionPriorSub.reset();
#endif
  mClockSub.reset();
  DEBUG_COMM("... subscribers stopped");
  // <---- Stop subscribers

  if (mObjDetRunning) {
    DEBUG_COMM("Stopping Object Detection");
    std::lock_guard<std::mutex> lock(mObjDetMutex);
    stopObjDetect();
    DEBUG_COMM("... Object Detection stopped");
  }

  if (mBodyTrkRunning) {
    DEBUG_COMM("Stopping Body Tracking");
    std::lock_guard<std::mutex> lock(mBodyTrkMutex);
    stopBodyTracking();
    DEBUG_COMM("... Body Tracking stopped");
  }

  if (mSpatialMappingRunning) {
    DEBUG_COMM("Stopping 3D Mapping");
    std::lock_guard<std::mutex> lock(mMappingMutex);
    stop3dMapping();
    DEBUG_COMM("... 3D Mapping stopped");
  }

  if (mPathTimer) {
    DEBUG_COMM("Stopping path timer");
    mPathTimer->cancel();
    DEBUG_COMM("... path timer stopped");
  }

  if (mFusedPcTimer) {
    DEBUG_COMM("Stopping fused cloud timer");
    mFusedPcTimer->cancel();
    DEBUG_COMM("... fused cloud timer stopped");
  }

  if (mTempPubTimer) {
    DEBUG_COMM("Stopping temperatures timer");
    mTempPubTimer->cancel();
    DEBUG_COMM("... temperatures timer stopped");
  }

  // ----> Verify that all the threads are not active
  DEBUG_COMM("Stopping running threads");
  if (!mThreadStop) {
    mThreadStop = true;
  }

  DEBUG_COMM("Waiting for sensors thread...");
  try {
    if (mSensThread.joinable()) {
      mSensThread.join();
    }
  } catch (std::system_error & e) {
    DEBUG_STREAM_COMM("Sensors thread joining exception: " << e.what());
  }
  DEBUG_COMM("... sensors thread stopped");

  DEBUG_COMM("Waiting for video/depth thread...");
  try {
    if (mVdThread.joinable()) {
      mVdThread.join();
    }
  } catch (std::system_error & e) {
    DEBUG_STREAM_COMM("Video/Depth thread joining exception: " << e.what());
  }
  DEBUG_COMM("... video/depth thread stopped");

  DEBUG_COMM("Waiting for Point Cloud thread...");
  try {
    if (mPcThread.joinable()) {
      mPcThread.join();
    }
  } catch (std::system_error & e) {
    DEBUG_STREAM_COMM("Pointcloud thread joining exception: " << e.what());
  }
  DEBUG_COMM("... Point Cloud thread stopped");

  DEBUG_COMM("Waiting for grab thread...");
  try {
    if (mGrabThread.joinable()) {
      mGrabThread.join();
    }
  } catch (std::system_error & e) {
    DEBUG_STREAM_COMM("Grab thread joining exception: " << e.what());
  }
  DEBUG_COMM("... grab thread stopped");
  // <---- Verify that all the threads are not active

  DEBUG_COMM("All threads stopped. Closing camera...");
  {
    // Waits for the executor callback that is using the camera, if any: the
    // callbacks started from now on see `mNodeDeinitialized` and do not use it
    std::lock_guard<std::mutex> cam_lock(mCamUseMutex);
    closeCamera();
  }
  DEBUG_COMM("... camera closed");
}

std::unique_lock<std::mutex> ZedCamera::lockCameraForCallback()
{
  std::unique_lock<std::mutex> lock(mCamUseMutex);
  if (mNodeDeinitialized || mZed == nullptr) {
    lock.unlock();
  }
  return lock;
}

ZedCamera::~ZedCamera()
{
#ifndef FOUND_FOXY
  // A component can be unloaded before the shutdown: the callback must not run
  // on the destroyed node
  rclcpp::contexts::get_global_default_context()->remove_pre_shutdown_callback(
    mPreShutdownHandle);
#endif
  deInitNode();
  if (_debugCommon) {
    std::cout << "[ZedCamera] Destructor called" << std::endl << std::flush;
  }
}

void ZedCamera::initModuleServices()
{
  // Enabling or disabling a module, or restarting the positional tracking, can
  // take seconds: these services have their own callback group, so that the
  // parameter services and the other callbacks of the node are not blocked
  // meanwhile. Unlike the services of the default callback group, they are not
  // held back while `initNode` runs: they are created once the camera is open.
  // They lock `mRebootMutex`, so they never run during a camera reboot or the
  // node shutdown.
  std::string srv_prefix = "~/";
  std::string srv_name;

  mModuleSrvCbGroup =
    create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
#if defined(FOUND_FOXY) || defined(FOUND_HUMBLE)
  const auto & module_srv_qos = rmw_qos_profile_services_default;
#else
  const auto module_srv_qos = rclcpp::ServicesQoS();
#endif

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 52
  // With ZED SDK v5.2 we can use Positional Tracking `GEN_3` even if depth is disabled
  const bool pos_trk_srv =
    mPosTrackingEnabled &&
    (!mDepthDisabled || mPosTrkMode == sl::POSITIONAL_TRACKING_MODE::GEN_3);
#else
  const bool pos_trk_srv = mPosTrackingEnabled && !mDepthDisabled;
#endif
  if (pos_trk_srv) {
    // Reset Pose
    srv_name = srv_prefix + mSrvResetPoseName;
    mResetPosTrkSrv = create_service<std_srvs::srv::Trigger>(
      srv_name,
      std::bind(&ZedCamera::callback_resetPosTracking, this, _1, _2, _3),
      module_srv_qos, mModuleSrvCbGroup);
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Advertised on service: '"
        << mResetPosTrkSrv->get_service_name() << "'");
    // Set Pose
    srv_name = srv_prefix + mSrvSetPoseName;
    mSetPoseSrv = create_service<zed_msgs::srv::SetPose>(
      srv_name, std::bind(&ZedCamera::callback_setPose, this, _1, _2, _3),
      module_srv_qos, mModuleSrvCbGroup);
    RCLCPP_INFO_STREAM(
      get_logger(), " * Advertised on service: '"
        << mSetPoseSrv->get_service_name()
        << "'");
    // Save Area Memory: exporting the area map can take seconds
    srv_name = srv_prefix + mSrvSaveAreaMemoryName;
    mSaveAreaMemorySrv = create_service<zed_msgs::srv::SaveAreaMemory>(
      srv_name,
      std::bind(&ZedCamera::callback_saveAreaMemory, this, _1, _2, _3),
      module_srv_qos, mModuleSrvCbGroup);
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Advertised on service: '"
        << mSaveAreaMemorySrv->get_service_name() << "'");
  }

  if (mDepthDisabled) {
    return;
  }

  // Enable Object Detection
  srv_name = srv_prefix + mSrvEnableObjDetName;
  mEnableObjDetSrv = create_service<std_srvs::srv::SetBool>(
    srv_name,
    std::bind(&ZedCamera::callback_enableObjDet, this, _1, _2, _3),
    module_srv_qos, mModuleSrvCbGroup);
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Advertised on service: '"
      << mEnableObjDetSrv->get_service_name() << "'");

  // Enable BodyTracking
  srv_name = srv_prefix + mSrvEnableBodyTrkName;
  mEnableBodyTrkSrv = create_service<std_srvs::srv::SetBool>(
    srv_name,
    std::bind(&ZedCamera::callback_enableBodyTrk, this, _1, _2, _3),
    module_srv_qos, mModuleSrvCbGroup);
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Advertised on service: '"
      << mEnableBodyTrkSrv->get_service_name() << "'");

  if (mPosTrackingEnabled) {
    // Enable Mapping
    srv_name = srv_prefix + mSrvEnableMappingName;
    mEnableMappingSrv = create_service<std_srvs::srv::SetBool>(
      srv_name,
      std::bind(&ZedCamera::callback_enableMapping, this, _1, _2, _3),
      module_srv_qos, mModuleSrvCbGroup);
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Advertised on service: '"
        << mEnableMappingSrv->get_service_name() << "'");
  }
}

void ZedCamera::initServices()
{
  RCLCPP_INFO(get_logger(), "=== SERVICES ===");

  std::string srv_name;

  std::string srv_prefix = "~/";

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 52
  // With ZED SDK v5.2 we can use Positional Tracking `GEN_3` even if depth is disabled
  if (!mDepthDisabled || mPosTrkMode == sl::POSITIONAL_TRACKING_MODE::GEN_3) {
#else
  if (!mDepthDisabled) {
#endif

    if (mPosTrackingEnabled) {
      // Reset Odometry
      srv_name = srv_prefix + mSrvResetOdomName;
      mResetOdomSrv = create_service<std_srvs::srv::Trigger>(
        srv_name,
        std::bind(&ZedCamera::callback_resetOdometry, this, _1, _2, _3));
      RCLCPP_INFO_STREAM(
        get_logger(), " * Advertised on service: '"
          << mResetOdomSrv->get_service_name()
          << "'");
      // `reset_pos_tracking`, `set_pose` and `save_area_memory` are created by
      // `initModuleServices`, once the camera is open
    }
  }

  if (!mDepthDisabled) {
    // Enable Depth Processing
    srv_name = srv_prefix + mSrvEnableDepthName;
    mEnableDepthSrv = create_service<std_srvs::srv::SetBool>(
      srv_name,
      std::bind(&ZedCamera::callback_enableDepth, this, _1, _2, _3));
  }
  // The services that enable a module are created by `initModuleServices`,
  // once the camera is open

  // Enable Streaming
  srv_name = srv_prefix + mSrvEnableStreamingName;
  mEnableStreamingSrv = create_service<std_srvs::srv::SetBool>(
    srv_name,
    std::bind(&ZedCamera::callback_enableStreaming, this, _1, _2, _3));
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Advertised on service: '"
      << mEnableStreamingSrv->get_service_name() << "'");

  // Start SVO Recording
  srv_name = srv_prefix + mSrvStartSvoRecName;
  mStartSvoRecSrv = create_service<zed_msgs::srv::StartSvoRec>(
    srv_name,
    std::bind(&ZedCamera::callback_startSvoRec, this, _1, _2, _3));
  RCLCPP_INFO_STREAM(
    get_logger(), " * Advertised on service: '"
      << mStartSvoRecSrv->get_service_name()
      << "'");
  // Stop SVO Recording
  srv_name = srv_prefix + mSrvStopSvoRecName;
  mStopSvoRecSrv = create_service<std_srvs::srv::Trigger>(
    srv_name, std::bind(&ZedCamera::callback_stopSvoRec, this, _1, _2, _3));
  RCLCPP_INFO_STREAM(
    get_logger(), " * Advertised on service: '"
      << mStopSvoRecSrv->get_service_name()
      << "'");

  // Pause/resume SVO Recording
  srv_name = srv_prefix + mSrvPauseSvoRecName;
  mPauseSvoRecSrv = create_service<std_srvs::srv::SetBool>(
    srv_name, std::bind(&ZedCamera::callback_pauseSvoRec, this, _1, _2, _3));
  RCLCPP_INFO_STREAM(
    get_logger(), " * Advertised on service: '"
      << mPauseSvoRecSrv->get_service_name()
      << "'");

  // Pause SVO (only if the realtime playing mode is disabled)
  if (mSvoMode) {
    if (!mSvoRealtime) {
      srv_name = srv_prefix + mSrvToggleSvoPauseName;
      mPauseSvoSrv = create_service<std_srvs::srv::Trigger>(
        srv_name,
        std::bind(&ZedCamera::callback_pauseSvoInput, this, _1, _2, _3));
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Advertised on service: '" << mPauseSvoSrv->get_service_name() << "'");
    }

    //Set Service for SVO frame
    srv_name = srv_prefix + mSrvSetSvoFrameName;
    mSetSvoFrameSrv = create_service<zed_msgs::srv::SetSvoFrame>(
      srv_name,
      std::bind(&ZedCamera::callback_setSvoFrame, this, _1, _2, _3));
    RCLCPP_INFO_STREAM(
      get_logger(), " * Advertised on service: '" << mSetSvoFrameSrv->get_service_name() << "'");
  }

  // Set ROI
  srv_name = srv_prefix + mSrvSetRoiName;
  mSetRoiSrv = create_service<zed_msgs::srv::SetROI>(
    srv_name, std::bind(&ZedCamera::callback_setRoi, this, _1, _2, _3));
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Advertised on service: '" << mSetRoiSrv->get_service_name() << "'");
  // Reset ROI
  srv_name = srv_prefix + mSrvResetRoiName;
  mResetRoiSrv = create_service<std_srvs::srv::Trigger>(
    srv_name, std::bind(&ZedCamera::callback_resetRoi, this, _1, _2, _3));
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Advertised on service: '" << mResetRoiSrv->get_service_name() << "'");

  if (!mSvoMode && !mSimMode && !mStreamMode) {
    // Reboot the camera
    srv_name = srv_prefix + mSrvRebootName;
    mRebootSrv = create_service<std_srvs::srv::Trigger>(
      srv_name, std::bind(&ZedCamera::callback_reboot, this, _1, _2, _3));
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Advertised on service: '" << mRebootSrv->get_service_name() << "'");
  }

  if (mPosTrackingEnabled && mGnssFusionEnabled) {
    // To Latitude/Longitude
    srv_name = srv_prefix + mSrvToLlName;
    mToLlSrv = create_service<robot_localization::srv::ToLL>(
      srv_name, std::bind(&ZedCamera::callback_toLL, this, _1, _2, _3));
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Advertised on service: '" << mToLlSrv->get_service_name() << "'");
    // From Latitude/Longitude
    srv_name = srv_prefix + mSrvFromLlName;
    mFromLlSrv = create_service<robot_localization::srv::FromLL>(
      srv_name, std::bind(&ZedCamera::callback_fromLL, this, _1, _2, _3));
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Advertised on service: '" << mFromLlSrv->get_service_name() << "'");
  }
}

std::string ZedCamera::getParam(
  std::string paramName,
  std::vector<std::vector<float>> & outVal)
{
  outVal.clear();

  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;

  declare_parameter(
    paramName, rclcpp::ParameterValue(std::string("[]")),
    descriptor);

  std::string out_str;

  if (!get_parameter(paramName, out_str)) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "The parameter '"
        << paramName
        << "' is not available or is not valid, using the default "
        "value: []");
  }

  if (out_str.empty()) {
    return std::string();
  }

  std::string error;
  outVal = sl_tools::parseStringMultiVector_float(out_str, error);

  if (error != "") {
    RCLCPP_WARN_STREAM(
      get_logger(), "Error parsing "
        << paramName
        << " parameter: " << error.c_str());
    RCLCPP_WARN_STREAM(
      get_logger(),
      "   " << paramName << " string was " << out_str.c_str());

    outVal.clear();
  }

  return out_str;
}


void ZedCamera::initParameters()
{
  // First: it decides what happens when one of the parameters below is invalid
  sl_tools::getParam(
    shared_from_this(), "general.exit_on_failure", mExitOnFailure,
    mExitOnFailure, " * Exit the process on failure: ");

  // DEBUG parameters
  getDebugParams();

  // TOPIC parameters
  getTopicEnableParams();

  // SIMULATION parameters
  getSimParams();

  // SVO parameters
  getSvoParams();

  // GENERAL parameters
  getGeneralParams();

  // VIDEO parameters
  if (!mSvoMode && (!mSimMode || SIM_VIDEO_SETTINGS)) {
    getVideoParams();
  }

  // DEPTH parameters
  getDepthParams();

  // POS. TRACKING and GNSS FUSION parameters
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 52
  // With ZED SDK v5.2 we can use Positional Tracking `GEN_3` even if depth is
  // disabled. The mode is only known once the parameters are read.
  getPosTrackingParams();
  if (mDepthDisabled && mPosTrackingEnabled &&
    mPosTrkMode != sl::POSITIONAL_TRACKING_MODE::GEN_3)
  {
    RCLCPP_WARN(
      get_logger(),
      "!!! Positional tracking without depth ('depth.depth_mode' set to 'NONE') requires "
      "'pos_tracking.pos_tracking_mode' set to 'GEN_3': positional tracking disabled.");
    mPosTrackingEnabled = false;
  }
  if (mPosTrackingEnabled) {
#else
  if (!mDepthDisabled) {
    // Positional Tracking parameters
    getPosTrackingParams();
  }
  if (!mDepthDisabled && mPosTrackingEnabled) {
#endif
    // GNSS Fusion parameters
    getGnssFusionParams();
  } else {
    mGnssFusionEnabled = false;
    mPosTrackingEnabled = false;
    mPublishTF = false;
    mPublishOdomPose = false;
    mPublishPoseCov = false;
    mPublishPath = false;
  }

  if (!mDepthDisabled) {
    // Region of Interest parameters
    getRoiParams();
  } else {
    mRoyPolyParam.clear();
    mAutoRoiEnabled = false;
  }

  // SENSORS parameters
  if (!sl_tools::isZED(mCamUserModel)) {
    getSensorsParams();
  }

  if (!mDepthDisabled && mPosTrackingEnabled) {
    getMappingParams();
  } else {
    mMappingEnabled = false;
  }

  // AI PARAMETERS
#if ((ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 52)
  if (!mDepthDisabled && mPosTrackingEnabled) {
#else
  if (!mDepthDisabled) {
#endif
    if (sl_tools::isObjDetAvailable(mCamUserModel)) {
      getOdParams();
      getBodyTrkParams();
    }
  } else {
    mObjDetEnabled = false;
    mBodyTrkEnabled = false;
  }

  getStreamingServerParams();

  getAdvancedParams();
}

std::string ZedCamera::parseRoiPoly(
  const std::vector<std::vector<float>> & in_poly,
  std::vector<sl::float2> & out_poly)
{
  out_poly.clear();

  std::string ss;
  ss = "[";

  size_t poly_size = in_poly.size();

  if (poly_size < 3) {
    if (poly_size != 0) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "A vector with "
          << poly_size
          << " points is not enough to create a polygon to set a Region "
          "of Interest.");
      return std::string();
    }
  } else {
    for (size_t i = 0; i < poly_size; ++i) {
      if (in_poly[i].size() != 2) {
        RCLCPP_WARN_STREAM(
          get_logger(), "The component with index '"
            << i
            << "' of the ROI vector "
            "has not the correct size.");
        out_poly.clear();
        return std::string();
      } else if (in_poly[i][0] < 0.0 || in_poly[i][1] < 0.0 ||
        in_poly[i][0] > 1.0 || in_poly[i][1] > 1.0)
      {
        RCLCPP_WARN_STREAM(
          get_logger(), "The component with index '"
            << i
            << "' of the ROI vector "
            "is not a "
            "valid normalized point: ["
            << in_poly[i][0] << ","
            << in_poly[i][1] << "].");
        out_poly.clear();
        return std::string();
      } else {
        sl::float2 pt;
        pt.x = in_poly[i][0];
        pt.y = in_poly[i][1];
        out_poly.push_back(pt);
        ss += "[";
        ss += std::to_string(pt.x);
        ss += ",";
        ss += std::to_string(pt.y);
        ss += "]";
      }

      if (i != poly_size - 1) {
        ss += ",";
      }
    }
  }
  ss += "]";

  return ss;
}

void ZedCamera::getDebugParams()
{
  rclcpp::Parameter paramVal;

  RCLCPP_INFO(get_logger(), "=== DEBUG parameters ===");

  sl_tools::getParam(
    shared_from_this(), "debug.sdk_verbose", mVerbose,
    mVerbose, " * SDK Verbose: ", false, 0, 9999);
  sl_tools::getParam(
    shared_from_this(), "debug.use_pub_timestamps",
    mUsePubTimestamps, mUsePubTimestamps,
    " * Use Pub Timestamps: ");
  sl_tools::getParam(
    shared_from_this(), "debug.sdk_verbose_log_file",
    mVerboseLogFile, mVerboseLogFile, " * SDK Verbose File: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_common", _debugCommon,
    _debugCommon, " * Debug Common: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_dyn_params",
    _debugDynParams, _debugDynParams,
    " * Debug Dynamic Parameters: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_grab", _debugGrab,
    _debugGrab, " * Debug Grab (low level): ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_sim", _debugSim,
    _debugSim, " * Debug Simulation: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_video_depth",
    _debugVideoDepth, _debugVideoDepth,
    " * Debug Video/Depth: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_camera_controls",
    _debugCamCtrl, _debugCamCtrl,
    " * Debug Control settings: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_point_cloud",
    _debugPointCloud, _debugPointCloud,
    " * Debug Point Cloud: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_tf", _debugTf, _debugTf,
    " * Debug TF: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_positional_tracking",
    _debugPosTracking, _debugPosTracking,
    " * Debug Positional Tracking: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_gnss", _debugGnss,
    _debugGnss, " * Debug GNSS: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_sensors", _debugSensors,
    _debugSensors, " * Debug sensors: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_mapping", _debugMapping,
    _debugMapping, " * Debug Mapping: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_object_detection",
    _debugObjectDet, _debugObjectDet,
    " * Debug Object Detection: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_body_tracking",
    _debugBodyTrk, _debugBodyTrk, " * Debug Body Tracking: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_streaming",
    _debugStreaming, _debugStreaming, " * Debug Streaming: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_roi", _debugRoi,
    _debugRoi, " * Debug ROI: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_nitros", _debugNitros,
    _debugNitros, " * Debug Nitros: ");
  sl_tools::getParam(
    shared_from_this(), "debug.debug_advanced", _debugAdvanced,
    _debugAdvanced, " * Debug Advanced: ");

  mDebugMode = _debugCommon || _debugDynParams || _debugGrab || _debugSim ||
    _debugVideoDepth || _debugCamCtrl || _debugPointCloud ||
    _debugTf || _debugPosTracking || _debugGnss || _debugSensors ||
    _debugMapping || _debugObjectDet || _debugBodyTrk ||
    _debugAdvanced || _debugRoi || _debugStreaming || _debugNitros;

  if (mDebugMode) {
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
    "[ROS 2] Using RMW_IMPLEMENTATION "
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

  if (!_nitrosDisabled && mUsingIPC) {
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
    mUsingIPC ? "enabled" : "disabled",
    _nitrosDisabled ? "disabled" : "enabled",
    nitrosReason);
}

void ZedCamera::getTopicEnableParams()
{
  RCLCPP_INFO(get_logger(), "=== TOPIC selection parameters ===");

  // General topics
  sl_tools::getParam(
    shared_from_this(), "general.publish_status", mPublishStatus,
    mPublishStatus, " * Publish Status: ");

  // Image topics
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
  sl_tools::getParam(
    shared_from_this(), "video.enable_24bit_output",
    m24bitMode, m24bitMode);
  if (m24bitMode) {
    RCLCPP_INFO(get_logger(), " * Image format: BGR 24-bit");
  } else {
    RCLCPP_INFO(get_logger(), " * Image format: BGRA 32-bit");
  }
#endif
  sl_tools::getParam(
    shared_from_this(), "video.publish_left_right", mPublishImgLeftRight,
    mPublishImgLeftRight, " * Publish Left/Right images: ");
  sl_tools::getParam(
    shared_from_this(), "video.publish_raw", mPublishImgRaw,
    mPublishImgRaw, " * Publish Raw images: ");
  sl_tools::getParam(
    shared_from_this(), "video.publish_gray", mPublishImgGray,
    mPublishImgGray, " * Publish Gray images: ");
  sl_tools::getParam(
    shared_from_this(), "video.publish_rgb", mPublishImgRgb,
    mPublishImgRgb, " * Publish RGB image: ");
  sl_tools::getParam(
    shared_from_this(), "video.publish_stereo", mPublishImgStereo,
    mPublishImgStereo, " * Publish Stereo image: ");

  // Region of Interest topics
  sl_tools::getParam(
    shared_from_this(), "region_of_interest.publish_roi_mask", mPublishImgRoiMask,
    mPublishImgRoiMask, " * Publish ROI Mask image: ");

  // Depth topics
  sl_tools::getParam(
    shared_from_this(), "depth.publish_depth_map", mPublishDepthMap,
    mPublishDepthMap, " * Publish Depth Map: ");
  sl_tools::getParam(
    shared_from_this(), "depth.publish_depth_image", mPublishDepthImage,
    mPublishDepthImage, " * Publish Depth Image: ");
  sl_tools::getParam(
    shared_from_this(), "depth.publish_depth_info", mPublishDepthInfo,
    mPublishDepthInfo, " * Publish Depth Info: ");
  sl_tools::getParam(
    shared_from_this(), "depth.publish_point_cloud", mPublishPointcloud,
    mPublishPointcloud, " * Publish Point Cloud: ");
  sl_tools::getParam(
    shared_from_this(), "depth.publish_depth_confidence", mPublishConfidence,
    mPublishConfidence, " * Publish Depth Confidence: ");
  sl_tools::getParam(
    shared_from_this(), "depth.publish_disparity", mPublishDisparity,
    mPublishDisparity, " * Publish Disparity: ");

  // Sensor topics
  sl_tools::getParam(
    shared_from_this(), "sensors.publish_imu", mPublishSensImu,
    mPublishSensImu, " * Publish IMU: ");
  sl_tools::getParam(
    shared_from_this(), "sensors.publish_imu_raw", mPublishSensImuRaw,
    mPublishSensImuRaw, " * Publish IMU Raw: ");
  sl_tools::getParam(
    shared_from_this(), "sensors.publish_cam_imu_transf", mPublishSensImuTransf,
    mPublishSensImuTransf, " * Publish LeftCam/IMU Transf.: ");
  sl_tools::getParam(
    shared_from_this(), "sensors.publish_mag", mPublishSensMag,
    mPublishSensMag, " * Publish Magnetometer: ");
  sl_tools::getParam(
    shared_from_this(), "sensors.publish_baro", mPublishSensBaro,
    mPublishSensBaro, " * Publish Barometer: ");
  sl_tools::getParam(
    shared_from_this(), "sensors.publish_temp", mPublishSensTemp,
    mPublishSensTemp, " * Publish Temperature: ");

  // Localization topics
  sl_tools::getParam(
    shared_from_this(), "pos_tracking.publish_odom_pose", mPublishOdomPose,
    mPublishOdomPose, " * Publish Odometry/Pose: ");
  sl_tools::getParam(
    shared_from_this(), "pos_tracking.publish_pose_cov", mPublishPoseCov,
    mPublishPoseCov, " * Publish Pose with Covariance: ");
  sl_tools::getParam(
    shared_from_this(), "pos_tracking.publish_cam_path", mPublishPath,
    mPublishPath, " * Publish Camera Path: ");

  // Mapping topics
  sl_tools::getParam(
    shared_from_this(), "mapping.publish_det_plane", mPublishDetPlane,
    mPublishDetPlane, " * Publish Detection Plane: ");
}

void ZedCamera::getSimParams()
{
  // SIMULATION active?
  sl_tools::getParam(
    shared_from_this(), "simulation.sim_enabled", mSimMode,
    mSimMode);

  if (!get_parameter("use_sim_time", mUseSimTime)) {
    RCLCPP_WARN(
      get_logger(),
      "The parameter 'use_sim_time' is not available or is not "
      "valid, using the default value.");
  }

  if (mSimMode) {
    RCLCPP_INFO(get_logger(), " === SIMULATION MODE ACTIVE ===");
    sl_tools::getParam(
      shared_from_this(), "simulation.sim_address", mSimAddr,
      mSimAddr, " * Sim. server address: ");
    sl_tools::getParam(
      shared_from_this(), "simulation.sim_port", mSimPort,
      mSimPort, " * Sim. server port: ");

    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Use Sim Time: " << (mUseSimTime ? "TRUE" : "FALSE"));
  } else if (mUseSimTime) {
    RCLCPP_WARN(
      get_logger(),
      "The parameter 'use_sim_time' is set to 'true', but simulation "
      "mode is not enabled. UNPREDICTABLE BEHAVIORS EXPECTED.");
  }
}

void ZedCamera::getGeneralParams()
{
  rclcpp::Parameter paramVal;

  mStreamMode = false;
  if (!mSvoMode) {
    RCLCPP_INFO(get_logger(), "=== LOCAL STREAMING parameters ===");
    sl_tools::getParam(
      shared_from_this(), "stream.stream_address",
      std::string(), mStreamAddr);
    if (mStreamAddr != "") {
      mStreamMode = true;
      sl_tools::getParam(
        shared_from_this(), "stream.stream_port", mStreamPort,
        mStreamPort);
      RCLCPP_INFO_STREAM(
        get_logger(), " * Local stream input: " << mStreamAddr << ":" << mStreamPort);
    } else {
      RCLCPP_INFO(get_logger(), " * Local stream input: DISABLED");
    }
  }

  RCLCPP_INFO(get_logger(), "=== GENERAL parameters ===");

  std::string camera_model = "zed2i";
  sl_tools::getParam(
    shared_from_this(), "general.camera_model", camera_model,
    camera_model);
  if (camera_model == "zed") {
    mCamUserModel = sl::MODEL::ZED;
  } else if (camera_model == "zedm") {
    mCamUserModel = sl::MODEL::ZED_M;
  } else if (camera_model == "zed2") {
    mCamUserModel = sl::MODEL::ZED2;
  } else if (camera_model == "zed2i") {
    mCamUserModel = sl::MODEL::ZED2i;
  } else if (camera_model == "zedx") {
    mCamUserModel = sl::MODEL::ZED_X;
    if (mSvoMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Playing an SVO for "
          << sl::toString(mCamUserModel)
          << " camera model.");
    } else if (mStreamMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Playing a network stream from a "
          << sl::toString(mCamUserModel)
          << " camera model.");
    } else if (mSimMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Simulating a "
          << sl::toString(mCamUserModel)
          << " camera model.");
    } else if (!IS_JETSON) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "Camera model " << sl::toString(mCamUserModel).c_str()
                        << " is available only with NVIDIA Jetson devices.");
      throw sl_tools::NodeFatalError("Invalid configuration");
    }
  } else if (camera_model == "zedxm") {
    mCamUserModel = sl::MODEL::ZED_XM;
    if (mSvoMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Playing an SVO for "
          << sl::toString(mCamUserModel)
          << " camera model.");
    } else if (mStreamMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Playing a network stream from a "
          << sl::toString(mCamUserModel)
          << " camera model.");
    } else if (mSimMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Simulating a "
          << sl::toString(mCamUserModel)
          << " camera model.");
    } else if (!IS_JETSON) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "Camera model " << sl::toString(mCamUserModel).c_str()
                        << " is available only with NVIDIA Jetson devices.");
      throw sl_tools::NodeFatalError("Invalid configuration");
    }
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  } else if (camera_model == "zedxnano") {
    mCamUserModel = sl::MODEL::ZED_X_NANO;
    if (mSvoMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Playing an SVO for "
          << sl::toString(mCamUserModel)
          << " camera model.");
    } else if (mStreamMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Playing a network stream from a "
          << sl::toString(mCamUserModel)
          << " camera model.");
    } else if (mSimMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Simulating a "
          << sl::toString(mCamUserModel)
          << " camera model.");
    } else if (!IS_JETSON) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "Camera model " << sl::toString(mCamUserModel).c_str()
                        << " is available only with NVIDIA Jetson devices.");
      throw sl_tools::NodeFatalError("Invalid configuration");
    }
#endif
  } else if (camera_model == "zedxhdr" || camera_model == "zedxhdrmini" ||
    camera_model == "zedxhdrmax")
  {
    if (camera_model == "zedxhdr") {
      mCamUserModel = sl::MODEL::ZED_X_HDR;
    } else if (camera_model == "zedxhdrmini") {
      mCamUserModel = sl::MODEL::ZED_X_HDR_MINI;
    } else {
      mCamUserModel = sl::MODEL::ZED_X_HDR_MAX;
    }
    if (mSvoMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Playing an SVO for "
          << sl::toString(mCamUserModel)
          << " camera model.");
    } else if (mStreamMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Playing a network stream from a "
          << sl::toString(mCamUserModel)
          << " camera model.");
    } else if (mSimMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Simulating a "
          << sl::toString(mCamUserModel)
          << " camera model.");
    } else if (!IS_JETSON) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "Camera model " << sl::toString(mCamUserModel).c_str()
                        << " is available only with NVIDIA Jetson devices.");
      throw sl_tools::NodeFatalError("Invalid configuration");
    }
  } else if (camera_model == "virtual") {
    mCamUserModel = sl::MODEL::VIRTUAL_ZED_X;

    if (mSvoMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Playing an SVO for "
          << sl::toString(mCamUserModel)
          << " camera model.");
    } else if (mStreamMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Playing a network stream from a "
          << sl::toString(mCamUserModel)
          << " camera model.");
    } else if (mSimMode) {
      RCLCPP_INFO_STREAM(
        get_logger(), " + Simulating a "
          << sl::toString(mCamUserModel)
          << " camera model.");
    } else if (!IS_JETSON) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "Camera model " << sl::toString(mCamUserModel).c_str()
                        << " is available only with NVIDIA Jetson devices.");
      throw sl_tools::NodeFatalError("Invalid configuration");
    }
  } else {
    RCLCPP_ERROR_STREAM(
      get_logger(),
      "Camera model not valid in parameter values: " << camera_model);
  }
  RCLCPP_INFO_STREAM(
    get_logger(), " * Camera model: " << camera_model << " - "
                                      << mCamUserModel);

  sl_tools::getParam(
    shared_from_this(), "general.camera_name", mCameraName,
    mCameraName, " * Camera name: ");

  if (!mSvoMode) {
    if (mCamUserModel == sl::MODEL::VIRTUAL_ZED_X) {
      std::string array_param = "[]";
      sl_tools::getParam(
        shared_from_this(), "general.virtual_serial_numbers",
        array_param, array_param,
        " * Virtual Camera SNs: ", false);

      std::string error;
      auto serials = sl_tools::parseStringVector_int(array_param, error);
      if (serials.size() == 2) {
        mCamVirtualSerialNumbers = serials;
      }

      array_param = "[]";
      sl_tools::getParam(
        shared_from_this(), "general.virtual_camera_ids",
        array_param, array_param,
        " * Virtual Camera IDs: ", false);

      auto ids = sl_tools::parseStringVector_int(array_param, error);
      if (ids.size() == 2) {
        mCamVirtualCameraIds = ids;
      }

      // With a live virtual stereo camera at least one of "general.virtual_camera_ids"  and "general.virtual_serial_numbers"
      // must contain two valid values.
      // In simulation the paired stereo stream comes from the simulator, so no
      // real camera identification is required.
      if (mSimMode) {
        RCLCPP_INFO(
          get_logger(),
          " * [Simulation mode] The virtual stereo pair is streamed by the "
          "simulator: no camera identification required");
      } else if (ids.size() != 2 && serials.size() != 2) {
        RCLCPP_ERROR(
          get_logger(),
          "With a Virtual Stereo Camera setup, one of 'general.virtual_serial_numbers' "
          "or 'general.virtual_camera_ids' parameters must contain two "
          "valid values (Left and Right camera identification).");
        throw sl_tools::NodeFatalError("Invalid configuration");
      }
    } else {
      sl_tools::getParam(
        shared_from_this(), "general.serial_number",
        mCamSerialNumber, mCamSerialNumber,
        " * Camera SN: ", false, 0);
      sl_tools::getParam(
        shared_from_this(), "general.camera_id", mCamId,
        mCamId, " * Camera ID: ", false, -1, 256);
    }
    sl_tools::getParam(
      shared_from_this(), "general.camera_timeout_sec",
      mCamTimeoutSec, mCamTimeoutSec,
      " * Camera timeout [sec]: ", false, 0, 9999);
    sl_tools::getParam(
      shared_from_this(), "general.camera_max_reconnect",
      mMaxReconnectTemp, mMaxReconnectTemp,
      " * Camera reconnection temptatives: ", false, 0, 9999);
    sl_tools::getParam(
      shared_from_this(), "general.grab_frame_rate",
      mCamGrabFrameRate, mCamGrabFrameRate,
      " * Camera framerate: ", false, 0, 120);
    if (mSimMode) {
      // The framerate of a simulated camera is decided by the simulator (`FPS`
      // field of the `ZED Camera Helper` Action Graph node), not by this
      // parameter. The value above is only used to size the diagnostic windows
      // and to bound the publishing rates until the real streamed rate is read
      // in `processCameraInformation()`.
      RCLCPP_INFO(
        get_logger(),
        " * [Simulation mode] The streamed framerate is defined by the "
        "simulator and will replace the value above");
    }
  } else {
    // Set it to the maximum possible frame rate to avoid problem on the next validations
    // This value will be forced to the correct SVO rate after it has been opened.
    mCamGrabFrameRate = 120;
  }
  sl_tools::getParam(
    shared_from_this(), "general.gpu_id", mGpuId, mGpuId,
    " * GPU ID: ", false, -1, 999);
  sl_tools::getParam(
    shared_from_this(), "general.async_image_retrieval",
    mAsyncImageRetrieval, mAsyncImageRetrieval,
    " * Asynchronous image retrieval: ");

  sl_tools::getParam(
    shared_from_this(), "general.buffer_backend", mBufferBackend, mBufferBackend,
    " * Buffer backend: ");
  if (mBufferBackend != "cuda" && mBufferBackend != "cpu") {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "Not valid 'general.buffer_backend' value: '" << mBufferBackend
                                                    << "'. Using 'cuda' instead.");
    mBufferBackend = "cuda";
  }

  sl_tools::getParam(
    shared_from_this(), "general.enable_image_validity_check",
    mImageValidityCheck, mImageValidityCheck,
    " * Image Validity Check: ", false, 0, 10);

  // TODO(walter) ADD SVO SAVE COMPRESSION PARAMETERS

  if (mSimMode) {
    // `InitParameters::camera_resolution` is not used for a stream input: the
    // resolution is the one configured in the simulator (`Resolution` field of
    // the `ZED Camera Helper` Action Graph node) and is read back from the
    // stream in `processCameraInformation()`.
    RCLCPP_INFO(
      get_logger(),
      " * [Simulation mode] The streamed resolution is defined by the "
      "simulator");
    mCamResol = sl::RESOLUTION::AUTO;
  } else {
    std::string resol = "AUTO";
    sl_tools::getParam(
      shared_from_this(), "general.grab_resolution", resol,
      resol);
    if (resol == "AUTO") {
      mCamResol = sl::RESOLUTION::AUTO;
    } else if (sl_tools::isZEDX(mCamUserModel)) {
      if (resol == "HD1200") {
        mCamResol = sl::RESOLUTION::HD1200;
      } else if (resol == "HD1080") {
        mCamResol = sl::RESOLUTION::HD1080;
      } else if (resol == "SVGA") {
        mCamResol = sl::RESOLUTION::SVGA;
      } else if (resol == "HD1536" && mCamUserModel == sl::MODEL::VIRTUAL_ZED_X) {
        // Virtual stereo camera made of two ZED X One HDR
        mCamResol = sl::RESOLUTION::HD1536;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
      } else if (resol == "XVGA" && mCamUserModel == sl::MODEL::VIRTUAL_ZED_X) {
        mCamResol = sl::RESOLUTION::XVGA;
      } else if (resol == "TXGA" && mCamUserModel == sl::MODEL::VIRTUAL_ZED_X) {
        mCamResol = sl::RESOLUTION::TXGA;
#endif
      } else {
        RCLCPP_WARN(
          get_logger(),
          "Not valid 'general.grab_resolution' value: '%s'. Using "
          "'AUTO' setting.",
          resol.c_str());
        mCamResol = sl::RESOLUTION::AUTO;
      }
    } else if (sl_tools::isZEDXHDR(mCamUserModel)) {
      if (resol == "HD1536") {
        mCamResol = sl::RESOLUTION::HD1536;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
      } else if (resol == "XVGA") {
        mCamResol = sl::RESOLUTION::XVGA;
      } else if (resol == "TXGA") {
        mCamResol = sl::RESOLUTION::TXGA;
#endif
      } else {
        RCLCPP_WARN(
          get_logger(),
          "Not valid 'general.grab_resolution' value: '%s'. Using "
          "'AUTO' setting.",
          resol.c_str());
        mCamResol = sl::RESOLUTION::AUTO;
      }
    } else {
      if (resol == "HD2K") {
        mCamResol = sl::RESOLUTION::HD2K;
      } else if (resol == "HD1080") {
        mCamResol = sl::RESOLUTION::HD1080;
      } else if (resol == "HD720") {
        mCamResol = sl::RESOLUTION::HD720;
      } else if (resol == "VGA") {
        mCamResol = sl::RESOLUTION::VGA;
      } else {
        RCLCPP_WARN(
          get_logger(),
          "Not valid 'general.grab_resolution' value: '%s'. Using "
          "'AUTO' setting.",
          resol.c_str());
        mCamResol = sl::RESOLUTION::AUTO;
      }
    }
    RCLCPP_INFO_STREAM(
      get_logger(), " * Camera resolution: "
        << sl::toString(mCamResol).c_str());
  }

  std::string out_resol = "NATIVE";
  sl_tools::getParam(
    shared_from_this(), "general.pub_resolution", out_resol,
    out_resol);
  if (out_resol == toString(PubRes::NATIVE)) {
    mPubResolution = PubRes::NATIVE;
  } else if (out_resol == toString(PubRes::CUSTOM)) {
    mPubResolution = PubRes::CUSTOM;
  } else {
    RCLCPP_WARN(
      get_logger(),
      "Not valid 'general.pub_resolution' value: '%s'. Using default "
      "setting instead.",
      out_resol.c_str());
    out_resol = "NATIVE -> Fix the value in YAML!";
    mPubResolution = PubRes::NATIVE;
  }
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Publishing resolution: " << out_resol.c_str());

  if (mPubResolution == PubRes::CUSTOM) {
    sl_tools::getParam(
      shared_from_this(), "general.pub_downscale_factor",
      mCustomDownscaleFactor, mCustomDownscaleFactor,
      " * Publishing downscale factor: ", false, 1.0, 5.0);
  } else {
    mCustomDownscaleFactor = 1.0;
  }

  sl_tools::getParam(
    shared_from_this(), "general.optional_opencv_calibration_file",
    mOpencvCalibFile, mOpencvCalibFile, " * OpenCV custom calibration: ");

  if (mSimMode) {
    // Self-calibration off by default in simulation: the calibration of a
    // simulated camera is known, and disabling it keeps the results reproducible
    mCameraSelfCalib = false;
    sl_tools::getParam(
      shared_from_this(), "simulation.self_calib", mCameraSelfCalib,
      mCameraSelfCalib, " * Camera self calibration [simulation]: ");
  } else {
    sl_tools::getParam(
      shared_from_this(), "general.self_calib", mCameraSelfCalib,
      mCameraSelfCalib, " * Camera self calibration: ");
  }

  sl_tools::getParam(
    shared_from_this(), "general.camera_flip", mCameraFlip,
    mCameraFlip, " * Camera flip: ");

  // Dynamic parameters

  if (mSvoMode && !mSvoRealtime) {
    RCLCPP_INFO(
      get_logger(),
      " * [SVO mode - not realtime] Publish framerate forced to SVO Playback rate");
    mVdPubRate = 0;
  } else {
    sl_tools::getParam(
      shared_from_this(), "general.pub_frame_rate", mVdPubRate,
      mVdPubRate, " * Publish framerate [Hz]:  ", true, -1.0,
      static_cast<double>(mCamGrabFrameRate));
    mVdPubRateAuto = (mVdPubRate <= 0.0);
    if (mVdPubRateAuto) {
      mVdPubRate = static_cast<double>(mCamGrabFrameRate);
    }
  }
  sl_tools::getParam(
    shared_from_this(), "general.grab_compute_capping_fps",
    mGrabComputeCappingFps, mGrabComputeCappingFps,
    " * Grab Compute Capping FPS: ", false, 0.0,
    static_cast<double>(mCamGrabFrameRate));

  sl_tools::getParam(
    shared_from_this(), "general.sync_pub_to_timestamp", mSyncPubToTs,
    mSyncPubToTs, " * Sync publishing to HW timestamp: ");
  if (mSyncPubToTs) {
    // The frames to publish are selected on their timestamp: the grab must run
    // at the camera rate, and the point cloud follows the selected frames
    if (mGrabComputeCappingFps > 0.0) {
      RCLCPP_WARN(
        get_logger(),
        "   'general.grab_compute_capping_fps' is ignored with "
        "'general.sync_pub_to_timestamp': the camera is grabbed at "
        "'general.grab_frame_rate'.");
    }
    RCLCPP_INFO(
      get_logger(),
      "   The point cloud is published at 'general.pub_frame_rate': "
      "'depth.point_cloud_freq' is not used.");
  }

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  sl_tools::getEnumParam(
    shared_from_this(), "general.sdk_timestamp_clock", "SYSTEM_CLOCK",
    sl::TIMESTAMP_CLOCK::SYSTEM_CLOCK, sl::TIMESTAMP_CLOCK::LAST,
    mSdkTimestampClock, " * SDK timestamp clock: ");

  // 'general.sdk_use_monotonic_clock' is the boolean this parameter replaces: it
  // could only select MONOTONIC_CLOCK. Still honored so that existing
  // configuration files keep working.
  bool legacy_monotonic = false;
  sl_tools::getParam(
    shared_from_this(), "general.sdk_use_monotonic_clock",
    legacy_monotonic, legacy_monotonic);
  if (legacy_monotonic) {
    if (mSdkTimestampClock == sl::TIMESTAMP_CLOCK::SYSTEM_CLOCK) {
      mSdkTimestampClock = sl::TIMESTAMP_CLOCK::MONOTONIC_CLOCK;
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
          << sl::toString(mSdkTimestampClock).c_str() << ".");
    }
  }

  mUseSdkMonotonicClock = (mSdkTimestampClock != sl::TIMESTAMP_CLOCK::SYSTEM_CLOCK);

  sl_tools::getParam(
    shared_from_this(), "general.max_system_clock_step_ms",
    mMaxSysClockStepMs, mMaxSysClockStepMs,
    " * Max system clock step [ms]: ", false, -1.0, 1000.0);
#endif

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
  // Only 'IMAGE' and 'IMAGE_CENTER_OF_EXPOSURE' are valid here: 'CURRENT' is not a
  // frame reference, so `sl_tools::getEnumParam` cannot be used on the full enum.
  std::string ts_ref_str = "IMAGE";
  sl_tools::getParam(
    shared_from_this(), "general.timestamp_reference", ts_ref_str, ts_ref_str);
  if (sl_tools::toUpper(ts_ref_str) == "IMAGE_CENTER_OF_EXPOSURE") {
    mTsReference = sl::TIME_REFERENCE::IMAGE_CENTER_OF_EXPOSURE;
  } else {
    if (sl_tools::toUpper(ts_ref_str) != "IMAGE") {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "The value of the parameter 'general.timestamp_reference' is not valid: '"
          << ts_ref_str << "'. Valid values are 'IMAGE' and 'IMAGE_CENTER_OF_EXPOSURE'. "
          "Using the default value.");
    }
    mTsReference = sl::TIME_REFERENCE::IMAGE;
  }
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Timestamp reference: " << sl::toString(mTsReference).c_str());
#endif
}

void ZedCamera::getSvoParams()
{
  rclcpp::Parameter paramVal;

  RCLCPP_INFO(get_logger(), "=== SVO RECORDING parameters ===");

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  std::string enc_preset = "DEFAULT";
  sl_tools::getParam(
    shared_from_this(), "svo.svo_encoding_preset", enc_preset,
    enc_preset, " * SVO Encoding preset: ");
  if (enc_preset == "ULTRAFAST") {
    mSvoRecEncodingPreset = sl::SVO_ENCODING_PRESET::ULTRAFAST;
  } else if (enc_preset == "FAST") {
    mSvoRecEncodingPreset = sl::SVO_ENCODING_PRESET::FAST;
  } else if (enc_preset == "MEDIUM") {
    mSvoRecEncodingPreset = sl::SVO_ENCODING_PRESET::MEDIUM;
  } else if (enc_preset == "SLOW") {
    mSvoRecEncodingPreset = sl::SVO_ENCODING_PRESET::SLOW;
  } else {
    if (enc_preset != "DEFAULT") {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "Invalid 'svo.svo_encoding_preset' value: '"
          << enc_preset
          << "'. Valid values: DEFAULT, ULTRAFAST, FAST, MEDIUM, SLOW. Using 'DEFAULT'.");
    }
    mSvoRecEncodingPreset = sl::SVO_ENCODING_PRESET::DEFAULT;
  }

  // Read without logging: the value is a secret. Only its presence is reported.
  sl_tools::getParam(
    shared_from_this(), "svo.encryption_key", std::string(),
    mSvoRecEncryptionKey);
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * SVO Recording encryption: " <<
      (mSvoRecEncryptionKey.empty() ? "DISABLED" : "ENABLED"));
#endif

  RCLCPP_INFO(get_logger(), "=== SVO INPUT parameters ===");

  sl_tools::getParam(
    shared_from_this(), "svo.svo_path", std::string(),
    mSvoFilepath);
  if (mSvoFilepath.compare("live") == 0) {
    mSvoFilepath = "";
  }

  if (mSvoFilepath == "") {
    mSvoMode = false;
    RCLCPP_INFO_STREAM(get_logger(), " * SVO input: DISABLED");
  } else {
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * SVO: '" << mSvoFilepath.c_str() << "'");
    mSvoMode = true;
    sl_tools::getParam(
      shared_from_this(), "svo.use_svo_timestamps",
      mUseSvoTimestamp, mUseSvoTimestamp,
      " * Use SVO timestamp: ");
    if (mUseSvoTimestamp) {
      sl_tools::getParam(
        shared_from_this(), "svo.publish_svo_clock",
        mPublishSvoClock, mPublishSvoClock,
        " * Publish SVO timestamp: ");
    }

    sl_tools::getParam(shared_from_this(), "svo.svo_loop", mSvoLoop, mSvoLoop);
    if (mUseSvoTimestamp) {
      if (mSvoLoop) {
        RCLCPP_WARN(
          get_logger(),
          "SVO Loop is not supported when using SVO timestamps. Loop "
          "playback disabled.");
        mSvoLoop = false;
      }
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * SVO Loop: " << (mSvoLoop ? "TRUE" : "FALSE"));
    }
    sl_tools::getParam(
      shared_from_this(), "svo.svo_realtime", mSvoRealtime,
      mSvoRealtime, " * SVO Realtime: ");

    sl_tools::getParam(
      shared_from_this(), "svo.play_from_frame",
      mSvoFrameStart, mSvoFrameStart,
      " * SVO start frame: ", false, 0);

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
    sl_tools::getParam(
      shared_from_this(), "svo.decryption_key", std::string(),
      mSvoDecryptionKey);
#endif

    if (!mSvoRealtime) {
      sl_tools::getParam(
        shared_from_this(), "svo.replay_rate", mSvoRate,
        mSvoRate, " * SVO replay rate: ", true, 0.1, 5.0);
    }
  }
}

void ZedCamera::getRoiParams()
{
  rclcpp::Parameter paramVal;

  rcl_interfaces::msg::ParameterDescriptor read_only_descriptor;
  read_only_descriptor.read_only = true;

  RCLCPP_INFO(get_logger(), "=== REGION OF INTEREST parameters ===");

  sl_tools::getParam(
    shared_from_this(), "region_of_interest.automatic_roi",
    mAutoRoiEnabled, mAutoRoiEnabled,
    " * Automatic ROI generation: ");

  if (mAutoRoiEnabled) {
    if (mPosTrkMode == sl::POSITIONAL_TRACKING_MODE::GEN_1) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "Automatic ROI generation with '"
          << sl::toString(mPosTrkMode)
          << "' is not recommended. Please set the parameter "
          "'pos_tracking.pos_tracking_mode' to 'GEN_3' for "
          "improved results.");
    }

    sl_tools::getParam(
      shared_from_this(), "region_of_interest.depth_far_threshold_meters",
      mRoiDepthFarThresh, mRoiDepthFarThresh, " * Depth far threshold [m]: ");
    sl_tools::getParam(
      shared_from_this(),
      "region_of_interest.image_height_ratio_cutoff",
      mRoiImgHeightRationCutOff, mRoiImgHeightRationCutOff,
      " * Image Height Ratio Cut Off: ");
  } else {
    std::string parsed_str =
      this->getParam("region_of_interest.manual_polygon", mRoyPolyParam);
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Manual ROI polygon: " << parsed_str.c_str());
  }

  if (mRoyPolyParam.size() > 0 || mAutoRoiEnabled) {
    mRoiModules.clear();
    bool apply = true;

    sl_tools::getParam(
      shared_from_this(), "region_of_interest.apply_to_depth",
      apply, apply, " * Apply to depth: ");
    if (apply) {
      mRoiModules.insert(sl::MODULE::DEPTH);
    }

    apply = true;
    sl_tools::getParam(
      shared_from_this(),
      "region_of_interest.apply_to_positional_tracking", apply,
      apply, " * Apply to positional tracking: ");
    if (apply) {
      mRoiModules.insert(sl::MODULE::POSITIONAL_TRACKING);
    }

    apply = true;
    sl_tools::getParam(
      shared_from_this(),
      "region_of_interest.apply_to_object_detection", apply,
      apply, " * Apply to object detection: ");
    if (apply) {
      mRoiModules.insert(sl::MODULE::OBJECT_DETECTION);
    }

    apply = true;
    sl_tools::getParam(
      shared_from_this(),
      "region_of_interest.apply_to_body_tracking", apply,
      apply, " * Apply to body tracking: ");
    if (apply) {
      mRoiModules.insert(sl::MODULE::BODY_TRACKING);
    }

    apply = true;
    sl_tools::getParam(
      shared_from_this(),
      "region_of_interest.apply_to_spatial_mapping", apply,
      apply, " * Apply to spatial mapping: ");
    if (apply) {
      mRoiModules.insert(sl::MODULE::SPATIAL_MAPPING);
    }
  }
}

void ZedCamera::getSensorsParams()
{
  rclcpp::Parameter paramVal;

  rcl_interfaces::msg::ParameterDescriptor read_only_descriptor;
  read_only_descriptor.read_only = true;

  RCLCPP_INFO(get_logger(), "=== SENSORS STACK parameters ===");
  if (sl_tools::isZED(mCamUserModel)) {
    RCLCPP_WARN(
      get_logger(),
      "!!! SENSORS parameters are not used with ZED !!!");
    return;
  }

  sl_tools::getParam(
    shared_from_this(), "sensors.publish_imu_tf",
    mPublishImuTF, mPublishImuTF,
    " * Broadcast IMU TF [not for ZED]: ");

  sl_tools::getParam(
    shared_from_this(), "sensors.sensors_image_sync",
    mSensCameraSync, mSensCameraSync,
    " * Sensors Camera Sync: ");

  sl_tools::getParam(
    shared_from_this(), "sensors.sensors_pub_rate",
    mSensPubRate, mSensPubRate, " * Sensors publishing rate [Hz]: ", true, 1.0, 400.0);

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
  // IMU configuration, ZED X family only (ZED X driver >= 1.5.0).
  // The nodes need the IMU: a newer SDK value that disables it (`OFF`) is
  // reported as not valid and replaced by the default
  const auto kImuSamplingRateEnd = static_cast<sl::IMU_SAMPLING_RATE>(
    static_cast<int>(sl::IMU_SAMPLING_RATE::HZ_400) + 1);
  sl_tools::getEnumParam(
    shared_from_this(), "sensors.imu_sampling_rate", "DEFAULT",
    sl::IMU_SAMPLING_RATE::DEFAULT, kImuSamplingRateEnd,
    mImuSamplingRate, " * IMU sampling rate: ");
  sl_tools::getEnumParam(
    shared_from_this(), "sensors.imu_accelerometer_range", "DEFAULT",
    sl::ACCELEROMETER_RANGE::DEFAULT, sl::ACCELEROMETER_RANGE::LAST,
    mImuAccelRange, " * IMU accelerometer range: ");
  sl_tools::getEnumParam(
    shared_from_this(), "sensors.imu_gyroscope_range", "DEFAULT",
    sl::GYROSCOPE_RANGE::DEFAULT, sl::GYROSCOPE_RANGE::LAST,
    mImuGyroRange, " * IMU gyroscope range: ");
#endif
}

void ZedCamera::getMappingParams()
{
  rclcpp::Parameter paramVal;

  rcl_interfaces::msg::ParameterDescriptor read_only_descriptor;
  read_only_descriptor.read_only = true;

  RCLCPP_INFO(get_logger(), "=== Spatial Mapping parameters ===");

  sl_tools::getParam(
    shared_from_this(), "mapping.mapping_enabled",
    mMappingEnabled, mMappingEnabled,
    " * Spatial Mapping Enabled: ");

  sl_tools::getParam(
    shared_from_this(), "mapping.resolution", mMappingRes,
    mMappingRes, " * Spatial Mapping resolution [m]: ");
  sl_tools::getParam(
    shared_from_this(), "mapping.max_mapping_range",
    mMappingRangeMax, mMappingRangeMax);
  if (mMappingRangeMax == -1.0f) {
    RCLCPP_INFO(get_logger(), " * 3D Max Mapping range: AUTO");
  } else {
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * 3D Max Mapping range [m]: " << mMappingRangeMax);
  }
  sl_tools::getParam(
    shared_from_this(), "mapping.fused_pointcloud_freq",
    mFusedPcPubRate, mFusedPcPubRate,
    " * Map publishing rate [Hz]: ", true, -1.0, 30.0);
  if (mFusedPcPubRate <= 0.0) {
    mFusedPcPubRate = mPcPubRate;
  }

  mClickedPtTopic = "/clicked_point";
  sl_tools::getParam(
    shared_from_this(), "mapping.clicked_point_topic",
    mClickedPtTopic, mClickedPtTopic,
    " * Clicked point topic: ");

  sl_tools::getParam(
    shared_from_this(), "mapping.pd_max_distance_threshold",
    mPdMaxDistanceThreshold, mPdMaxDistanceThreshold,
    " * Plane Det. Max Dist. Thresh.: ", false, 0.0, 100.0);
  sl_tools::getParam(
    shared_from_this(),
    "mapping.pd_normal_similarity_threshold",
    mPdNormalSimilarityThreshold, mPdNormalSimilarityThreshold,
    " * Plane Det. Normals Sim. Thresh.: ", false, -180.0, 180.0);
}

void ZedCamera::getPosTrackingParams()
{
  rclcpp::Parameter paramVal;
  std::string paramName;

  rcl_interfaces::msg::ParameterDescriptor read_only_descriptor;
  read_only_descriptor.read_only = true;

  RCLCPP_INFO(get_logger(), "=== POSITIONAL TRACKING parameters ===");

  mBaseFrameId = mCameraName;
  mBaseFrameId += "_camera_link";

  sl_tools::getParam(
    shared_from_this(), "pos_tracking.map_frame", mMapFrameId,
    mMapFrameId, " * Map frame id: ");
  sl_tools::getParam(
    shared_from_this(), "pos_tracking.odometry_frame",
    mOdomFrameId, mOdomFrameId, " * Odometry frame id: ");

  sl_tools::getParam(
    shared_from_this(), "pos_tracking.pos_tracking_enabled",
    mPosTrackingEnabled, mPosTrackingEnabled,
    " * Positional tracking enabled: ");

  if (mPosTrackingEnabled) {
    std::string pos_trk_mode_str = "AUTO";
    sl_tools::getParam(
      shared_from_this(), "pos_tracking.pos_tracking_mode",
      pos_trk_mode_str, pos_trk_mode_str);
    bool matched = false;
    bool auto_pt = false;
    if (sl_tools::toUpper(pos_trk_mode_str) == "AUTO") {
      // Use the SDK's own constructed default, except for 5.2.0 where
      // it defaults to GEN_3 which has known issues: force GEN_1 instead
#if (ZED_SDK_MAJOR_VERSION == 5 && ZED_SDK_MINOR_VERSION == 2 && \
      ZED_SDK_PATCH_VERSION == 0)
      mPosTrkMode = sl::POSITIONAL_TRACKING_MODE::GEN_1;
#else
      sl::PositionalTrackingParameters defaultPtParams;
      mPosTrkMode = defaultPtParams.mode;
#endif
      matched = true;
      auto_pt = true;
    } else {
      matched = sl_tools::matchSdkEnum(
        pos_trk_mode_str, sl::POSITIONAL_TRACKING_MODE::GEN_1,
        sl::POSITIONAL_TRACKING_MODE::LAST, mPosTrkMode);
    }
    if (!matched) {
#if (ZED_SDK_MAJOR_VERSION == 5 && ZED_SDK_MINOR_VERSION == 2 && \
      ZED_SDK_PATCH_VERSION == 0)
      mPosTrkMode = sl::POSITIONAL_TRACKING_MODE::GEN_1;
#else
      sl::PositionalTrackingParameters defaultPtParams;
      mPosTrkMode = defaultPtParams.mode;
#endif
      RCLCPP_WARN_STREAM(
        get_logger(),
        "The value of the parameter 'pos_tracking.pos_tracking_mode' is not valid: '"
          << pos_trk_mode_str << "'. Using the default value.");
    }
    RCLCPP_INFO_STREAM(
      get_logger(), " * Positional tracking mode" << (auto_pt ? " [AUTO]: " : ": ") << sl::toString(
        mPosTrkMode).c_str());

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
    sl_tools::getEnumParam(
      shared_from_this(), "pos_tracking.compute_preference", "AUTO",
      sl::COMPUTE_PREFERENCE::AUTO,
      sl::COMPUTE_PREFERENCE::LAST, mPosTrkComputePref,
      " * Positional tracking compute preference: ");
    if (mPosTrkComputePref != sl::COMPUTE_PREFERENCE::AUTO &&
      mPosTrkMode == sl::POSITIONAL_TRACKING_MODE::GEN_1)
    {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "'pos_tracking.compute_preference' is set to '"
          << sl::toString(mPosTrkComputePref).c_str()
          << "', but 'GEN_1' computes depth and so uses the GPU whatever the setting. "
          "Use 'GEN_3' for the preference to have an effect.");
    }
#endif

    sl_tools::getParam(
      shared_from_this(), "pos_tracking.publish_tf", mPublishTF,
      mPublishTF, " * Broadcast Odometry TF: ");
    if (mPublishTF) {
      sl_tools::getParam(
        shared_from_this(), "pos_tracking.publish_map_tf",
        mPublishMapTF, mPublishMapTF, " * Broadcast Pose TF: ");
    } else {
      mPublishMapTF = false;
    }

    sl_tools::getParam(
      shared_from_this(), "pos_tracking.depth_min_range",
      mPosTrackDepthMinRange, mPosTrackDepthMinRange,
      " * Depth minimum range: ", false, 0.0f, 40.0f);
    sl_tools::getParam(
      shared_from_this(), "pos_tracking.transform_time_offset",
      mTfOffset, mTfOffset, " * TF timestamp offset: ", true,
      -10.0, 10.0);
    sl_tools::getParam(
      shared_from_this(), "pos_tracking.path_pub_rate",
      mPathPubRate, mPathPubRate,
      " * Path publishing rate: ", true, -1.0, 120.0);
    if (mPathPubRate <= 0.0) {
      mPathPubRate = static_cast<double>(mCamGrabFrameRate);
    }
    sl_tools::getParam(
      shared_from_this(), "pos_tracking.path_max_count",
      mPathMaxCount, mPathMaxCount, " * Path history lenght: ", false, -1, 10000);

    paramName = "pos_tracking.initial_base_pose";
    try {
      declare_parameter(
        paramName, rclcpp::ParameterValue(mInitialBasePose),
        read_only_descriptor);
    }
#ifndef FOUND_FOXY
    catch (const rclcpp::exceptions::InvalidParameterTypeException &) {
      // A wrong type would abort the node and its container: an integer array
      // (`[0, 0, 0, 0, 0, 0]`) is converted, any other type uses the default value
      std::vector<double> value(6, 0.0);
      const auto & overrides =
        get_node_parameters_interface()->get_parameter_overrides();
      auto it = overrides.find(paramName);
      if (it != overrides.end() &&
        it->second.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY)
      {
        const auto int_val = it->second.get<std::vector<int64_t>>();
        value.assign(int_val.begin(), int_val.end());
        RCLCPP_WARN_STREAM(
          get_logger(),
          "The parameter '" << paramName <<
            "' has the wrong type (decimal numbers are expected): converting the integers");
      } else {
        RCLCPP_WARN_STREAM(
          get_logger(),
          "The parameter '" << paramName <<
            "' has the wrong type: using the default value [0,0,0,0,0,0]");
      }
      declare_parameter(paramName, rclcpp::ParameterValue(value), read_only_descriptor, true);
    }
#endif
    if (!get_parameter(paramName, mInitialBasePose)) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "The parameter '"
          << paramName
          << "' is not available or is not valid, using the default value");
      mInitialBasePose = std::vector<double>(6, 0.0);
    }
    if (mInitialBasePose.size() < 6) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "The parameter '"
          << paramName
          << "' must be a vector of 6 values of double type");
      mInitialBasePose = std::vector<double>(6, 0.0);
    }
    RCLCPP_INFO(
      get_logger(), " * Initial pose: [%g,%g,%g,%g,%g,%g,]",
      mInitialBasePose[0], mInitialBasePose[1], mInitialBasePose[2],
      mInitialBasePose[3], mInitialBasePose[4], mInitialBasePose[5]);

    // Area Memory is forced off by `getGnssFusionParams()` when GNSS fusion is enabled
    sl_tools::getParam(
      shared_from_this(), "pos_tracking.area_memory",
      mAreaMemory, mAreaMemory, " * Area Memory: ");
    sl_tools::getParam(
      shared_from_this(), "pos_tracking.area_file_path",
      mAreaMemoryFilePath, mAreaMemoryFilePath,
      " * Area Memory File: ");
    sl_tools::getParam(
      shared_from_this(), "pos_tracking.enable_localization_only",
      mLocalizationOnly, mLocalizationOnly,
      " * Enable Localization Only: ");
    sl_tools::getParam(
      shared_from_this(), "pos_tracking.save_area_memory_on_closing",
      mSaveAreaMemoryOnClosing, mSaveAreaMemoryOnClosing,
      " * Save Area Memory on closing: ");

    // An area file is only used with area memory: with ZED SDK >= 5.6 and GEN_3,
    // `enablePositionalTracking()` fails with INVALID_AREA_FILE if one is given
    // without it, while older versions ignored it.
    if (!mAreaMemory && !mAreaMemoryFilePath.empty()) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "  * 'pos_tracking.area_file_path' is ignored because 'pos_tracking.area_memory' is "
        "false: no Area Memory file will be loaded or saved.");
      mAreaMemoryFilePath.clear();
      mSaveAreaMemoryOnClosing = false;
    }

    if (mAreaMemoryFilePath.empty()) {
      if (mSaveAreaMemoryOnClosing) {
        RCLCPP_WARN(
          get_logger(),
          "  * The parameter 'pos_tracking.area_file_path' is empty, "
          "no Area Memory File will be saved on closing.");
        mSaveAreaMemoryOnClosing = false;
      }
    } else {
      mAreaMemoryFilePath = sl_tools::getFullFilePath(mAreaMemoryFilePath);
      mAreaFileExists = std::filesystem::exists(mAreaMemoryFilePath);

      if (mAreaFileExists) {
        RCLCPP_INFO_STREAM(
          get_logger(),
          "  * Using the existing Area Memory file '" << mAreaMemoryFilePath << "'");
        if (mSaveAreaMemoryOnClosing) {
          RCLCPP_INFO(
            get_logger(),
            "  * The Area Memory file will be updated on node closing or by manually calling the `save_area_memory` service with empty parameter.");
        }
      } else {
        RCLCPP_INFO_STREAM(
          get_logger(),
          "  * The Area Memory file '" << mAreaMemoryFilePath << "' does not exist.");
        if (mSaveAreaMemoryOnClosing) {
          RCLCPP_INFO(
            get_logger(),
            "  * The Area Memory file will be created on node closing or by manually calling the `save_area_memory` service with empty parameter.");
        }
      }
    }

    sl_tools::getParam(
      shared_from_this(), "pos_tracking.set_as_static",
      mSetAsStatic, mSetAsStatic, " * Camera is static: ");

    sl_tools::getParam(
      shared_from_this(), "pos_tracking.set_gravity_as_origin",
      mSetGravityAsOrigin, mSetGravityAsOrigin,
      " * Gravity as origin: ");
    sl_tools::getParam(
      shared_from_this(), "pos_tracking.imu_fusion", mImuFusion,
      mImuFusion, " * IMU Fusion: ");

    sl_tools::getParam(
      shared_from_this(), "pos_tracking.floor_alignment",
      mFloorAlignment, mFloorAlignment, " * Floor Alignment: ");

    sl_tools::getParam(
      shared_from_this(),
      "pos_tracking.reset_odom_with_loop_closure",
      mResetOdomWhenLoopClosure, mResetOdomWhenLoopClosure,
      " * Reset Odometry with Loop Closure: ");

    sl_tools::getParam(
      shared_from_this(),
      "pos_tracking.publish_3d_landmarks",
      mPublish3DLandmarks, mPublish3DLandmarks,
      " * Publish 3D Landmarks: ");

    sl_tools::getParam(
      shared_from_this(),
      "pos_tracking.publish_lm_skip_frame",
      mPublishLandmarkSkipFrame, mPublishLandmarkSkipFrame,
      " * Publish Landmark Skip Frame: ");

    sl_tools::getParam(
      shared_from_this(), "pos_tracking.two_d_mode", mTwoDMode,
      mTwoDMode, " * 2D mode: ");

    if (mTwoDMode) {
      sl_tools::getParam(
        shared_from_this(), "pos_tracking.fixed_z_value",
        mFixedZValue, mFixedZValue, " * Fixed Z value: ");
    }
    sl_tools::getParam(
      shared_from_this(),
      "pos_tracking.reset_pose_with_svo_loop",
      mResetPoseWithSvoLoop, mResetPoseWithSvoLoop,
      " * Reset pose with SVO loop: ");

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
    getMotionPriorParams();
#endif
  } else {
    mPublishTF = false;
    mPublishOdomPose = false;
    mPublishPoseCov = false;
    mPublishPath = false;
  }
}

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
void ZedCamera::getMotionPriorParams()
{
  sl_tools::getParam(
    shared_from_this(), "pos_tracking.motion_prior.enabled",
    mMotionPriorEnabled, mMotionPriorEnabled, " * Motion prior enabled: ");
  if (!mMotionPriorEnabled) {
    return;
  }

  if (mPosTrkMode != sl::POSITIONAL_TRACKING_MODE::GEN_3) {
    RCLCPP_WARN(
      get_logger(),
      "  * The motion prior requires 'pos_tracking.pos_tracking_mode' set to 'GEN_3': disabled.");
    mMotionPriorEnabled = false;
    return;
  }
  if (mSvoMode || mSimMode) {
    RCLCPP_WARN(
      get_logger(),
      "  * The motion prior is only available with a live camera: disabled. An SVO recorded "
      "with a motion prior replays it by itself.");
    mMotionPriorEnabled = false;
    return;
  }

  sl_tools::getParam(
    shared_from_this(), "pos_tracking.motion_prior.topic",
    mMotionPriorTopic, mMotionPriorTopic, " * Motion prior topic: ");

  std::string axes_str = "['TX','TY','RZ']";
  sl_tools::getParam(
    shared_from_this(), "pos_tracking.motion_prior.measured_axes",
    axes_str, axes_str);
  // Accept "['TX','TY','RZ']", "[TX, TY, RZ]" or "TX,TY,RZ"
  sl::POSE_AXIS axes = sl::POSE_AXIS::NONE;
  std::string token;
  bool axes_ok = true;
  for (char ch : axes_str + ",") {
    if (std::isalpha(static_cast<unsigned char>(ch))) {
      token += static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    } else if (!token.empty()) {
      static const std::map<std::string, sl::POSE_AXIS> names = {
        {"TX", sl::POSE_AXIS::TX}, {"TY", sl::POSE_AXIS::TY}, {"TZ", sl::POSE_AXIS::TZ},
        {"RX", sl::POSE_AXIS::RX}, {"RY", sl::POSE_AXIS::RY}, {"RZ", sl::POSE_AXIS::RZ}};
      auto it = names.find(token);
      if (it == names.end()) {
        axes_ok = false;
      } else {
        axes |= it->second;
      }
      token.clear();
    }
  }
  if (!axes_ok || axes == sl::POSE_AXIS::NONE) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "  * 'pos_tracking.motion_prior.measured_axes' is not valid: '" << axes_str
                                                                      << "'. Using \"['TX','TY','RZ']\".");
  } else {
    mMotionPriorAxes = axes;
  }
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Motion prior measured axes: " << sl::toString(mMotionPriorAxes).c_str());

  sl_tools::getParam(
    shared_from_this(), "pos_tracking.motion_prior.rejection_threshold",
    mMotionPriorRejThresh, mMotionPriorRejThresh,
    " * Motion prior rejection threshold: ", false, 0.01, 1000.0);
  sl_tools::getParam(
    shared_from_this(), "pos_tracking.motion_prior.translation_std_per_m",
    mMotionPriorTransStdPerM, mMotionPriorTransStdPerM,
    " * Motion prior translation std. dev. [m/m]: ", false, 0.0001, 10.0);
  sl_tools::getParam(
    shared_from_this(), "pos_tracking.motion_prior.rotation_std_per_rad",
    mMotionPriorRotStdPerRad, mMotionPriorRotStdPerRad,
    " * Motion prior rotation std. dev. [rad/rad]: ", false, 0.0001, 10.0);
}

#endif
void ZedCamera::getGnssFusionParams()
{
  rclcpp::Parameter paramVal;

  rcl_interfaces::msg::ParameterDescriptor read_only_descriptor;
  read_only_descriptor.read_only = true;

  RCLCPP_INFO(get_logger(), "=== GNSS FUSION parameters ===");
  if (sl_tools::isZED(mCamUserModel)) {
    RCLCPP_WARN(
      get_logger(),
      "!!! GNSS FUSION module cannot be enabled with ZED!!!");
    return;
  }

  sl_tools::getParam(
    shared_from_this(), "gnss_fusion.gnss_fusion_enabled",
    mGnssFusionEnabled, mGnssFusionEnabled,
    " * GNSS fusion enabled: ");

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 56
  // Before ZED SDK 5.6 the camera cannot send its data to the Fusion module
  // without depth
  if (mGnssFusionEnabled && mDepthDisabled) {
    RCLCPP_WARN(
      get_logger(),
      "!!! GNSS fusion requires a depth mode other than 'NONE' with this ZED SDK "
      "version (ZED SDK >= 5.6 removes this limit): GNSS fusion disabled.");
    mGnssFusionEnabled = false;
  }
#endif

  if (mGnssFusionEnabled) {
    mGnssFrameId = mCameraName + "_gnss_link";

    // Loop closure (Area Memory) cannot be combined with GNSS fusion. The
    // positional tracking parameters are read first, so it is disabled here.
    if (mAreaMemory) {
      mAreaMemory = false;
      mAreaMemoryFilePath.clear();
      mSaveAreaMemoryOnClosing = false;
      RCLCPP_INFO(
        get_logger(),
        " * Area Memory: FALSE - Forced by GNSS fusion, which cannot be combined with loop "
        "closure");
    }

    sl_tools::getParam(
      shared_from_this(), "gnss_fusion.gnss_fix_topic",
      mGnssTopic, mGnssTopic, " * GNSS topic name: ");
    sl_tools::getParam(
      shared_from_this(),
      "gnss_fusion.enable_reinitialization",
      mGnssEnableReinitialization, mGnssEnableReinitialization,
      " * GNSS Reinitialization: ");
    sl_tools::getParam(
      shared_from_this(), "gnss_fusion.enable_rolling_calibration",
      mGnssEnableRollingCalibration, mGnssEnableRollingCalibration,
      " * GNSS Rolling Calibration: ");
    sl_tools::getParam(
      shared_from_this(),
      "gnss_fusion.enable_translation_uncertainty_target",
      mGnssEnableTranslationUncertaintyTarget,
      mGnssEnableTranslationUncertaintyTarget,
      " * GNSS Transl. Uncert. Target: ");
    sl_tools::getParam(
      shared_from_this(),
      "gnss_fusion.gnss_vio_reinit_threshold",
      mGnssVioReinitThreshold, mGnssVioReinitThreshold,
      " * GNSS VIO Reinit. Thresh.: ", false, 0.0);
    sl_tools::getParam(
      shared_from_this(), "gnss_fusion.target_translation_uncertainty",
      mGnssTargetTranslationUncertainty, mGnssTargetTranslationUncertainty,
      " * GNSS Target Transl. Uncert.: ", false, 0.0);
    sl_tools::getParam(
      shared_from_this(), "gnss_fusion.target_yaw_uncertainty",
      mGnssTargetYawUncertainty, mGnssTargetYawUncertainty,
      " * GNSS Target Yaw Uncert.: ", false, 0.0);
    sl_tools::getParam(
      shared_from_this(), "gnss_fusion.gnss_zero_altitude",
      mGnssZeroAltitude, mGnssZeroAltitude,
      " * GNSS Zero Altitude: ");

    sl_tools::getParam(
      shared_from_this(), "gnss_fusion.h_covariance_mul",
      mGnssHcovMul, mGnssHcovMul,
      " * Horiz. Covariance mult.: ", false, 0.0);
    sl_tools::getParam(
      shared_from_this(), "gnss_fusion.v_covariance_mul",
      mGnssVcovMul, mGnssVcovMul,
      " * Vert. Covariance mult.: ", false, 0.0);

    sl_tools::getParam(
      shared_from_this(), "gnss_fusion.publish_utm_tf",
      mPublishUtmTf, mPublishUtmTf, " * Publish UTM TF: ");

    sl_tools::getParam(
      shared_from_this(),
      "gnss_fusion.broadcast_utm_transform_as_parent_frame",
      mUtmAsParent, mUtmAsParent,
      " * Publish UTM TF as parent of 'map': ");
  }
}

void ZedCamera::getStreamingServerParams()
{
  rclcpp::Parameter paramVal;

  rcl_interfaces::msg::ParameterDescriptor read_only_descriptor;
  read_only_descriptor.read_only = true;

  RCLCPP_INFO(get_logger(), "=== STREAMING SERVER parameters ===");

  bool stream_server = false;
  sl_tools::getParam(
    shared_from_this(), "stream_server.stream_enabled",
    stream_server, stream_server,
    " * Streaming Server enabled: ");
  mStreamingServerRequired = stream_server;

  std::string codec = "H264";
  sl_tools::getParam(shared_from_this(), "stream_server.codec", codec, codec);
  if (codec == "H264") {
    mStreamingServerCodec = sl::STREAMING_CODEC::H264;
    RCLCPP_INFO(get_logger(), " * Stream codec: H264");
  } else if (codec == "H265") {
    mStreamingServerCodec = sl::STREAMING_CODEC::H265;
    RCLCPP_INFO(get_logger(), " * Stream codec: H265");
  } else {
    mStreamingServerCodec = sl::STREAMING_CODEC::H264;
    RCLCPP_WARN_STREAM(
      get_logger(),
      "Invalid value for the parameter 'stream_server.codec': " << codec <<
        ". Using the default value.");
    RCLCPP_INFO(get_logger(), " * Stream codec: H264");
  }

  sl_tools::getParam(
    shared_from_this(), "stream_server.port",
    mStreamingServerPort, mStreamingServerPort,
    " * Stream port: ", false, 0, 65535);

  sl_tools::getParam(
    shared_from_this(), "stream_server.bitrate",
    mStreamingServerBitrate, mStreamingServerBitrate, " * Stream bitrate: ", false, 1000, 60000);

  sl_tools::getParam(
    shared_from_this(), "stream_server.gop_size",
    mStreamingServerGopSize, mStreamingServerGopSize, " * Stream GOP size: ", false, -1, 256);

  sl_tools::getParam(
    shared_from_this(), "stream_server.chunk_size",
    mStreamingServerChunckSize, mStreamingServerChunckSize, " * Stream Chunk size: ", false, 1024,
    65000);

  sl_tools::getParam(
    shared_from_this(), "stream_server.adaptative_bitrate",
    mStreamingServerAdaptiveBitrate,
    mStreamingServerAdaptiveBitrate, " * Adaptive bitrate: ");

  sl_tools::getParam(
    shared_from_this(), "stream_server.target_framerate",
    mStreamingServerTargetFramerate,
    mStreamingServerTargetFramerate, " * Target frame rate:", false, 0, 120);
}

void ZedCamera::getAdvancedParams()
{
  rclcpp::Parameter paramVal;

  rcl_interfaces::msg::ParameterDescriptor read_only_descriptor;
  read_only_descriptor.read_only = true;

  RCLCPP_INFO(get_logger(), "=== ADVANCED parameters ===");

  sl_tools::getParam(
    shared_from_this(), "advanced.change_thread_priority",
    mChangeThreadSched, mChangeThreadSched,
    " * Change thread priority: ");

  if (mChangeThreadSched) {
    mThreadSchedPolicy = "SCHED_OTHER";
    sl_tools::getParam(
      shared_from_this(), "advanced.thread_sched_policy",
      mThreadSchedPolicy, mThreadSchedPolicy,
      " * Thread sched. policy: ");

    if (mThreadSchedPolicy == "SCHED_FIFO" || mThreadSchedPolicy == "SCHED_RR") {
      if (!sl_tools::checkRoot()) {
        RCLCPP_WARN_STREAM(
          get_logger(),
          "'sudo' permissions required to set "
            << mThreadSchedPolicy
            << " thread scheduling policy. Using Linux "
            "default [SCHED_OTHER]");
        mThreadSchedPolicy = "SCHED_OTHER";
      } else {
        sl_tools::getParam(
          shared_from_this(), "advanced.thread_grab_priority",
          mThreadPrioGrab, mThreadPrioGrab,
          " * Grab thread priority: ");
        sl_tools::getParam(
          shared_from_this(), "advanced.thread_sensor_priority",
          mThreadPrioSens, mThreadPrioSens,
          " * Sensors thread priority: ");
        sl_tools::getParam(
          shared_from_this(),
          "advanced.thread_pointcloud_priority",
          mThreadPrioPointCloud, mThreadPrioPointCloud,
          " * Point Cloud thread priority: ");
      }
    }
  }
}

rcl_interfaces::msg::SetParametersResult ZedCamera::callback_dynamicParamChange(
  std::vector<rclcpp::Parameter> parameters)
{
  DEBUG_STREAM_COMM("Parameter change callback");

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  DEBUG_STREAM_COMM("Modifying " << parameters.size() << " parameters");

  // An exposure time outside the range of the camera is refused before anything changes
  for (const auto & param : parameters) {
    const std::string & name = param.get_name();
    if ((name == "video.exposure_time" || name == "video.auto_exposure_time_range_min" ||
      name == "video.auto_exposure_time_range_max") &&
      param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
    {
      result.reason = sl_tools::checkExposureTime(
        name, static_cast<int>(param.as_int()), mCamExpTimeLimitMin, mCamExpTimeLimitMax);
      if (!result.reason.empty()) {
        result.successful = false;
        RCLCPP_WARN_STREAM(get_logger(), result.reason);
        return result;
      }
    }
  }

  int count = 0;

  for (const rclcpp::Parameter & param : parameters) {
    count++;

    DEBUG_STREAM_COMM("Param #" << count << ": " << param.get_name());


    if (param.get_name() == "pos_tracking.transform_time_offset") {
      rclcpp::ParameterType correctType =
        rclcpp::ParameterType::PARAMETER_DOUBLE;
      if (param.get_type() != correctType) {
        result.successful = false;
        result.reason =
          param.get_name() + " must be a " + rclcpp::to_string(correctType);
        RCLCPP_WARN_STREAM(get_logger(), result.reason);
        break;
      }

      double val = param.as_double();
      mTfOffset = val;

      DEBUG_STREAM_DYN_PARAMS(
        "Parameter '" << param.get_name()
                      << "' correctly set to " << val);
    } else if (param.get_name() == "pos_tracking.path_pub_rate") {
      rclcpp::ParameterType correctType =
        rclcpp::ParameterType::PARAMETER_DOUBLE;
      if (param.get_type() != correctType) {
        result.successful = false;
        result.reason =
          param.get_name() + " must be a " + rclcpp::to_string(correctType);
        RCLCPP_WARN_STREAM(get_logger(), result.reason);
        break;
      }

      double val = param.as_double();

      if (val < -1.0 || val > mCamGrabFrameRate) {
        result.successful = false;
        result.reason =
          param.get_name() +
          " must be >= -1 and <= `general.grab_frame_rate` (0 or -1 = no limit)";
        RCLCPP_WARN_STREAM(get_logger(), result.reason);
        break;
      }
      if (val <= 0.0) {
        val = static_cast<double>(mCamGrabFrameRate);
      }

      mPathPubRate = val;

      DEBUG_STREAM_DYN_PARAMS(
        "Parameter '" << param.get_name()
                      << "' correctly set to " << val);
    } else if (param.get_name() == "mapping.fused_pointcloud_freq") {
      rclcpp::ParameterType correctType =
        rclcpp::ParameterType::PARAMETER_DOUBLE;
      if (param.get_type() != correctType) {
        result.successful = false;
        result.reason =
          param.get_name() + " must be a " + rclcpp::to_string(correctType);
        RCLCPP_WARN_STREAM(get_logger(), result.reason);
        break;
      }

      double val = param.as_double();

      if (val < -1.0 || val > mPcPubRate) {
        result.successful = false;
        result.reason = param.get_name() +
          " must be >= -1 and <= `point_cloud_freq` (0 or -1 = no limit)";
        RCLCPP_WARN_STREAM(get_logger(), result.reason);
        break;
      }
      if (val <= 0.0) {
        val = mPcPubRate;
      }

      {
        // The Spatial Mapping service can start or stop the mapping meanwhile
        std::lock_guard<std::mutex> lock(mMappingMutex);
        mFusedPcPubRate = val;
        if (mSpatialMappingRunning) {
          startFusedPcTimer(mFusedPcPubRate);  // Reset publishing timer
        }
      }

      DEBUG_STREAM_DYN_PARAMS(
        "Parameter '" << param.get_name()
                      << "' correctly set to " << val);
    } else if (param.get_name() == "sensors.sensors_pub_rate") {
      rclcpp::ParameterType correctType =
        rclcpp::ParameterType::PARAMETER_DOUBLE;
      if (param.get_type() != correctType) {
        result.successful = false;
        result.reason =
          param.get_name() + " must be a " + rclcpp::to_string(correctType);
        RCLCPP_WARN_STREAM(get_logger(), result.reason);
        break;
      }
      double value = param.as_double();
      if (value != mSensPubRate) {
        mSensPubRate = value;
        mPubImuTF_sec->setNewSize(static_cast<int>(mSensPubRate));
        mImuPeriodMean_sec->setNewSize(static_cast<int>(mSensPubRate));
        DEBUG_STREAM_DYN_PARAMS(
          "Parameter '" << param.get_name()
                        << "' correctly set to "
                        << value);
      }
    } else if (param.get_name() == "svo.replay_rate") {
      rclcpp::ParameterType correctType =
        rclcpp::ParameterType::PARAMETER_DOUBLE;
      if (param.get_type() != correctType) {
        result.successful = false;
        result.reason =
          param.get_name() + " must be a " + rclcpp::to_string(correctType);
        RCLCPP_WARN_STREAM(get_logger(), result.reason);
        break;
      }
      double value = param.as_double();

      mSvoRate = value;
      DEBUG_STREAM_DYN_PARAMS(
        "Parameter '" << param.get_name()
                      << "' correctly set to " << value);
    }

    // ----> Video/Depth dynamic parameters
    if (!handleVideoDepthDynamicParams(param, result)) {
      break;
    }
    // <---- Video/Depth dynamic parameters

    // ----> Object Detection dynamic parameters
    if (mUsingCustomOd) {
      if (!handleCustomOdDynamicParams(param, result)) {
        break;
      }
    } else {
      if (!handleOdDynamicParams(param, result)) {
        break;
      }
    }
    // <---- Object Detection dynamic parameters

    // ----> Body Tracking dynamica parameters
    if (!handleBodyTrkDynamicParams(param, result)) {
      break;
    }
    // <---- Body Tracking dynamica parameters
  }

  if (result.successful) {
    DEBUG_STREAM_COMM(
      "Correctly set " << count << "/" << parameters.size()
                       << " parameters");
  } else {
    DEBUG_STREAM_COMM(
      "Correctly set " << count - 1 << "/"
                       << parameters.size() << " parameters");
  }

  return result;
}

void ZedCamera::setTFCoordFrameNames()
{
  // ----> Coordinate frames
  mCenterFrameId = mCameraName + "_camera_center";
  mLeftCamFrameId = mCameraName + "_left_camera_frame";
  mLeftCamOptFrameId = mCameraName + "_left_camera_frame_optical";
  mRightCamFrameId = mCameraName + "_right_camera_frame";
  mRightCamOptFrameId = mCameraName + "_right_camera_frame_optical";

  mImuFrameId = mCameraName + "_imu_link";
  mBaroFrameId = mCenterFrameId;         // mCameraName + "_baro_link";
  mMagFrameId = mImuFrameId;             // mCameraName + "_mag_link";
  mTempLeftFrameId = mLeftCamFrameId;    // mCameraName + "_temp_left_link";
  mTempRightFrameId = mRightCamFrameId;  // mCameraName + "_temp_right_link";

  mDepthFrameId = mLeftCamFrameId;
  mDepthOptFrameId = mLeftCamOptFrameId;
  mPointCloudFrameId = mDepthFrameId;

  // Print TF frames
  RCLCPP_INFO_STREAM(get_logger(), "=== TF FRAMES ===");
  RCLCPP_INFO_STREAM(get_logger(), " * Map\t\t\t-> " << mMapFrameId);
  RCLCPP_INFO_STREAM(get_logger(), " * Odometry\t\t-> " << mOdomFrameId);
  RCLCPP_INFO_STREAM(get_logger(), " * Base\t\t\t-> " << mBaseFrameId);
  RCLCPP_INFO_STREAM(get_logger(), " * Camera\t\t-> " << mCenterFrameId);
  RCLCPP_INFO_STREAM(get_logger(), " * Left\t\t\t-> " << mLeftCamFrameId);
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Left Optical\t\t-> " << mLeftCamOptFrameId);
  RCLCPP_INFO_STREAM(get_logger(), " * Right\t\t\t-> " << mRightCamFrameId);
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Right Optical\t\t-> " << mRightCamOptFrameId);
  if (!mDepthDisabled) {
    RCLCPP_INFO_STREAM(get_logger(), " * Depth\t\t\t-> " << mDepthFrameId);
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Depth Optical\t\t-> " << mDepthOptFrameId);
    RCLCPP_INFO_STREAM(get_logger(), " * Point Cloud\t\t-> " << mPointCloudFrameId);
  }

  if (!sl_tools::isZED(mCamRealModel)) {
    RCLCPP_INFO_STREAM(get_logger(), " * IMU\t\t\t-> " << mImuFrameId);

    if (sl_tools::isZED2OrZED2i(mCamUserModel)) {
      RCLCPP_INFO_STREAM(get_logger(), " * Barometer\t\t-> " << mBaroFrameId);
      RCLCPP_INFO_STREAM(get_logger(), " * Magnetometer\t\t-> " << mMagFrameId);
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Left Temperature\t-> " << mTempLeftFrameId);
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Right Temperature\t-> " << mTempRightFrameId);
    }
  }
  // <---- Coordinate frames
}

void ZedCamera::initPublishers()
{
  RCLCPP_INFO(get_logger(), "=== PUBLISHED TOPICS ===");

  // ----> Topics names definition
  mPointcloudFusedTopic = mTopicRoot + "mapping/fused_cloud";

  std::string object_det_topic_root = "obj_det";
  mObjectDetTopic = mTopicRoot + object_det_topic_root + "/objects";

  std::string body_trk_topic_root = "body_trk";
  mBodyTrkTopic = mTopicRoot + body_trk_topic_root + "/skeletons";

  // Set the positional tracking topic names
  mPoseTopic = mTopicRoot + "pose";
  mPoseStatusTopic = mPoseTopic + "/status";
  mPoseCovTopic = mPoseTopic + "_with_covariance";
  mGnssPoseTopic = mPoseTopic + "/filtered";
  mGnssPoseStatusTopic = mGnssPoseTopic + "/status";
  mGeoPoseTopic = mTopicRoot + "geo_pose";
  mGeoPoseStatusTopic = mGeoPoseTopic + "/status";
  mFusedFixTopic = mPoseTopic + "/fused_fix";
  mOriginFixTopic = mPoseTopic + "/origin_fix";

  mPointcloud3DLandmarksTopic = mPoseTopic + "/landmarks";

  mOdomTopic = mTopicRoot + "odom";
  mOdomPathTopic = mTopicRoot + "path_odom";
  mPosePathTopic = mTopicRoot + "path_map";

  // Set the Sensors topic names
  std::string temp_topic_root = "temperature";
  std::string imuTopicRoot = "imu";
  std::string imu_topic_name = "data";
  std::string imu_topic_raw_name = "data_raw";
  std::string imu_topic_mag_name = "mag";
  // std::string imu_topic_mag_raw_name = "mag_raw";
  std::string pressure_topic_name = "atm_press";

  std::string imu_topic = mTopicRoot + imuTopicRoot + "/" + imu_topic_name;
  std::string imu_topic_raw =
    mTopicRoot + imuTopicRoot + "/" + imu_topic_raw_name;
  std::string imu_temp_topic =
    mTopicRoot + temp_topic_root + "/" + imuTopicRoot;
  std::string imu_mag_topic =
    mTopicRoot + imuTopicRoot + "/" + imu_topic_mag_name;
  // std::string imu_mag_topic_raw = imuTopicRoot + "/" +
  // imu_topic_mag_raw_name;
  std::string pressure_topic =
    mTopicRoot + /*imuTopicRoot + "/" +*/ pressure_topic_name;
  std::string temp_topic_left = mTopicRoot + temp_topic_root + "/left";
  std::string temp_topic_right = mTopicRoot + temp_topic_root + "/right";

  // Status topic name
  std::string status_root = mTopicRoot + "status/";
  std::string svo_status_topic = status_root + "svo";
  std::string health_status_topic = status_root + "health";
  std::string heartbeat_topic = status_root + "heartbeat";
  // <---- Topics names definition

  // ----> SVO Status publisher
  if (mSvoMode) {
    if (mPublishStatus) {
      mPubSvoStatus = create_publisher<zed_msgs::msg::SvoStatus>(
        svo_status_topic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Advertised on topic: " << mPubSvoStatus->get_topic_name());
    }
    if (mUseSvoTimestamp && mPublishSvoClock) {
      auto clock_qos = rclcpp::ClockQoS();
      clock_qos.reliability(rclcpp::ReliabilityPolicy::Reliable); // REQUIRED
      mPubClock =
        create_publisher<rosgraph_msgs::msg::Clock>("/clock", clock_qos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Advertised on topic: " << mPubClock->get_topic_name());
    }
  }
  // <---- SVO Status publisher

  if (mPublishStatus) {
    // ----> Health Status publisher
    mPubHealthStatus = create_publisher<zed_msgs::msg::HealthStatusStamped>(
      health_status_topic,
      mQos, mPubOpt);
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Advertised on topic: " << mPubHealthStatus->get_topic_name());
    // <---- Health Status publisher

    // ----> Heartbeat Status publisher
    mPubHeartbeatStatus = create_publisher<zed_msgs::msg::Heartbeat>(
      heartbeat_topic,
      mQos, mPubOpt);
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Advertised on topic: " << mPubHeartbeatStatus->get_topic_name());
    // <---- Heartbeat Status publisher
  }

  initVideoDepthPublishers();

  // POS. TRACKING and GNSS FUSION parameters
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 52
  // With ZED SDK v5.2 we can use Positional Tracking `GEN_3` even if depth is
  // disabled
  if (!mDepthDisabled || mPosTrkMode == sl::POSITIONAL_TRACKING_MODE::GEN_3) {
#else
  if (!mDepthDisabled) {
#endif
    // ----> Pos Tracking
    if (mPublishOdomPose) {
      mPubPose = create_publisher<geometry_msgs::msg::PoseStamped>(
        mPoseTopic,
        mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Advertised on topic: " << mPubPose->get_topic_name());
      if (mPublishPoseCov) {
        mPubPoseCov =
          create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
          mPoseCovTopic, mQos, mPubOpt);
        RCLCPP_INFO_STREAM(
          get_logger(), " * Advertised on topic: " << mPubPoseCov->get_topic_name());
      }
      if (mPublishStatus) {
        mPubPoseStatus = create_publisher<zed_msgs::msg::PosTrackStatus>(
          mPoseStatusTopic, mQos, mPubOpt);
        RCLCPP_INFO_STREAM(
          get_logger(), " * Advertised on topic: "
            << mPubPoseStatus->get_topic_name());
      }
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
      if (mMotionPriorEnabled) {
        mPubMotionPriorLinks = create_publisher<visualization_msgs::msg::Marker>(
          mPoseTopic + "/motion_prior_links", mQos, mPubOpt);
        RCLCPP_INFO_STREAM(
          get_logger(), " * Advertised on topic: "
            << mPubMotionPriorLinks->get_topic_name());
      }
#endif
      mPubOdom =
        create_publisher<nav_msgs::msg::Odometry>(mOdomTopic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Advertised on topic: " << mPubOdom->get_topic_name());

      if (mPublishPath) {
        mPubPosePath =
          create_publisher<nav_msgs::msg::Path>(mPosePathTopic, mQos, mPubOpt);
        RCLCPP_INFO_STREAM(
          get_logger(), " * Advertised on topic: "
            << mPubPosePath->get_topic_name());
        mPubOdomPath =
          create_publisher<nav_msgs::msg::Path>(mOdomPathTopic, mQos, mPubOpt);
        RCLCPP_INFO_STREAM(
          get_logger(), " * Advertised on topic: "
            << mPubOdomPath->get_topic_name());
      }
      if (mPublish3DLandmarks) {
#ifdef FOUND_POINT_CLOUD_TRANSPORT
        mPub3DLandmarks = point_cloud_transport::create_publisher(
          shared_from_this(), mPointcloud3DLandmarksTopic, mQos.get_rmw_qos_profile(),
          mPubOpt);
        RCLCPP_INFO_STREAM(
          get_logger(), "Advertised on topic "
            << mPub3DLandmarks.getTopic());
#else
        mPub3DLandmarks = create_publisher<sensor_msgs::msg::PointCloud2>(
          mPointcloud3DLandmarksTopic, mQos, mPubOpt);
        RCLCPP_INFO_STREAM(
          get_logger(), "Advertised on topic "
            << mPub3DLandmarks->get_topic_name());
#endif
      }
    }
    if (mGnssFusionEnabled) {
      mPubGnssPose = create_publisher<nav_msgs::msg::Odometry>(
        mGnssPoseTopic,
        mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(), "Advertised on topic (GNSS): "
          << mPubGnssPose->get_topic_name());
      mPubGnssPoseStatus = create_publisher<zed_msgs::msg::GnssFusionStatus>(
        mGnssPoseStatusTopic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Advertised on topic: " << mPubGnssPoseStatus->get_topic_name());
      mPubGeoPose = create_publisher<geographic_msgs::msg::GeoPoseStamped>(
        mGeoPoseTopic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(), "Advertised on topic (GNSS): "
          << mPubGeoPose->get_topic_name());
      mPubGeoPoseStatus = create_publisher<zed_msgs::msg::GnssFusionStatus>(
        mGeoPoseStatusTopic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(),
        "Advertised on topic (GNSS): "
          << mPubGeoPoseStatus->get_topic_name());
      mPubFusedFix = create_publisher<sensor_msgs::msg::NavSatFix>(
        mFusedFixTopic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(), "Advertised on topic (GNSS): "
          << mPubFusedFix->get_topic_name());

      mPubOriginFix = create_publisher<sensor_msgs::msg::NavSatFix>(
        mOriginFixTopic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(), "Advertised on topic (GNSS origin): "
          << mPubOriginFix->get_topic_name());

    }
    // <---- Pos Tracking

    // ----> Mapping
    if (mMappingEnabled) {
#ifdef FOUND_POINT_CLOUD_TRANSPORT
      mPubFusedCloud = point_cloud_transport::create_publisher(
        shared_from_this(), mPointcloudFusedTopic, mQos.get_rmw_qos_profile(),
        mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(), "Advertised on topic "
          << mPubFusedCloud.getTopic()
          << " @ " << mFusedPcPubRate
          << " Hz");
#else
      mPubFusedCloud = create_publisher<sensor_msgs::msg::PointCloud2>(
        mPointcloudFusedTopic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(), "Advertised on topic "
          << mPubFusedCloud->get_topic_name()
          << " @ " << mFusedPcPubRate
          << " Hz");
#endif
    }

    if (mPublishDetPlane) {
      std::string marker_topic = mTopicRoot + "plane_marker";
      std::string plane_topic = mTopicRoot + "plane";
      // Rviz markers publisher
      mPubMarker = create_publisher<visualization_msgs::msg::Marker>(
        marker_topic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Advertised on topic: " << mPubMarker->get_topic_name());
      // Detected planes publisher
      mPubPlane = create_publisher<zed_msgs::msg::PlaneStamped>(
        plane_topic, mQos,
        mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Advertised on topic: " << mPubPlane->get_topic_name());
    }
    // <---- Mapping
  }

  // ----> Sensors
  if (!sl_tools::isZED(mCamRealModel)) {
    if (mPublishSensImu) {
      mPubImu = create_publisher<sensor_msgs::msg::Imu>(imu_topic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Advertised on topic: " << mPubImu->get_topic_name());
    }
    if (mPublishSensImuRaw) {
      mPubImuRaw =
        create_publisher<sensor_msgs::msg::Imu>(imu_topic_raw, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Advertised on topic: " << mPubImuRaw->get_topic_name());
    }

    if (sl_tools::isZED2OrZED2i(mCamRealModel) ||
      sl_tools::isZEDX(mCamRealModel))
    {
      if (mPublishSensTemp) {
        mPubImuTemp = create_publisher<sensor_msgs::msg::Temperature>(
          imu_temp_topic, mQos, mPubOpt);
        RCLCPP_INFO_STREAM(
          get_logger(), " * Advertised on topic: "
            << mPubImuTemp->get_topic_name());
      }
    }

    if (sl_tools::isZED2OrZED2i(mCamRealModel)) {
      if (mPublishSensMag) {
        mPubImuMag = create_publisher<sensor_msgs::msg::MagneticField>(
          imu_mag_topic, mQos, mPubOpt);
        RCLCPP_INFO_STREAM(
          get_logger(), " * Advertised on topic: "
            << mPubImuMag->get_topic_name());
      }
      if (mPublishSensBaro) {
        mPubPressure = create_publisher<sensor_msgs::msg::FluidPressure>(
          pressure_topic, mQos, mPubOpt);
        RCLCPP_INFO_STREAM(
          get_logger(), " * Advertised on topic: "
            << mPubPressure->get_topic_name());
      }
      if (mPublishSensTemp) {
        mPubTempL = create_publisher<sensor_msgs::msg::Temperature>(
          temp_topic_left, mQos, mPubOpt);
        RCLCPP_INFO_STREAM(
          get_logger(), " * Advertised on topic: " << mPubTempL->get_topic_name());
        mPubTempR = create_publisher<sensor_msgs::msg::Temperature>(
          temp_topic_right, mQos, mPubOpt);
        RCLCPP_INFO_STREAM(
          get_logger(), " * Advertised on topic: " << mPubTempR->get_topic_name());
      }
    }

    // ----> Camera/imu transform message
    if (mPublishSensImuTransf) {
      std::string cam_imu_tr_topic = mTopicRoot + "left_cam_imu_transform";
      // Published once, with TRANSIENT_LOCAL durability: the intra-process
      // communication is disabled for this topic, as it does not support this
      // durability on all the ROS 2 distributions
      auto qos = mQos;
      qos = qos.durability(rclcpp::DurabilityPolicy::TransientLocal);
      auto pub_opt = mPubOpt;
      pub_opt.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      mPubCamImuTransf = create_publisher<geometry_msgs::msg::TransformStamped>(
        cam_imu_tr_topic, qos, pub_opt);

      RCLCPP_INFO_STREAM(
        get_logger(), " * Advertised on topic: " << mPubCamImuTransf->get_topic_name());
    }

    sl::Orientation sl_rot = mSlCamImuTransf.getOrientation();
    sl::Translation sl_tr = mSlCamImuTransf.getTranslation();
    RCLCPP_INFO(
      get_logger(), "Camera-IMU Translation: \n %g %g %g", sl_tr.x,
      sl_tr.y, sl_tr.z);
    RCLCPP_INFO(
      get_logger(), "Camera-IMU Rotation:\n%s",
      sl_rot.getRotationMatrix().getInfos().c_str());
    // <---- Camera/imu transform message
  }
  // <---- Sensors
}

void ZedCamera::initSubscribers()
{
  RCLCPP_INFO(get_logger(), "=== Subscribers ===");
  // ----> Clicked Point Subscriber
  /* From `$ ros2 topic info /clicked_point -v`
      QoS profile:
          Reliability: RMW_QOS_POLICY_RELIABILITY_RELIABLE
          Durability: RMW_QOS_POLICY_DURABILITY_VOLATILE
          Lifespan: 2147483651294967295 nanoseconds
          Deadline: 2147483651294967295 nanoseconds
          Liveliness: RMW_QOS_POLICY_LIVELINESS_AUTOMATIC
          Liveliness lease duration: 2147483651294967295 nanoseconds
  */
  int sub_count = 0;

  if (!mDepthDisabled && mPosTrackingEnabled) {
    mClickedPtSub = create_subscription<geometry_msgs::msg::PointStamped>(
      mClickedPtTopic, mQos,
      std::bind(&ZedCamera::callback_clickedPoint, this, _1), mSubOpt);
    sub_count++;

    RCLCPP_INFO_STREAM(
      get_logger(), " * Plane detection: '"
        << mClickedPtSub->get_topic_name()
        << "'");
  }
  // <---- Clicked Point Subscriber

  // ----> GNSS Fix Subscriber
  /* From `$ ros2 topic info /fix -v`
    QoS profile:
        Reliability: RELIABLE
        History (Depth): KEEP_LAST (10)
        Durability: VOLATILE
        Lifespan: Infinite
        Deadline: Infinite
        Liveliness: AUTOMATIC
        Liveliness lease duration: Infinite
  */
  if (mGnssFusionEnabled && !mSvoMode) {
    mGnssMsgReceived = false;
    mGnssFixValid = false;

    mGnssFixSub = create_subscription<sensor_msgs::msg::NavSatFix>(
      mGnssTopic, mQos, std::bind(&ZedCamera::callback_gnssFix, this, _1),
      mSubOpt);
    sub_count++;

    RCLCPP_INFO_STREAM(
      get_logger(), " * GNSS Fix: '" << mGnssFixSub->get_topic_name() << "'");
  }
  // <---- GNSS Fix Subscriber

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
  // ----> Motion prior Subscriber
  // Best effort, so that both reliable and best effort publishers are received
  if (mMotionPriorEnabled) {
    mMotionPriorSub = create_subscription<nav_msgs::msg::Odometry>(
      mMotionPriorTopic, rclcpp::QoS(50).best_effort(),
      std::bind(&ZedCamera::callback_motionPrior, this, _1), mSubOpt);
    sub_count++;

    RCLCPP_INFO_STREAM(
      get_logger(), " * Motion prior: '" << mMotionPriorSub->get_topic_name() << "'");
  }
  // <---- Motion prior Subscriber
#endif

  // ----> Clock Subscriber
  /* From `$ ros2 topic info /clock -v`

    QoS profile:
      Reliability: RELIABLE
      History (Depth): KEEP_LAST (10)
      Durability: VOLATILE
      Lifespan: Infinite
      Deadline: Infinite
      Liveliness: AUTOMATIC
      Liveliness lease duration: Infinite
  */

  if (mUseSimTime) {
    mClockAvailable = false;

    mClockSub = create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", mQos, std::bind(&ZedCamera::callback_clock, this, _1),
      mSubOpt);
    sub_count++;

    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Sim Clock: '" << mClockSub->get_topic_name() << "'");
  }

  if (sub_count == 0) {
    RCLCPP_INFO_STREAM(get_logger(), " * No subscribers");
  }
}

bool ZedCamera::startCamera()
{
  RCLCPP_INFO(get_logger(), "=== STARTING CAMERA ===");

  // // CUDA context check
  // CUcontext * primary_cuda_context;
  // cuCtxGetCurrent(primary_cuda_context);
  // int ctx_gpu_id;
  // cudaGetDevice(&ctx_gpu_id);

  // Create a ZED object
  mZed = std::make_shared<sl::Camera>();

  // ----> SDK version
  RCLCPP_INFO(
    get_logger(), "ZED SDK Version: %d.%d.%d - Build %s",
    ZED_SDK_MAJOR_VERSION, ZED_SDK_MINOR_VERSION,
    ZED_SDK_PATCH_VERSION, ZED_SDK_BUILD_ID);
  // <---- SDK version

  // ----> TF2 Transform
  mTfBuffer = std::make_unique<tf2_ros::Buffer>(get_clock());
  mTfListener = std::make_unique<tf2_ros::TransformListener>(
    *mTfBuffer);    // Start TF Listener thread
  mTfBroadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  mStaticTfPublished = false;
  mStaticImuTfPublished = false;
  // The static broadcaster works with intra-process communication: it
  // disables it for `/tf_static` (Humble), or the transient local durability
  // is supported in intra-process (Jazzy and newer). Not with Foxy.
#ifdef FOUND_FOXY
  mStaticTfAvailable = !mUsingIPC;
#else
  mStaticTfAvailable = true;
#endif
  if (mStaticTfAvailable) {
    mStaticTfBroadcaster =
      std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);
  } else {
    mStaticTfBroadcaster.reset();
  }
  // <---- TF2 Transform

  // ----> ZED configuration

  // if (primary_cuda_context) {
  //   mInitParams.sdk_cuda_ctx = *primary_cuda_context;
  // } else {
  //   RCLCPP_INFO(
  //     get_logger(),
  //     "No ready CUDA context found, using default ZED SDK context.");
  // }

  if (mSimMode) {  // Simulation?
    RCLCPP_INFO_STREAM(
      get_logger(), "=== CONNECTING TO THE SIMULATION SERVER ["
        << mSimAddr.c_str() << ":" << mSimPort
        << "] ===");

    mInitParams.input.setFromStream(mSimAddr.c_str(), mSimPort);
  } else if (!mSvoFilepath.empty()) {
    RCLCPP_INFO(get_logger(), "=== SVO OPENING ===");

    mInitParams.input.setFromSVOFile(mSvoFilepath.c_str());
    mInitParams.svo_real_time_mode = mSvoRealtime;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
    mInitParams.svo_decryption_key = mSvoDecryptionKey.c_str();
#endif
  } else if (!mStreamAddr.empty()) {
    RCLCPP_INFO(get_logger(), "=== LOCAL STREAMING OPENING ===");

    mInitParams.input.setFromStream(
      mStreamAddr.c_str(),
      static_cast<unsigned short>(mStreamPort));
  } else {
    RCLCPP_INFO(get_logger(), "=== CAMERA OPENING ===");

    mInitParams.camera_fps = mCamGrabFrameRate;
    // Timestamp-sync mode: grab must run at full rate so every frame's
    // hardware timestamp is visible to the bucket gate; the SDK compute cap
    // would hide frames behind a free-running phase and prevent cross-camera
    // alignment. Depth compute stays at ~pub_frame_rate via the predictive
    // enable_depth gate in the grab loop.
    mInitParams.grab_compute_capping_fps = mSyncPubToTs ?
      static_cast<float>(mCamGrabFrameRate) :
      static_cast<float>(mGrabComputeCappingFps);
    mInitParams.camera_resolution = static_cast<sl::RESOLUTION>(mCamResol);
    mInitParams.async_image_retrieval = mAsyncImageRetrieval;
    mInitParams.enable_image_validity_check = mImageValidityCheck;

    if (mCamUserModel == sl::MODEL::VIRTUAL_ZED_X) {
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 51
      RCLCPP_ERROR(
        get_logger(),
        "The 'virtual' camera model requires ZED SDK >= 5.1.");
      return false;
#else
      if (mCamVirtualSerialNumbers.size() == 2) {
        // Generate the virtual serial number from the two real serial numbers
        auto virtual_sn =
          sl::generateVirtualStereoSerialNumber(
          mCamVirtualSerialNumbers[0],
          mCamVirtualSerialNumbers[1]);
        mInitParams.input.setVirtualStereoFromSerialNumbers(
          mCamVirtualSerialNumbers[0], mCamVirtualSerialNumbers[1], virtual_sn);
      } else if (mCamVirtualCameraIds.size() == 2) {

        // Here we need the ZED X One serial numbers to generate the virtual camera SN
        auto cams = sl::CameraOne::getDeviceList();
        std::vector<int> serials;
        for (const auto & cam : cams) {
          if (std::any_of(
              mCamVirtualCameraIds.begin(), mCamVirtualCameraIds.end(),
              [&cam](int id) {return cam.id == id;}))
          {
            serials.push_back(cam.serial_number);
          }
        }

        if (serials.size() < 2) {
          RCLCPP_ERROR(
            get_logger(),
            "To use VIRTUAL_ZED_X model with camera IDs, the cameras must be connected and recognized by the system.");
          return false;
        }

        // Generate the virtual serial number from the two real serial numbers
        auto virtual_sn = sl::generateVirtualStereoSerialNumber(serials[0], serials[1]);

        mInitParams.input.setVirtualStereoFromCameraIDs(
          mCamVirtualCameraIds[0], mCamVirtualCameraIds[1], virtual_sn);
      } else {
        RCLCPP_ERROR(
          get_logger(),
          "To use VIRTUAL_ZED_X model, you must provide either two VALID serial numbers or two VALID camera IDs.");
        return false;
      }
#endif
    } else {
      if (mCamSerialNumber > 0) {
        mInitParams.input.setFromSerialNumber(mCamSerialNumber);
      } else if (mCamId >= 0) {
        mInitParams.input.setFromCameraID(mCamId);
      }
    }
  }

  mInitParams.coordinate_system = ROS_COORDINATE_SYSTEM;
  mInitParams.coordinate_units = ROS_MEAS_UNITS;
  mInitParams.depth_mode = mDepthMode;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
  mInitParams.depth_precision = mDepthPrecision;
  mInitParams.allow_depth_cuda_graph = mAllowDepthCudaGraph;
#endif
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
  mInitParams.depth_compute_device = mDepthComputeDevice;
  mInitParams.imu_sampling_rate = mImuSamplingRate;
  mInitParams.imu_accelerometer_range = mImuAccelRange;
  mInitParams.imu_gyroscope_range = mImuGyroRange;
#endif

  // Set env var for custom depth model override if specified
  if (!mDepthModelOverride.empty()) {
#if (ZED_SDK_MAJOR_VERSION == 5 && ZED_SDK_MINOR_VERSION < 2) || \
    (ZED_SDK_MAJOR_VERSION == 5 && ZED_SDK_MINOR_VERSION == 2 && ZED_SDK_PATCH_VERSION < 2)
    RCLCPP_WARN(
      get_logger(),
      "*** Depth model override requires ZED SDK >= 5.2.2. "
      "Current SDK version is %d.%d.%d. The override will likely be ignored. ***",
      ZED_SDK_MAJOR_VERSION, ZED_SDK_MINOR_VERSION, ZED_SDK_PATCH_VERSION);
#endif
    std::string depth_mode_name = sl_tools::toUpper(
      std::string(sl::toString(mDepthMode).c_str()));
    std::string env_var = "ZED_SDK_OVERRIDE_" + depth_mode_name;
    setenv(env_var.c_str(), mDepthModelOverride.c_str(), 1);
    RCLCPP_WARN_STREAM(
      get_logger(),
      "*** DEPTH MODEL OVERRIDE ACTIVE ***\n"
        << "  Mode:     " << sl::toString(mDepthMode).c_str() << "\n"
        << "  Model:    " << mDepthModelOverride << "\n"
        << "  Env var:  " << env_var << "=" << mDepthModelOverride);
  }

  mInitParams.sdk_verbose = mVerbose;
  mInitParams.sdk_verbose_log_file = mVerboseLogFile.c_str();
  mInitParams.sdk_gpu_id = mGpuId;
  if (mDepthStabilization >= 0) {
    mInitParams.depth_stabilization = mDepthStabilization;
  }  // else: keep SDK constructed default
  mInitParams.camera_image_flip = (mCameraFlip ? sl::FLIP_MODE::ON : sl::FLIP_MODE::OFF);
  mInitParams.depth_minimum_distance = mCamMinDepth;
  mInitParams.depth_maximum_distance = mCamMaxDepth;

  if (!mOpencvCalibFile.empty()) {
    mInitParams.optional_opencv_calibration_file = mOpencvCalibFile.c_str();
  }

  mInitParams.camera_disable_self_calib = !mCameraSelfCalib;
  mInitParams.enable_image_enhancement = true;
  mInitParams.enable_right_side_measure = false;

  mInitParams.async_grab_camera_recovery =
    true;    // Camera recovery is handled asynchronously to provide information
             // about this status

  // The ZED SDK reopens a disconnected USB camera for `open_timeout_sec` (10 sec
  // at least) and does not retry afterwards: match the time the node waits for a
  // disconnected camera. It also bounds each `open()` attempt, which is why the
  // camera is looked for before calling it at start-up and after a reboot.
  if (!mSvoMode && !mSimMode && !mStreamMode) {
    mInitParams.open_timeout_sec = static_cast<float>(mCamTimeoutSec * mMaxReconnectTemp);
  }

  // Set the maximum working resolution between video and point cloud to boost the pipeline processing
  if (mMatResol.width > mPcResol.width) {
    mInitParams.maximum_working_resolution = mMatResol;
  } else {
    mInitParams.maximum_working_resolution = mPcResol;
  }
  // <---- ZED configuration

  // ----> Try to connect to a camera, to a stream, or to load an SVO
  sl_tools::StopWatch connectTimer(get_clock());

  // Simulation mode uses a steady-clock deadline: with `use_sim_time` enabled
  // the ROS clock is still stuck at zero until the simulator starts publishing
  // on `/clock`, so a ROS-clock timeout would never expire.
  const auto simConnectStart = std::chrono::steady_clock::now();

  mThreadStop = false;
  mGrabStatus = sl::ERROR_CODE::LAST;

  // Tell sl_tools whether timestamps in this process come from a replay
  // source (SVO / simulation) so slTime2Ros knows not to apply the live
  // monotonic-clock offset to file-recorded values. Process-wide.
  sl_tools::setSdkReplayMode(mSvoMode || mSimMode);

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  if (mUseSdkMonotonicClock) {
    sl::Camera::setTimestampClock(mSdkTimestampClock);
    if (sl::Camera::getTimestampClock() != mSdkTimestampClock) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "Another node in this process already set the SDK timestamp clock to "
          << sl::toString(sl::Camera::getTimestampClock()).c_str()
          << "; this node's 'general.sdk_timestamp_clock' request was ignored.");
      mUseSdkMonotonicClock = false;
    } else {
      RCLCPP_INFO_STREAM(
        get_logger(),
        "SDK timestamp clock set to " << sl::toString(mSdkTimestampClock).c_str()
                                      << " (process-wide).");
    }
  } else {
    // The step clamp only exists to keep SYSTEM_CLOCK timestamps coherent across a
    // backward host-clock adjustment: monotonic clocks never step. Applying it
    // there would be a no-op, and would warn for nothing when the
    // 'ZED_SDK_MAX_SYSTEM_CLOCK_STEP_MS' environment variable is in use.
    sl::setMaxSystemClockStepMs(static_cast<float>(mMaxSysClockStepMs));
    RCLCPP_INFO_STREAM(
      get_logger(),
      "SDK max system clock step set to " << mMaxSysClockStepMs << " ms (process-wide)"
                                          << (mMaxSysClockStepMs <
      0.0 ? ": clamping disabled, steps land instantly." :
      (mMaxSysClockStepMs == 0.0 ? ": the offset captured on first use is frozen." : ".")));
  }
#endif

  // A USB camera that is not connected makes `open()` retry for the whole
  // `open_timeout_sec` set above: look for the camera first, so that each attempt
  // is short and the node stops quickly when interrupted
  const bool check_listed = !mSvoMode && !mSimMode && !mStreamMode &&
    mCamUserModel != sl::MODEL::VIRTUAL_ZED_X;

  while (1) {
    rclcpp::sleep_for(500ms);

    if (check_listed && !isCameraListed()) {
      // A ZED X One is not listed as a stereo camera: say that the camera is
      // connected but needs the mono node, instead of "not detected"
      sl::MODEL mono_model;
      if (sl_tools::findDeviceBySerial(
          sl::CameraOne::getDeviceList(), mCamSerialNumber, mono_model))
      {
        const std::string launch_value = sl_tools::cameraModelLaunchValue(mono_model);
        RCLCPP_ERROR_STREAM(
          get_logger(),
          "The camera with S/N " << mCamSerialNumber << " is a "
                                 << sl::toString(
            mono_model).c_str()
                                 << ", a monocular camera that this node cannot open: set 'camera_model' to "
                                 << (launch_value.empty() ? "its model" : "'" + launch_value + "'")
                                 << " to start the mono camera node.");
        return false;
      }
      mConnStatus = sl::ERROR_CODE::CAMERA_NOT_DETECTED;
    } else {
      mConnStatus = mZed->open(mInitParams);
    }

    // Negative codes are warnings: the camera is open, but with a fallback
    // (e.g. CONFIGURATION_FALLBACK when the requested depth compute device is
    // not available). Retrying `open()` would fail on an already opened camera.
    // A warning can also come with a camera that is not open (e.g. ZED X One 4K
    // in 'QHDPLUS' without HDR): the
    // settings do not work, so it is a failure and it is not retried.
    if (mConnStatus < sl::ERROR_CODE::SUCCESS && !mZed->isOpened()) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "The camera could not be opened with the requested settings (" << sl::toString(
          mConnStatus).c_str() << "). Check the ZED SDK messages above.");
      return false;
    }
    if (mConnStatus < sl::ERROR_CODE::SUCCESS) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "Camera opened with a warning (" << sl::toString(
          mConnStatus).c_str()
                                         << "). Check the ZED SDK messages above for the setting that was changed.");
      mConnStatus = sl::ERROR_CODE::SUCCESS;
    }

    if (mConnStatus == sl::ERROR_CODE::SUCCESS) {
      DEBUG_STREAM_COMM("Opening successfull");
      mUptimer.tic(); // Sets the beginning of the camera connection time
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
      if (mUseSdkMonotonicClock && !mSvoMode && !mSimMode) {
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
      break;
    }

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
    if (mConnStatus == sl::ERROR_CODE::DRIVER_FAILURE) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "ZED X Driver failure: "
          << sl::toVerbose(mConnStatus)
          << ". Please verify that the ZED drivers are correctly installed.");
      return false;
    }
#endif

    if (mConnStatus == sl::ERROR_CODE::INVALID_CALIBRATION_FILE) {
      if (mOpencvCalibFile.empty()) {
        RCLCPP_ERROR_STREAM(get_logger(), "Calibration file error: " << sl::toVerbose(mConnStatus));
      } else {
        RCLCPP_ERROR_STREAM(
          get_logger(),
          "If you are using a custom OpenCV calibration file, please check "
          "the correctness of the path of the calibration file "
          "in the parameter 'general.optional_opencv_calibration_file': '"
            << mOpencvCalibFile << "'.");
        RCLCPP_ERROR(
          get_logger(),
          "If the file exists, it may contain invalid information.");
      }
      return false;
    }

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
    if (mConnStatus == sl::ERROR_CODE::CAMERA_EXCEEDS_BANDWIDTH) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "GMSL PHY CSI bandwidth overflow detected: "
          << sl::toVerbose(
          mConnStatus)
          <<
          ". Please reduce the camera resolution or FPS, adjust GMSL branching/hardware, or consult the GMSL documentation for platform limits.");
      return false;
    }
#endif

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
    if (mConnStatus == sl::ERROR_CODE::AI_MODEL_NOT_AVAILABLE) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "The AI model required by the depth mode '"
          << sl::toString(mDepthMode).c_str()
          << "' is not installed and could not be downloaded. Connect this host to the "
          "internet once, or download and optimize the model ahead of time with ZED "
          "Diagnostic (see 'ZED_Diagnostic --help').");
      return false;
    }
#endif

    if (mSvoMode) {
      RCLCPP_WARN(
        get_logger(), "Error opening SVO: %s",
        sl::toString(mConnStatus).c_str());
      return false;
    } else if (mSimMode) {
      RCLCPP_WARN(
        get_logger(),
        "Error connecting to the simulation server: %s. Retrying...",
        sl::toString(mConnStatus).c_str());
    } else if (connectTimer.toc() > mMaxReconnectTemp * mCamTimeoutSec) {
      RCLCPP_WARN(
        get_logger(), "Error opening camera: %s",
        sl::toString(mConnStatus).c_str());
      RCLCPP_ERROR(get_logger(), "Camera detection timeout");
      return false;
    } else {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "Error opening camera: " << sl::toString(mConnStatus).c_str()
                                 << ". Retrying in " << mCamTimeoutSec << " sec...");
      if (mConnStatus == sl::ERROR_CODE::CAMERA_DETECTION_ISSUE &&
        sl_tools::isZEDM(mCamUserModel))
      {
        RCLCPP_INFO(
          get_logger(),
          "Try to flip the USB3 Type-C connector and verify the USB3 "
          "connection");
      } else {
        RCLCPP_INFO(get_logger(), "Please verify the camera connection");
      }
    }

    if (!rclcpp::ok() || mThreadStop) {
      RCLCPP_INFO(get_logger(), "ZED activation interrupted by user.");
      return false;
    }

    if (mSimMode) {
      const double sim_elapsed_sec =
        std::chrono::duration<double>(
        std::chrono::steady_clock::now() - simConnectStart).count();

      if (sim_elapsed_sec > SIM_CONN_TIMEOUT_SEC) {
        RCLCPP_ERROR_STREAM(
          get_logger(),
          "Simulation server connection timeout. Please verify that the "
          "simulator is running, that the simulation is playing, and that "
          "'simulation.sim_address' [" << mSimAddr.c_str()
                                       << "] and 'simulation.sim_port' ["
                                       << mSimPort << "] match the "
            "`Streaming Port` of the `ZED Camera Helper` Action Graph node.");
        return false;
      }
    }

    mDiagUpdater.force_update();

    rclcpp::sleep_for(
      std::chrono::seconds(
        mSimMode ? SIM_CONN_RETRY_PERIOD_SEC : mCamTimeoutSec));
  }
  // ----> Try to connect to a camera, to a stream, or to load an SVO

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
  // The ZED SDK runs the depth on the GPU when the requested accelerator
  // cannot be used (`open()` returned CONFIGURATION_FALLBACK)
  if (!mDepthDisabled) {
    mDepthComputeDeviceInUse = mZed->getInitParameters().depth_compute_device;
    if (mDepthComputeDevice != sl::DEPTH_COMPUTE_DEVICE::AUTO &&
      mDepthComputeDeviceInUse != mDepthComputeDevice)
    {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "The depth runs on the " << sl::toString(mDepthComputeDeviceInUse).c_str()
                                 << " instead of the requested '"
                                 << sl::toString(mDepthComputeDevice).c_str()
                                 << "': see the ZED SDK messages above for the reason.");
    }
  }
#endif

  // ----> Set SVO first frame if required
  if (mSvoMode && mSvoFrameStart != 0) {
    int svo_frames = mZed->getSVONumberOfFrames();

    if (mSvoFrameStart > svo_frames) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "The SVO contains " << svo_frames << " frames. The requested starting frame ("
                            << mSvoFrameStart << ") is invalid.");
      return false;
    }

    mZed->setSVOPosition(mSvoFrameStart);
    RCLCPP_WARN_STREAM(
      get_logger(),
      "SVO playing from frame #" << mSvoFrameStart);
  }


  // ----> If SVO and GNSS enabled check that it's a valid SV0 Gen.2
  if (mSvoMode && mGnssFusionEnabled) {
    // TODO(Walter) Check SVO version when it's available

    mGnssReplay = std::make_unique<sl_tools::GNSSReplay>(mZed);
    if (!mGnssReplay->initialize()) {
      RCLCPP_ERROR(get_logger(), "The SVO file does not contain valid GNSS information.");
      return false;
    } else {
      RCLCPP_INFO(
        get_logger(),
        "GNSS information will be retrieved from the SVO file.");
    }
  }
  // <---- If SVO and GNSS enabled check that it's a valid SV0 Gen.2

  // ----> If SVO and positional tracking Gen3 check that it's a valid SVO Gen3
  if (mSvoMode && mPosTrackingEnabled &&
    mPosTrkMode == sl::POSITIONAL_TRACKING_MODE::GEN_3)
  {
    // TODO(Walter) Check SVO version when it's available
  }
  // <---- If SVO and positional tracking Gen3 check that it's a valid SVO Gen3

  // ----> Camera information
  sl::CameraInformation camInfo = mZed->getCameraInformation();

  float realFps = camInfo.camera_configuration.fps;
  if (realFps != static_cast<float>(mCamGrabFrameRate)) {
    if (mSimMode) {
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * [Simulation mode] Camera framerate set to '"
          << realFps << "' by the simulator");
    } else if (!mSvoMode) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "!!! `general.grab_frame_rate` value is not valid: '"
          << mCamGrabFrameRate
          << "'. Automatically replaced with '" << realFps
          << "'. Please fix the parameter !!!");
    }
    mCamGrabFrameRate = realFps;

    // ----> Check publishing rates
    if (mVdPubRateAuto) {
      // No user limit: follow the real grab rate, which in simulation is the
      // one configured in the simulator.
      mVdPubRate = static_cast<double>(mCamGrabFrameRate);
      RCLCPP_INFO_STREAM(
        get_logger(),
        "Video/Depth publishing rate set to the real grab rate: "
          << mVdPubRate << " Hz");
    }
    if (mVdPubRate > mCamGrabFrameRate) {
      mVdPubRate = mCamGrabFrameRate;
      RCLCPP_WARN_STREAM(
        get_logger(),
        "Video/Depth publishing rate was too high [" << mVdPubRate <<
          "], capped to real grab rate: " <<
          mCamGrabFrameRate);
    }
    if (mPcPubRate > mCamGrabFrameRate) {
      mPcPubRate = mCamGrabFrameRate;
      RCLCPP_WARN_STREAM(
        get_logger(),
        "PointCloud publishing rate was too high ["
          << mPcPubRate << "], capped to real grab rate: "
          << mCamGrabFrameRate);
    }
    // <---- Check publishing rates
  }
  if (mSvoMode && !mSvoRealtime) {
    mVdPubRate = static_cast<double>(mCamGrabFrameRate) * mSvoRate;
  }

  // CUdevice devid;
  cuCtxGetDevice(&mGpuId);
  RCLCPP_INFO_STREAM(get_logger(), " * ZED SDK running on GPU #" << mGpuId);

  // Camera model
  mCamRealModel = camInfo.camera_model;

  if (mCamRealModel == sl::MODEL::ZED) {
    if (mCamUserModel != sl::MODEL::ZED) {
      RCLCPP_WARN(
        get_logger(),
        "Camera model does not match user parameter. Please modify "
        "the value of the parameter 'general.camera_model' to 'zed'");
    }
  } else if (mCamRealModel == sl::MODEL::ZED_M) {
    if (mCamUserModel != sl::MODEL::ZED_M) {
      RCLCPP_WARN(
        get_logger(),
        "Camera model does not match user parameter. Please modify "
        "the value of the parameter 'general.camera_model' to 'zedm'");
    }
  } else if (mCamRealModel == sl::MODEL::ZED2) {
    if (mCamUserModel != sl::MODEL::ZED2) {
      RCLCPP_WARN(
        get_logger(),
        "Camera model does not match user parameter. Please modify "
        "the value of the parameter 'general.camera_model' to 'zed2'");
    }
  } else if (mCamRealModel == sl::MODEL::ZED2i) {
    if (mCamUserModel != sl::MODEL::ZED2i) {
      RCLCPP_WARN(
        get_logger(),
        "Camera model does not match user parameter. Please modify "
        "the value of the parameter 'general.camera_model' to 'zed2i'");
    }
  } else if (mCamRealModel == sl::MODEL::ZED_X) {
    if (mCamUserModel != sl::MODEL::ZED_X) {
      RCLCPP_WARN(
        get_logger(),
        "Camera model does not match user parameter. Please modify "
        "the value of the parameter 'general.camera_model' to 'zedx'");
    }
  } else if (mCamRealModel == sl::MODEL::ZED_XM) {
    if (mCamUserModel != sl::MODEL::ZED_XM) {
      RCLCPP_WARN(
        get_logger(),
        "Camera model does not match user parameter. Please modify "
        "the value of the parameter 'general.camera_model' to 'zedxm'");
    }
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  } else if (mCamRealModel == sl::MODEL::ZED_X_NANO) {
    if (mCamUserModel != sl::MODEL::ZED_X_NANO) {
      RCLCPP_WARN(
        get_logger(),
        "Camera model does not match user parameter. Please modify "
        "the value of the parameter 'general.camera_model' to 'zedxnano'");
    }
#endif
  } else if (mCamRealModel == sl::MODEL::VIRTUAL_ZED_X) {
    if (mCamUserModel != sl::MODEL::VIRTUAL_ZED_X) {
      RCLCPP_WARN(
        get_logger(),
        "Camera model does not match user parameter. Please modify "
        "the value of the parameter 'general.camera_model' to 'virtual'");
    }
  } else if (mCamRealModel == sl::MODEL::ZED_X_HDR) {
    if (mCamUserModel != sl::MODEL::ZED_X_HDR) {
      RCLCPP_WARN(
        get_logger(),
        "Camera model does not match user parameter. Please modify "
        "the value of the parameter 'general.camera_model' to 'zedxhdr'");
    }
  } else if (mCamRealModel == sl::MODEL::ZED_X_HDR_MINI) {
    if (mCamUserModel != sl::MODEL::ZED_X_HDR_MINI) {
      RCLCPP_WARN(
        get_logger(),
        "Camera model does not match user parameter. Please modify "
        "the value of the parameter 'general.camera_model' to 'zedxhdrmini'");
    }
  } else if (mCamRealModel == sl::MODEL::ZED_X_HDR_MAX) {
    if (mCamUserModel != sl::MODEL::ZED_X_HDR_MAX) {
      RCLCPP_WARN(
        get_logger(),
        "Camera model does not match user parameter. Please modify "
        "the value of the parameter 'general.camera_model' to 'zedxhdrmax'");
    }
  }

  RCLCPP_INFO_STREAM(
    get_logger(), " * Camera Model  -> "
      << sl::toString(mCamRealModel).c_str());
  fitExposureTimeToCamera();
  mCamSerialNumber = camInfo.serial_number;
  RCLCPP_INFO_STREAM(get_logger(), " * Serial Number -> " << mCamSerialNumber);

  // ----> Update HW ID
  std::string hw_id = std::string("Stereolabs ");
  hw_id += sl::toString(mCamRealModel).c_str();
  hw_id += " - '" + mCameraName + "'" + " - S/N: " + std::to_string(mCamSerialNumber);
  mDiagUpdater.setHardwareID(hw_id);
  mDiagUpdater.force_update();
  // <---- Update HW ID

  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Focal Length\t-> "
      << camInfo.camera_configuration.calibration_parameters
      .left_cam.focal_length_metric
      << " mm");

  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Input\t-> "
      << sl::toString(mZed->getCameraInformation().input_type).c_str());
  if (mSvoMode) {
    RCLCPP_INFO(
      get_logger(), " * SVO resolution -> %dx%d",
      mZed->getCameraInformation().camera_configuration.resolution.width,
      mZed->getCameraInformation().camera_configuration.resolution.height);
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * SVO framerate\t -> "
        << (mZed->getCameraInformation().camera_configuration.fps));
  }

  // Firmwares
  if (!mSvoMode) {
    mCamFwVersion = camInfo.camera_configuration.firmware_version;

    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Camera FW Version  -> " << mCamFwVersion);
    if (!sl_tools::isZED(mCamRealModel)) {
      mSensFwVersion = camInfo.sensors_configuration.firmware_version;
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Sensors FW Version -> " << mSensFwVersion);

      // Hardware IMU output data rate, used to decimate the drained IMU FIFO
      // down to the requested `sensors.sensors_pub_rate`.
      mImuOdr = camInfo.sensors_configuration.gyroscope_parameters.sampling_rate;
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * IMU sampling rate  -> " << mImuOdr << " Hz");
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * IMU ranges       -> accelerometer +/-"
          << camInfo.sensors_configuration.accelerometer_parameters.range.y << " "
          << sl::toString(
          camInfo.sensors_configuration.accelerometer_parameters.sensor_unit).c_str()
          << ", gyroscope +/-" << camInfo.sensors_configuration.gyroscope_parameters.range.y << " "
          << sl::toString(camInfo.sensors_configuration.gyroscope_parameters.sensor_unit).c_str());
    }
  }

  // Camera/IMU transform
  if (!sl_tools::isZED(mCamRealModel)) {
    mSlCamImuTransf = camInfo.sensors_configuration.camera_imu_transform;

    DEBUG_SENS("Camera-IMU Transform:\n%s", mSlCamImuTransf.getInfos().c_str());
  }

  mCamWidth = camInfo.camera_configuration.resolution.width;
  mCamHeight = camInfo.camera_configuration.resolution.height;

  RCLCPP_INFO_STREAM(
    get_logger(), " * Camera grab size -> "
      << mCamWidth << "x" << mCamHeight);

  int pub_w = static_cast<int>(std::round(mCamWidth / mCustomDownscaleFactor));
  int pub_h = static_cast<int>(std::round(mCamHeight / mCustomDownscaleFactor));
  mMatResol = sl::Resolution(pub_w, pub_h);

  RCLCPP_INFO_STREAM(
    get_logger(), " * Color/Depth publishing size -> "
      << mMatResol.width << "x" << mMatResol.height);
  // <---- Camera information

  // ----> Point Cloud resolution
  int pc_w = 0, pc_h = 0;
  switch (mPcResolution) {
    case PcRes::PUB: // Same as image and depth map
      pc_w = pub_w;
      pc_h = pub_h;
      break;
    case PcRes::FULL:
      pc_w = NEURAL_W;
      pc_h = NEURAL_H;
      break;
    case PcRes::COMPACT:
      pc_w = NEURAL_W / 2;
      pc_h = NEURAL_H / 2;
      break;
    case PcRes::REDUCED:
      pc_w = NEURAL_W / 4;
      pc_h = NEURAL_H / 4;
      break;
  }
  mPcResol = sl::Resolution(pc_w, pc_h);

  RCLCPP_INFO_STREAM(
    get_logger(), " * Point Cloud publishing size -> "
      << mPcResol.width << "x" << mPcResol.height);
  // <---- Point Cloud resolution1


  // ----> Set Region of Interest
  if (!mDepthDisabled) {
    if (mAutoRoiEnabled) {
      RCLCPP_INFO(get_logger(), "=== Enabling Automatic ROI ===");

      sl::RegionOfInterestParameters roi_param;
      roi_param.depth_far_threshold_meters = mRoiDepthFarThresh;
      roi_param.image_height_ratio_cutoff = mRoiImgHeightRationCutOff;
      roi_param.auto_apply_module = mRoiModules;

      sl::ERROR_CODE err = mZed->startRegionOfInterestAutoDetection(roi_param);
      if (err != sl::ERROR_CODE::SUCCESS) {
        RCLCPP_WARN_STREAM(
          get_logger(),
          " * Error while starting automatic ROI generation: "
            << sl::toString(err).c_str());
      } else {
        RCLCPP_INFO(
          get_logger(),
          " * Automatic Region of Interest generation started.");
      }
    } else if (!mRoyPolyParam.empty()) {
      RCLCPP_INFO(get_logger(), "=== Setting Manual ROI ===");
      sl::Resolution resol(mCamWidth, mCamHeight);
      std::vector<sl::float2> sl_poly;

      DEBUG_ROI("Parse ROI Polygon parameter");
      std::string poly_str = parseRoiPoly(mRoyPolyParam, sl_poly);
      DEBUG_STREAM_ROI("Parsed ROI Polygon: " << poly_str);
      DEBUG_STREAM_ROI(" * Polygon size: " << sl_poly.size());

      DEBUG_ROI("Create ROI Mask mat");
      sl::Mat roi_mask(resol, sl::MAT_TYPE::U8_C1, sl::MEM::CPU);

      // Create ROI mask
      DEBUG_ROI("Generate ROI Mask");
      if (!sl_tools::generateROI(sl_poly, roi_mask)) {
        RCLCPP_WARN(
          get_logger(),
          " * Error generating the manual region of interest image mask.");
      } else {
        DEBUG_ROI("Enable ROI");
        sl::ERROR_CODE err = mZed->setRegionOfInterest(roi_mask, mRoiModules);
        DEBUG_ROI("ROI Enabled");
        if (err != sl::ERROR_CODE::SUCCESS) {
          RCLCPP_WARN_STREAM(
            get_logger(),
            " * Error while setting ZED SDK manual region of interest: "
              << sl::toString(err).c_str());
        } else {
          RCLCPP_INFO(
            get_logger(),
            " * Manual Region of Interest correctly set.");
          mManualRoiEnabled = true;
          mManualRoiMask.clone(roi_mask);
          mManualRoiModules = mRoiModules;
        }
      }
    }
  }
  // <---- Set Region of Interest

  // ----> Log the default camera settings
  // Debug only: a setting that the camera does not report is logged, it never
  // stops the node
  if (_debugCamCtrl && !mSvoMode) {
    using VS = sl::VIDEO_SETTINGS;
    const bool zedx = sl_tools::isZEDX(mCamRealModel);

    std::vector<VS> settings;
    if (!zedx) {
      settings = {VS::BRIGHTNESS, VS::CONTRAST, VS::HUE};
    }
    settings.insert(
      settings.end(),
      {VS::SATURATION, VS::SHARPNESS, VS::GAMMA, VS::AEC_AGC, VS::EXPOSURE, VS::GAIN,
        VS::WHITEBALANCE_AUTO, VS::WHITEBALANCE_TEMPERATURE});
    if (zedx) {
      settings.insert(
        settings.end(), {VS::EXPOSURE_TIME, VS::ANALOG_GAIN, VS::DIGITAL_GAIN});
      if (!mStreamMode) {
        settings.insert(settings.end(), {VS::EXPOSURE_COMPENSATION, VS::DENOISING});
      }
    }

    for (const auto setting : settings) {
      int value = 0;
      const sl::ERROR_CODE err = mZed->getCameraSettings(setting, value);
      if (err == sl::ERROR_CODE::SUCCESS) {
        DEBUG_STREAM_CTRL("Default value for " << sl::toString(setting).c_str() << ": " << value);
      } else {
        DEBUG_STREAM_CTRL(
          "Default value for " << sl::toString(setting).c_str()
                               << " not available: " << sl::toString(err).c_str());
      }
    }

    if (zedx) {
      for (const auto setting :
        {VS::AUTO_EXPOSURE_TIME_RANGE, VS::AUTO_ANALOG_GAIN_RANGE, VS::AUTO_DIGITAL_GAIN_RANGE})
      {
        int value_min = 0;
        int value_max = 0;
        const sl::ERROR_CODE err = mZed->getCameraSettings(setting, value_min, value_max);
        if (err == sl::ERROR_CODE::SUCCESS) {
          DEBUG_STREAM_CTRL(
            "Default value for " << sl::toString(setting).c_str() << ": [" << value_min << ","
                                 << value_max << "]");
        } else {
          DEBUG_STREAM_CTRL(
            "Default value for " << sl::toString(setting).c_str()
                                 << " not available: " << sl::toString(err).c_str());
        }
      }
    }
  }
  // <---- Log the default camera settings

  // ----> Camera Info messages
  mLeftCamInfoMsg = std::make_shared<sensor_msgs::msg::CameraInfo>();
  mLeftCamInfoRawMsg = std::make_shared<sensor_msgs::msg::CameraInfo>();
  mRightCamInfoMsg = std::make_shared<sensor_msgs::msg::CameraInfo>();
  mRightCamInfoRawMsg = std::make_shared<sensor_msgs::msg::CameraInfo>();

  setTFCoordFrameNames();  // Requires mZedRealCamModel available only after
                           // camera opening

  fillCamInfo(
    mZed, mLeftCamInfoMsg, mRightCamInfoMsg, mLeftCamOptFrameId,
    mRightCamOptFrameId);
  fillCamInfo(
    mZed, mLeftCamInfoRawMsg, mRightCamInfoRawMsg, mLeftCamOptFrameId,
    mRightCamOptFrameId, true);
  // <---- Camera Info messages

  initPublishers();  // Requires mZedRealCamModel available only after camera
                     // opening
  initSubscribers();

  // Disable AEC_AGC and Auto Whitebalance to trigger it if user set it to
  // automatic
  if (!mSvoMode && (!mSimMode || SIM_VIDEO_SETTINGS)) {
    mZed->setCameraSettings(sl::VIDEO_SETTINGS::AEC_AGC, 0);
    // The white balance is fixed on the ZED X HDR cameras: the ZED SDK warns if it is set
    if (!sl_tools::isZEDXHDR(mCamRealModel)) {
      mZed->setCameraSettings(sl::VIDEO_SETTINGS::WHITEBALANCE_AUTO, 0);
    }

    // Lock on Positional Tracking mutex to avoid race conditions
    std::lock_guard<std::mutex> lock(mPtMutex);

    // Force parameters with a dummy grab
    mZed->grab();
  }

  // Initialialized timestamp to avoid wrong initial data
  // ----> Timestamp
  if (mSvoMode) {
    if (mUseSvoTimestamp) {
      mFrameTimestamp = sl_tools::slTime2Ros(getFrameSdkTimestamp());

      DEBUG_COMM("=========================================================*");
      DEBUG_STREAM_COMM("SVO Timestamp\t\t" << mFrameTimestamp.nanoseconds() << " nsec");
      DEBUG_STREAM_COMM(
        "Current Timestamp\t" <<
          sl_tools::slTime2Ros(
          mZed->getTimestamp(
            sl::TIME_REFERENCE::CURRENT)).nanoseconds() << " nsec");
      DEBUG_COMM("=========================================================*");
    } else {
      mFrameTimestamp =
        sl_tools::slTime2Ros(mZed->getTimestamp(sl::TIME_REFERENCE::CURRENT));
    }
  } else if (mSimMode) {
    if (mUseSimTime) {
      mFrameTimestamp = get_clock()->now();
    } else {
      mFrameTimestamp =
        sl_tools::slTime2Ros(mZed->getTimestamp(sl::TIME_REFERENCE::IMAGE));
    }
  } else {
    mFrameTimestamp = sl_tools::slTime2Ros(getFrameSdkTimestamp());
  }
  // <---- Timestamp

  // ----> Initialize Diagnostic statistics
  mElabPeriodMean_sec = std::make_unique<sl_tools::WinAvg>(mCamGrabFrameRate);
  mGrabPeriodMean_sec = std::make_unique<sl_tools::WinAvg>(mCamGrabFrameRate);
  mVideoDepthPeriodMean_sec =
    std::make_unique<sl_tools::WinAvg>(mCamGrabFrameRate);
  mVideoDepthElabMean_sec =
    std::make_unique<sl_tools::WinAvg>(mCamGrabFrameRate);
  mPcPeriodMean_sec = std::make_unique<sl_tools::WinAvg>(mCamGrabFrameRate);
  mPcProcMean_sec = std::make_unique<sl_tools::WinAvg>(mCamGrabFrameRate);
  mObjDetPeriodMean_sec = std::make_unique<sl_tools::WinAvg>(mCamGrabFrameRate);
  mObjDetElabMean_sec = std::make_unique<sl_tools::WinAvg>(mCamGrabFrameRate);
  mBodyTrkPeriodMean_sec =
    std::make_unique<sl_tools::WinAvg>(mCamGrabFrameRate);
  mBodyTrkElabMean_sec = std::make_unique<sl_tools::WinAvg>(mCamGrabFrameRate);
  mImuPeriodMean_sec = std::make_unique<sl_tools::WinAvg>(20);
  mBaroPeriodMean_sec = std::make_unique<sl_tools::WinAvg>(20);
  mMagPeriodMean_sec = std::make_unique<sl_tools::WinAvg>(20);
  mPubFusedCloudPeriodMean_sec = std::make_unique<sl_tools::WinAvg>(mPcPubRate);
  mPubOdomTF_sec = std::make_unique<sl_tools::WinAvg>(mSensPubRate);
  mPubPoseTF_sec = std::make_unique<sl_tools::WinAvg>(mSensPubRate);
  mPubImuTF_sec = std::make_unique<sl_tools::WinAvg>(mSensPubRate);
  mGnssFix_sec = std::make_unique<sl_tools::WinAvg>(10);
  // <---- Initialize Diagnostic statistics

  if (mGnssFusionEnabled) {
    DEBUG_GNSS("Initialize Fusion module");

    // ----> Retrieve GNSS to ZED transform
    RCLCPP_INFO(get_logger(), "=== Initialize GNSS Offset ===");
    if (!mGnss2BaseTransfValid) {
      getGnss2BaseTransform();
    }

    mGnssAntennaPose[0] = mGnss2BaseTransf.getOrigin().x();
    mGnssAntennaPose[1] = mGnss2BaseTransf.getOrigin().y();
    mGnssAntennaPose[2] = mGnss2BaseTransf.getOrigin().z();
    // <---- Retrieve GNSS to ZED transform

    // ----> Initialize Fusion module

    // Fusion parameters
    mFusionInitParams.coordinate_system = ROS_COORDINATE_SYSTEM;
    mFusionInitParams.coordinate_units = ROS_MEAS_UNITS;
    mFusionInitParams.verbose = mVerbose != 0;
    mFusionInitParams.output_performance_metrics = true;
    mFusionInitParams.timeout_period_number = 20;

    // Fusion initialization
    sl::FUSION_ERROR_CODE fus_err = mFusion.init(mFusionInitParams);
    if (fus_err != sl::FUSION_ERROR_CODE::SUCCESS) {
      RCLCPP_ERROR_STREAM(
        get_logger(), "Error initializing the Fusion module: "
          << sl::toString(fus_err).c_str()
          << ".");
      throw sl_tools::NodeFatalError("The GNSS fusion cannot start");
    }
    DEBUG_GNSS(" Fusion params OK");

    mFusionConfig = std::make_shared<sl::FusionConfiguration>();

    if (mSimMode) {
      // TODO(Walter) Modify when support for streaming input is added in the
      // SDK mFusionConfig->input_type.setFromStream(mSimAddr, mSimPort);
      mFusionConfig->input_type.setFromSerialNumber(mCamSerialNumber);
      mFusionConfig->communication_parameters.setForSharedMemory();
    } else if (mSvoMode) {
      mFusionConfig->input_type.setFromSVOFile(mSvoFilepath.c_str());
      mFusionConfig->communication_parameters.setForSharedMemory();
    } else {
      mFusionConfig->input_type.setFromSerialNumber(mCamSerialNumber);
      mFusionConfig->communication_parameters.setForSharedMemory();
    }
    mFusionConfig->serial_number = mCamSerialNumber;
    mFusionConfig->pose = sl::Transform::identity();

    DEBUG_GNSS(" Fusion communication params OK");

    // Camera identifier
    mCamUuid.sn = mCamSerialNumber;

    // Enable camera publishing to Fusion
    sl::ERROR_CODE pub_err = mZed->startPublishing(mFusionConfig->communication_parameters);
    if (pub_err != sl::ERROR_CODE::SUCCESS) {
      RCLCPP_ERROR_STREAM(
        get_logger(), "Error initializing the Fusion module: the camera cannot send its data ("
          << sl::toString(pub_err).c_str() << ").");
      throw sl_tools::NodeFatalError("The GNSS fusion cannot start");
    }
    DEBUG_GNSS(" Camera publishing OK");

    // Fusion subscribe to camera data
    fus_err = mFusion.subscribe(
      mCamUuid, mFusionConfig->communication_parameters, mFusionConfig->pose);
    if (fus_err != sl::FUSION_ERROR_CODE::SUCCESS) {
      RCLCPP_ERROR_STREAM(
        get_logger(), "Error initializing the Fusion module: "
          << sl::toString(fus_err).c_str());
      throw sl_tools::NodeFatalError("The GNSS fusion cannot start");
    }
    DEBUG_GNSS(" Fusion subscribing OK");
    DEBUG_GNSS("Fusion module ready");
    // <---- Initialize Fusion module
  }

  // Prepare the CUDA transport before starting the threads that use it
  initCudaBufferTransport();

  // Init and start threads
  initThreads();

  return true;
}  // namespace stereolabs

void ZedCamera::closeCamera()
{
  std::lock_guard<std::mutex> lock(mCloseCameraMutex);
  if (mZed == nullptr) {
    return;
  }

  RCLCPP_INFO(get_logger(), "=== CLOSING CAMERA ===");

  if (mPosTrackingStarted && !mAreaMemoryFilePath.empty() &&
    mSaveAreaMemoryOnClosing)
  {
    DEBUG_STREAM_COMM("Saving area memory on: " << mAreaMemoryFilePath);
    saveAreaMemoryFile(mAreaMemoryFilePath);
    DEBUG_STREAM_COMM("Saved area memory on: " << mAreaMemoryFilePath);
  }

  resetCudaBufferTransport();

  mZed->close();
  mZed.reset();
  RCLCPP_INFO(get_logger(), "=== CAMERA CLOSED ===");
}

void ZedCamera::initThreads()
{
  // Start Heartbeat timer
  startHeartbeatTimer();

  // ----> Start CMOS Temperatures thread
  if (!mSimMode && !sl_tools::isZED(mCamRealModel) &&
    !sl_tools::isZEDM(mCamRealModel))
  {
    startTempPubTimer();
  }
  // <---- Start CMOS Temperatures thread

  // ----> Start Sensors thread if not sync
  if (!mSensCameraSync && !sl_tools::isZED(mCamRealModel)) {
    mSensThread = std::thread(&ZedCamera::threadFunc_pubSensorsData, this);
  }
  // <---- Start Sensors thread if not sync

  // ----> Start Video/Depth thread
  mVdDataReady = false;
  mVdThread = std::thread(&ZedCamera::threadFunc_videoDepthElab, this);
  // <---- Start Video/Depth thread

  // ----> Start Pointcloud thread
  if (!mDepthDisabled) {
    mPcDataReady = false;
    mPcThread = std::thread(&ZedCamera::threadFunc_pointcloudElab, this);
  }
  // <---- Start Pointcloud thread

  // Start grab thread
  mGrabThread = std::thread(&ZedCamera::threadFunc_zedGrab, this);
}

void ZedCamera::startHeartbeatTimer()
{
  if (mHeartbeatTimer != nullptr) {
    mHeartbeatTimer->cancel();
  }

  std::chrono::milliseconds pubPeriod_msec(HEARTBEAT_INTERVAL_MS);
  mHeartbeatTimer = create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(pubPeriod_msec),
    std::bind(&ZedCamera::callback_pubHeartbeat, this));
}

void ZedCamera::startTempPubTimer()
{
  if (mTempPubTimer != nullptr) {
    mTempPubTimer->cancel();
  }

  std::chrono::milliseconds pubPeriod_msec(TEMP_PUB_INTERVAL_MS);
  mTempPubTimer = create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(pubPeriod_msec),
    std::bind(&ZedCamera::callback_pubTemp, this));
}

void ZedCamera::startFusedPcTimer(double fusedPcRate)
{
  if (mFusedPcTimer != nullptr) {
    mFusedPcTimer->cancel();
  }

  if (fusedPcRate <= 0.0) {
    return;
  }

  std::chrono::milliseconds pubPeriod_msec(
    static_cast<int>(1000.0 / fusedPcRate));
  mFusedPcTimer = create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(pubPeriod_msec),
    std::bind(&ZedCamera::callback_pubFusedPc, this));
}

void ZedCamera::startPathPubTimer(double pathTimerRate)
{
  if (mPathTimer != nullptr) {
    mPathTimer->cancel();
  }

  DEBUG_PT("Starting path pub. timer");

  if (pathTimerRate > 0) {
    std::chrono::milliseconds pubPeriod_msec(
      static_cast<int>(1000.0 / (pathTimerRate)));
    mPathTimer = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(pubPeriod_msec),
      std::bind(&ZedCamera::callback_pubPaths, this));

    std::lock_guard<std::mutex> lock(mPathMutex);
    if (mOdomPath.size() == 0 && mPosePath.size() == 0) {
      if (mPathMaxCount != -1) {
        DEBUG_STREAM_PT("Path vectors reserved " << mPathMaxCount << " poses.");
        mOdomPath.reserve(mPathMaxCount);
        mPosePath.reserve(mPathMaxCount);

        DEBUG_STREAM_PT(
          "Path vector sizes: " << mOdomPath.size() << " "
                                << mPosePath.size());
      }
    }
  } else {
    clearPaths();
    mPathTimer->cancel();
    RCLCPP_INFO_STREAM(
      get_logger(), "Path topics not published -> Pub. rate: "
        << pathTimerRate << " Hz");
  }
}

void ZedCamera::clearPaths()
{
  std::lock_guard<std::mutex> lock(mPathMutex);
  mOdomPath.clear();
  mPosePath.clear();
  // The poses of the previous tracking session must not be added again
  mPathPosesValid = false;
}

bool ZedCamera::startPosTracking()
{
  std::lock_guard<std::mutex> lock(mPtMutex);
  return startPosTrackingLocked();
}

bool ZedCamera::startPosTrackingLocked()
{
  // Caller must hold mPtMutex.

  // The callbacks that feed the positional tracking or the fusion (motion
  // prior, GNSS fix, geo conversions) run in the default callback group, while
  // the restart can run in the grab thread or in the module services group:
  // they skip or wait for the restart
  std::lock_guard<std::mutex> restart_lock(mPtRestartMutex);

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 52
  // With ZED SDK v5.2 we can use Positional Tracking `GEN_3` even if depth is
  // disabled
  if (mDepthDisabled && mPosTrkMode != sl::POSITIONAL_TRACKING_MODE::GEN_3) {
#else
  if (mDepthDisabled) {
#endif
    RCLCPP_WARN(
      get_logger(),
      "Cannot start Positional Tracking if Depth processing is "
      "disabled (except for GEN_3 mode).");
    return false;
  }


  if (mZed && mZed->isPositionalTrackingEnabled()) {
    if (!mAreaMemoryFilePath.empty() && mSaveAreaMemoryOnClosing) {
      // ----> Safe disablePositionalTracking
      {
        std::lock_guard<std::mutex> grab_lock(mGrabMutex);
        mZed->disablePositionalTracking(mAreaMemoryFilePath.c_str());
      }
      // <---- Safe disablePositionalTracking
      RCLCPP_INFO(
        get_logger(),
        "Area memory updated before restarting the Positional "
        "Tracking module.");
    } else {
      // ----> Safe disablePositionalTracking
      {
        std::lock_guard<std::mutex> grab_lock(mGrabMutex);
        mZed->disablePositionalTracking();
      }
      // <---- Safe disablePositionalTracking
    }
  }


  RCLCPP_INFO(get_logger(), "=== Starting Positional Tracking ===");

  RCLCPP_INFO(get_logger(), " * Waiting for valid static transformations...");

  bool transformOk = false;
  mPosTrackingReady = false;
  mGnssInitGood = false;

  // After a camera reboot, restart from the last valid pose instead of the
  // initial one
  std::vector<double> start_pose = mInitialBasePose;
  if (mRebootPoseRestore) {
    double roll, pitch, yaw;
    tf2::Matrix3x3(mRebootMap2BaseTransf.getRotation()).getRPY(roll, pitch, yaw);
    const tf2::Vector3 & orig = mRebootMap2BaseTransf.getOrigin();
    start_pose = {orig.x(), orig.y(), orig.z(), roll, pitch, yaw};
  }

  // Wait for the camera static transforms, published by another node (usually
  // the Robot State Publisher). The deadline uses the steady clock: with
  // `use_sim_time` the ROS clock can be stopped, and a ROS-clock timeout would
  // never expire. The wait is done only once: if the transforms were not
  // available the first time, a restart of the module (service call, SVO loop)
  // must not block the caller again.
  constexpr double STATIC_TF_TIMEOUT_SEC = 10.0;
  const auto waitStart = std::chrono::steady_clock::now();
  double elapsed_sec = 0.0;

  while (true) {
    // The static transform lookups do not block
    transformOk =
      setPose(
      start_pose[0], start_pose[1], start_pose[2],
      start_pose[3], start_pose[4],
      start_pose[5]);

    elapsed_sec = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - waitStart).count();

    if (transformOk) {
      DEBUG_STREAM_PT(
        "Time required to get valid static transforms: "
          << elapsed_sec << " sec");
      break;
    }

    // Do not keep a node that is stopping waiting
    if (!rclcpp::ok() || mThreadStop) {
      DEBUG_PT("Node stopping: Positional Tracking not started");
      return false;
    }

    if (mStaticTfWaitExpired || elapsed_sec > STATIC_TF_TIMEOUT_SEC) {
      if (!mStaticTfWaitExpired) {
        RCLCPP_WARN(
          get_logger(),
          " !!! Failed to get the camera static transforms in %g sec. Is the "
          "'ROBOT STATE PUBLISHER' node correctly working?",
          STATIC_TF_TIMEOUT_SEC);
      }
      mStaticTfWaitExpired = true;
      break;
    }

    rclcpp::sleep_for(50ms);
  }

  // Without the transform to the base frame the pose cannot be referred to
  // it: see `selectPoseFrame`
  if (mPoseFrame != PoseFrame::BASE) {
    RCLCPP_WARN(
      get_logger(),
      " * Starting Positional Tracking without the transform from '%s' to "
      "the camera. Until it is available the pose and the odometry are "
      "referred to the camera center '%s', and the TF '%s' -> '%s' is not "
      "published.",
      mBaseFrameId.c_str(), mCenterFrameId.c_str(), mOdomFrameId.c_str(),
      mBaseFrameId.c_str());
  }

  if (mRebootPoseRestore) {
    // `setPose` reset the transforms: keep the odometry continuous as well
    mOdom2BaseTransf = mRebootOdom2BaseTransf;
    mMap2BaseTransf = mRebootMap2BaseTransf;
    mMap2OdomTransf = mMap2BaseTransf * mOdom2BaseTransf.inverse();
    RCLCPP_INFO(
      get_logger(),
      " * Restarting from the last valid pose before the camera reboot: [%.3f,%.3f,%.3f] m, yaw %.1f deg",
      start_pose[0], start_pose[1], start_pose[2], start_pose[5] * RAD2DEG);
  }

  RCLCPP_INFO(
    get_logger(),
    "Initial ZED left camera pose (ZED pos. tracking): ");
  RCLCPP_INFO(
    get_logger(), " * T: [%g,%g,%g]", mInitialPoseSl.getTranslation().x,
    mInitialPoseSl.getTranslation().y, mInitialPoseSl.getTranslation().z);
  RCLCPP_INFO(
    get_logger(), " * Q: [%g,%g,%g,%g]", mInitialPoseSl.getOrientation().ox,
    mInitialPoseSl.getOrientation().oy, mInitialPoseSl.getOrientation().oz,
    mInitialPoseSl.getOrientation().ow);

  // Tracking parameters
  sl::PositionalTrackingParameters ptParams;

  mPoseSmoothing = false;    // Always false. Pose Smoothing is to be enabled
                             // only for VR/AR applications

  ptParams.enable_pose_smoothing = mPoseSmoothing;
  ptParams.enable_area_memory = mAreaMemory;
  // The file can have been created since the start-up, e.g. saved on closing
  // the camera for a reboot
  if (!mAreaMemoryFilePath.empty()) {
    mAreaFileExists = std::filesystem::exists(mAreaMemoryFilePath);
  }
  ptParams.area_file_path =
    (mAreaFileExists ? mAreaMemoryFilePath.c_str() : "");
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
  ptParams.enable_localization_only = mLocalizationOnly;
#else
  if (mLocalizationOnly) {
    RCLCPP_WARN(
      get_logger(),
      "'pos_tracking.enable_localization_only' requires ZED SDK >= 5.1: ignored.");
  }
#endif
  ptParams.enable_imu_fusion = mImuFusion;
  ptParams.initial_world_transform = mInitialPoseSl;
  // A pose restored after a reboot is already aligned to the floor (it is saved
  // only once the floor was found): aligning again would override it
  ptParams.set_floor_as_origin = mFloorAlignment && !mRebootPoseRestore;
  ptParams.depth_min_range = mPosTrackDepthMinRange;
  ptParams.set_as_static = mSetAsStatic;
  ptParams.set_gravity_as_origin = mSetGravityAsOrigin;
  ptParams.mode = mPosTrkMode;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
  ptParams.compute_preference = mPosTrkComputePref;
#endif

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
  if (mPosTrkMode == sl::POSITIONAL_TRACKING_MODE::GEN_3) {
    ptParams.enable_2d_ground_mode = mTwoDMode;
  } else {
    ptParams.enable_2d_ground_mode = false;
  }
#endif

  if (_debugPosTracking) {
    DEBUG_PT(" * Positional Tracking parameters:");
    sl::String json;
    ptParams.encode(json);
    DEBUG_PT(json.c_str());
  }

  // ----> Safe enablePositionalTracking
  sl::ERROR_CODE err;
  {
    std::lock_guard<std::mutex> grab_lock(mGrabMutex);
    err = mZed->enablePositionalTracking(ptParams);

    // Negative error codes are warnings: positional tracking is enabled.
    // E.g. GEN_3 with IMU fusion on an input without high-frequency IMU data
    // (network stream, Isaac Sim) returns SENSORS_DATA_REQUIRED and uses the
    // integrated orientation as a rotation prior (ZED SDK >= 5.4.1).
    if (err < sl::ERROR_CODE::SUCCESS) {
      RCLCPP_WARN(
        get_logger(), "Pos. Tracking started with a warning: %s",
        sl::toString(err).c_str());
      err = sl::ERROR_CODE::SUCCESS;
    } else if (err != sl::ERROR_CODE::SUCCESS) {
      mPosTrackingStarted = false;
      RCLCPP_WARN(
        get_logger(), "Pos. Tracking not started: %s",
        sl::toString(err).c_str());
      return false;
    }
  }
  // <---- Safe enablePositionalTracking

  DEBUG_PT("Positional Tracking started");

  // ----> Enable Fusion Positional Tracking if required
  if (mGnssFusionEnabled && err == sl::ERROR_CODE::SUCCESS) {
    mMap2UtmTransfValid = false;

    sl::PositionalTrackingFusionParameters fusion_params;
    fusion_params.enable_GNSS_fusion = mGnssFusionEnabled;

    sl::GNSSCalibrationParameters gnss_par;
    gnss_par.target_yaw_uncertainty = mGnssTargetYawUncertainty;
    gnss_par.enable_translation_uncertainty_target =
      mGnssEnableTranslationUncertaintyTarget;
    gnss_par.target_translation_uncertainty = mGnssTargetTranslationUncertainty;
    gnss_par.enable_reinitialization = mGnssEnableReinitialization;
    gnss_par.gnss_vio_reinit_threshold = mGnssVioReinitThreshold;
    gnss_par.enable_rolling_calibration = mGnssEnableRollingCalibration;
    gnss_par.gnss_antenna_position = mGnssAntennaPose;

    DEBUG_STREAM_GNSS(
      "GNSS antenna pose in ZED SDK coordinate: "
        << mGnssAntennaPose[0] << "," << mGnssAntennaPose[1]
        << "," << mGnssAntennaPose[2]);

    fusion_params.gnss_calibration_parameters = gnss_par;

    // ----> Safe enablePositionalTracking/disablePositionalTracking
    {
      std::lock_guard<std::mutex> grab_lock(mGrabMutex);
      sl::FUSION_ERROR_CODE fus_err =
        mFusion.enablePositionalTracking(fusion_params);

      if (fus_err != sl::FUSION_ERROR_CODE::SUCCESS) {
        mPosTrackingStarted = false;
        RCLCPP_WARN(
          get_logger(), "Fusion Pos. Tracking not started: %s",
          sl::toString(fus_err).c_str());
        mZed->disablePositionalTracking();
        return false;
      }
      DEBUG_GNSS("Fusion Positional Tracking started");
    }
    // <---- Safe enablePositionalTracking/disablePositionalTracking
  }
  // <---- Enable Fusion Positional Tracking if required

  mPoseLocked = false;
  mPoseLockCount = 0;
  mPosTrackingStarted = true;
  mRebootPoseRestore = false;

  startPathPubTimer(mPathPubRate);

  return mPosTrackingStarted;
}

bool ZedCamera::saveAreaMemoryFile(const std::string & filePath)
{
  if (!mZed) {
    RCLCPP_WARN(get_logger(), "ZED camera is not initialized");
    return false;
  }

  if (!mAreaMemory) {
    RCLCPP_WARN(
      get_logger(),
      "Failed to save area memory: 'Area Memory was not enabled'");
    return false;
  }

  RCLCPP_INFO_STREAM(get_logger(), "Saving area memory to: '" << filePath << "' ...");
  sl::ERROR_CODE err = mZed->saveAreaMap(filePath.c_str());

  if (err != sl::ERROR_CODE::SUCCESS) {
    RCLCPP_WARN_STREAM(
      get_logger(), "Failed to save area memory: '"
        << sl::toString(err) << "'");
    return false;
  }

  auto export_state = sl::AREA_EXPORTING_STATE::RUNNING;
  while (export_state == sl::AREA_EXPORTING_STATE::RUNNING) {
    export_state = mZed->getAreaExportState();
    sl::sleep_ms(5);
  }

  if (export_state != sl::AREA_EXPORTING_STATE::SUCCESS) {
    RCLCPP_WARN_STREAM(
      get_logger(), "Failed to save area memory: '"
        << sl::toString(export_state) << "'");
    return false;
  }

  RCLCPP_INFO(get_logger(), "... Area memory saved successfully");
  return true;
}

bool ZedCamera::start3dMapping()
{
  DEBUG_MAP("start3dMapping");
  if (mDepthDisabled) {
    RCLCPP_WARN(
      get_logger(),
      "Cannot start 3D Mapping if Depth processing is disabled");
    return false;
  }

  if (mSpatialMappingRunning) {
    RCLCPP_WARN(
      get_logger(),
      "Cannot start 3D Mapping. The module is already running!");
    return false;
  }

  bool required = mMappingEnabled;

  if (!required) {
    return false;
  }

  RCLCPP_INFO_STREAM(get_logger(), "=== Starting Spatial Mapping ===");

  sl::SpatialMappingParameters params;
  params.map_type =
    sl::SpatialMappingParameters::SPATIAL_MAP_TYPE::FUSED_POINT_CLOUD;
  params.use_chunk_only = true;

  sl::SpatialMappingParameters spMapPar;

  float lRes = spMapPar.allowed_resolution.first;
  float hRes = spMapPar.allowed_resolution.second;

  if (mMappingRes < lRes) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "'mapping.resolution' value ("
        << mMappingRes
        << " m) is lower than the allowed resolution "
        "values. Fixed automatically");
    mMappingRes = lRes;
  }
  if (mMappingRes > hRes) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "'mapping.resolution' value ("
        << mMappingRes
        << " m) is higher than the allowed resolution "
        "values. Fixed automatically");
    mMappingRes = hRes;
  }

  params.resolution_meter = mMappingRes;

  float lRng = spMapPar.allowed_range.first;
  float hRng = spMapPar.allowed_range.second;

  if (mMappingRangeMax < 0) {
    mMappingRangeMax =
      sl::SpatialMappingParameters::getRecommendedRange(mMappingRes, *mZed.get());
    RCLCPP_INFO_STREAM(
      get_logger(), "Mapping: max range set to "
        << mMappingRangeMax
        << " m for a resolution of "
        << mMappingRes << " m");
  } else if (mMappingRangeMax < lRng) {
    RCLCPP_WARN_STREAM(
      get_logger(), "'mapping.max_mapping_range_m' value ("
        << mMappingRangeMax
        << " m) is lower than the allowed "
        "resolution values. Fixed "
        "automatically");
    mMappingRangeMax = lRng;
  } else if (mMappingRangeMax > hRng) {
    RCLCPP_WARN_STREAM(
      get_logger(), "'mapping.max_mapping_range_m' value ("
        << mMappingRangeMax
        << " m) is higher than the allowed "
        "resolution values. Fixed "
        "automatically");
    mMappingRangeMax = hRng;
  }

  params.range_meter = mMappingRangeMax;

  sl::ERROR_CODE err = mZed->enableSpatialMapping(params);

  if (err == sl::ERROR_CODE::SUCCESS) {
    if (mPubFusedCloud == nullptr) {
#ifdef FOUND_POINT_CLOUD_TRANSPORT
      mPubFusedCloud = point_cloud_transport::create_publisher(
        shared_from_this(), mPointcloudFusedTopic, mQos.get_rmw_qos_profile(),
        mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(), "Advertised on topic "
          << mPubFusedCloud.getTopic()
          << " @ " << mFusedPcPubRate
          << " Hz");
#else
      mPubFusedCloud = create_publisher<sensor_msgs::msg::PointCloud2>(
        mPointcloudFusedTopic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(), "Advertised on topic "
          << mPubFusedCloud->get_topic_name()
          << " @ " << mFusedPcPubRate
          << " Hz");
#endif
    }

    mSpatialMappingRunning = true;

    startFusedPcTimer(mFusedPcPubRate);

    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Resolution: " << params.resolution_meter << " m");
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Max Mapping Range: " << params.range_meter << " m");
    RCLCPP_INFO_STREAM(
      get_logger(), " * Map point cloud publishing rate: "
        << mFusedPcPubRate << " Hz");

    return true;
  } else {
    mSpatialMappingRunning = false;
    if (mFusedPcTimer) {
      mFusedPcTimer->cancel();
    }

    RCLCPP_WARN(
      get_logger(), "Mapping not activated: %s",
      sl::toString(err).c_str());

    return false;
  }
}

void ZedCamera::stop3dMapping()
{
  if (mFusedPcTimer) {
    mFusedPcTimer->cancel();
  }

  mSpatialMappingRunning = false;
  mMappingEnabled = false;

  {
    // Wait for a fused point cloud extraction in progress
    std::lock_guard<std::mutex> lock(mFusedPcMutex);
    mZed->disableSpatialMapping();
  }

  RCLCPP_INFO(get_logger(), "=== Spatial Mapping stopped ===");
}

bool ZedCamera::startSvoRecording(std::string & errMsg)
{
  sl::RecordingParameters params;

  params.bitrate = mSvoRecBitrate;
  params.compression_mode = mSvoRecCompression;
  params.target_framerate = mSvoRecFramerate;
  params.transcode_streaming_input = mSvoRecTranscode;
  params.video_filename = mSvoRecFilename.c_str();
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  params.encoding_preset = mSvoRecEncodingPreset;
  // AES-256-CTR encryption of the SVO file. The same value must be given as
  // 'svo.decryption_key' to play the recording back. Needs OpenSSL at runtime.
  params.encryption_key = mSvoRecEncryptionKey.c_str();
#endif

  sl::ERROR_CODE err = mZed->enableRecording(params);
  errMsg = sl::toString(err);

  if (err != sl::ERROR_CODE::SUCCESS) {
    RCLCPP_ERROR_STREAM(
      get_logger(),
      "Error starting SVO recording: " << errMsg);
    return false;
  }

  mRecording = true;

  return true;
}

void ZedCamera::stopSvoRecording()
{
  if (mRecording) {
    mRecording = false;
    mZed->disableRecording();
  }
}

void ZedCamera::initTransforms()
{
  // According to REP 105 -> http://www.ros.org/reps/rep-0105.html

  // camera_link <- odom <- map
  //     ^                   |
  //     |                   |
  //     ---------------------

  // ----> Dynamic transforms
  mOdom2BaseTransf.setIdentity();  // broadcasted if `publish_tf` is true
  mMap2OdomTransf.setIdentity();   // broadcasted if `publish_map_tf` is true
  mMap2BaseTransf.setIdentity();   // used internally, but not broadcasted
  mMap2UtmTransf.setIdentity();    // broadcasted if GNSS Fusion is enabled
  // <---- Dynamic transforms
}

bool ZedCamera::getCamera2BaseTransform()
{
  DEBUG_STREAM_TF(
    "Getting static TF from '" << mCenterFrameId.c_str()
                               << "' to '" << mBaseFrameId.c_str()
                               << "'");

  mCamera2BaseTransfValid = false;

  // ----> Static transforms
  // Sensor to Base link
  try {
    // Save the transformation
    geometry_msgs::msg::TransformStamped c2b = mTfBuffer->lookupTransform(
      mCenterFrameId, mBaseFrameId, TIMEZERO_SYS, rclcpp::Duration(0, 0));

    // Get the TF2 transformation
    // tf2::fromMsg(c2b.transform, mCamera2BaseTransf);
    geometry_msgs::msg::Transform in = c2b.transform;
    mCamera2BaseTransf.setOrigin(
      tf2::Vector3(in.translation.x, in.translation.y, in.translation.z));
    // w at the end in the constructor
    mCamera2BaseTransf.setRotation(
      tf2::Quaternion(
        in.rotation.x, in.rotation.y, in.rotation.z, in.rotation.w));

    double roll, pitch, yaw;
    tf2::Matrix3x3(mCamera2BaseTransf.getRotation()).getRPY(roll, pitch, yaw);

    RCLCPP_INFO(
      get_logger(),
      " Static transform Camera Center to Base [%s -> %s]",
      mCenterFrameId.c_str(), mBaseFrameId.c_str());
    RCLCPP_INFO(
      get_logger(), "  * Translation: {%.3f,%.3f,%.3f}",
      mCamera2BaseTransf.getOrigin().x(),
      mCamera2BaseTransf.getOrigin().y(),
      mCamera2BaseTransf.getOrigin().z());
    RCLCPP_INFO(
      get_logger(), "  * Rotation: {%.3f,%.3f,%.3f}", roll * RAD2DEG,
      pitch * RAD2DEG, yaw * RAD2DEG);
  } catch (tf2::TransformException & ex) {
    if (!mCamera2BaseFirstErr) {
      rclcpp::Clock steady_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(
        get_logger(), steady_clock, 1000.0,
        "Transform error: %s", ex.what());
      RCLCPP_WARN_THROTTLE(
        get_logger(), steady_clock, 1000.0,
        "The tf from '%s' to '%s' is not available.",
        mCenterFrameId.c_str(), mBaseFrameId.c_str());
      RCLCPP_WARN_THROTTLE(
        get_logger(), steady_clock, 1000.0,
        "Note: one of the possible cause of the problem is the absence of an "
        "instance "
        "of the `robot_state_publisher` node publishing the correct static "
        "TF transformations "
        "or a modified URDF not correctly reproducing the ZED "
        "TF chain '%s' -> '%s' -> '%s'",
        mBaseFrameId.c_str(), mCenterFrameId.c_str(), mDepthFrameId.c_str());
      mCamera2BaseFirstErr = false;
    }

    mCamera2BaseTransf.setIdentity();
    return false;
  }
  // <---- Static transforms

  mCamera2BaseTransfValid = true;
  return true;
}

bool ZedCamera::getSens2CameraTransform()
{
  DEBUG_STREAM_TF(
    "Getting static TF from '"
      << mDepthFrameId.c_str() << "' to '" << mCenterFrameId.c_str()
      << "'");

  mSensor2CameraTransfValid = false;

  // ----> Static transforms
  // Sensor to Camera Center
  try {
    // Save the transformation
    geometry_msgs::msg::TransformStamped s2c = mTfBuffer->lookupTransform(
      mDepthFrameId, mCenterFrameId, TIMEZERO_SYS, rclcpp::Duration(0, 0));

    // Get the TF2 transformation
    // tf2::fromMsg(s2c.transform, mSensor2CameraTransf);
    geometry_msgs::msg::Transform in = s2c.transform;
    mSensor2CameraTransf.setOrigin(
      tf2::Vector3(in.translation.x, in.translation.y, in.translation.z));
    // w at the end in the constructor
    mSensor2CameraTransf.setRotation(
      tf2::Quaternion(
        in.rotation.x, in.rotation.y, in.rotation.z, in.rotation.w));

    double roll, pitch, yaw;
    tf2::Matrix3x3(mSensor2CameraTransf.getRotation()).getRPY(roll, pitch, yaw);

    RCLCPP_INFO(
      get_logger(),
      " Static transform ref. CMOS Sensor to Camera Center [%s -> %s]",
      mDepthFrameId.c_str(), mCenterFrameId.c_str());
    RCLCPP_INFO(
      get_logger(), "  * Translation: {%.3f,%.3f,%.3f}",
      mSensor2CameraTransf.getOrigin().x(),
      mSensor2CameraTransf.getOrigin().y(),
      mSensor2CameraTransf.getOrigin().z());
    RCLCPP_INFO(
      get_logger(), "  * Rotation: {%.3f,%.3f,%.3f}", roll * RAD2DEG,
      pitch * RAD2DEG, yaw * RAD2DEG);
  } catch (tf2::TransformException & ex) {
    if (!mSensor2CameraTransfFirstErr) {
      rclcpp::Clock steady_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(
        get_logger(), steady_clock, 1000.0,
        "Transform error: %s", ex.what());
      RCLCPP_WARN_THROTTLE(
        get_logger(), steady_clock, 1000.0,
        "The tf from '%s' to '%s' is not available.",
        mDepthFrameId.c_str(), mCenterFrameId.c_str());
      RCLCPP_WARN_THROTTLE(
        get_logger(), steady_clock, 1000.0,
        "Note: one of the possible cause of the problem is the absence of an "
        "instance "
        "of the `robot_state_publisher` node publishing the correct static "
        "TF transformations "
        "or a modified URDF not correctly reproducing the ZED "
        "TF chain '%s' -> '%s' -> '%s'",
        mBaseFrameId.c_str(), mCenterFrameId.c_str(), mDepthFrameId.c_str());
      mSensor2CameraTransfFirstErr = false;
    }

    mSensor2CameraTransf.setIdentity();
    return false;
  }
  // <---- Static transforms

  mSensor2CameraTransfValid = true;
  return true;
}

bool ZedCamera::getSens2BaseTransform()
{
  DEBUG_STREAM_TF(
    "Getting static TF from '" << mDepthFrameId.c_str()
                               << "' to '" << mBaseFrameId.c_str()
                               << "'");

  mSensor2BaseTransfValid = false;

  // ----> Static transforms
  // Sensor to Base link
  try {
    // Save the transformation
    geometry_msgs::msg::TransformStamped s2b = mTfBuffer->lookupTransform(
      mDepthFrameId, mBaseFrameId, TIMEZERO_SYS, rclcpp::Duration(0, 0));

    // Get the TF2 transformation
    // tf2::fromMsg(s2b.transform, mSensor2BaseTransf);
    geometry_msgs::msg::Transform in = s2b.transform;
    mSensor2BaseTransf.setOrigin(
      tf2::Vector3(in.translation.x, in.translation.y, in.translation.z));
    // w at the end in the constructor
    mSensor2BaseTransf.setRotation(
      tf2::Quaternion(
        in.rotation.x, in.rotation.y, in.rotation.z, in.rotation.w));

    double roll, pitch, yaw;
    tf2::Matrix3x3(mSensor2BaseTransf.getRotation()).getRPY(roll, pitch, yaw);

    RCLCPP_INFO(
      get_logger(),
      " Static transform ref. CMOS Sensor to Base [%s -> %s]",
      mDepthFrameId.c_str(), mBaseFrameId.c_str());
    RCLCPP_INFO(
      get_logger(), "  * Translation: {%.3f,%.3f,%.3f}",
      mSensor2BaseTransf.getOrigin().x(),
      mSensor2BaseTransf.getOrigin().y(),
      mSensor2BaseTransf.getOrigin().z());
    RCLCPP_INFO(
      get_logger(), "  * Rotation: {%.3f,%.3f,%.3f}", roll * RAD2DEG,
      pitch * RAD2DEG, yaw * RAD2DEG);
  } catch (tf2::TransformException & ex) {
    if (!mSensor2BaseTransfFirstErr) {
      rclcpp::Clock steady_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(
        get_logger(), steady_clock, 1000.0,
        "Transform error: %s", ex.what());
      RCLCPP_WARN_THROTTLE(
        get_logger(), steady_clock, 1000.0,
        "The tf from '%s' to '%s' is not available.",
        mDepthFrameId.c_str(), mBaseFrameId.c_str());
      RCLCPP_WARN_THROTTLE(
        get_logger(), steady_clock, 1000.0,
        "Note: one of the possible cause of the problem is the absense of an "
        "instance "
        "of the `robot_state_publisher` node publishing the correct static "
        "TF transformations "
        "or a modified URDF not correctly reproducing the ZED "
        "TF chain '%s' -> '%s' -> '%s'",
        mBaseFrameId.c_str(), mCenterFrameId.c_str(), mDepthFrameId.c_str());
      mSensor2BaseTransfFirstErr = false;
    }

    mSensor2BaseTransf.setIdentity();
    return false;
  }

  // <---- Static transforms

  mSensor2BaseTransfValid = true;
  return true;
}

bool ZedCamera::getGnss2BaseTransform()
{
  DEBUG_GNSS(
    "Getting static TF from '%s' to '%s'", mGnssFrameId.c_str(),
    mBaseFrameId.c_str());

  mGnss2BaseTransfValid = false;

  // ----> Static transforms
  // Sensor to Base link
  try {
    // Save the transformation
    geometry_msgs::msg::TransformStamped g2b = mTfBuffer->lookupTransform(
      mGnssFrameId, mBaseFrameId, TIMEZERO_SYS, rclcpp::Duration(1, 0));

    // Get the TF2 transformation
    geometry_msgs::msg::Transform in = g2b.transform;
    mGnss2BaseTransf.setOrigin(
      tf2::Vector3(in.translation.x, in.translation.y, in.translation.z));
    // w at the end in the constructor
    mGnss2BaseTransf.setRotation(
      tf2::Quaternion(
        in.rotation.x, in.rotation.y,
        in.rotation.z, in.rotation.w));

    double roll, pitch, yaw;
    tf2::Matrix3x3(mGnss2BaseTransf.getRotation()).getRPY(roll, pitch, yaw);

    RCLCPP_INFO(
      get_logger(),
      " Static transform GNSS Antenna to Camera Base [%s -> %s]",
      mGnssFrameId.c_str(), mBaseFrameId.c_str());
    RCLCPP_INFO(
      get_logger(), "  * Translation: {%.3f,%.3f,%.3f}",
      mGnss2BaseTransf.getOrigin().x(),
      mGnss2BaseTransf.getOrigin().y(),
      mGnss2BaseTransf.getOrigin().z());
    RCLCPP_INFO(
      get_logger(), "  * Rotation: {%.3f,%.3f,%.3f}", roll * RAD2DEG,
      pitch * RAD2DEG, yaw * RAD2DEG);
  } catch (tf2::TransformException & ex) {
    if (!mGnss2BaseTransfFirstErr) {
      rclcpp::Clock steady_clock(RCL_STEADY_TIME);
      DEBUG_STREAM_THROTTLE_GNSS(1000.0, "Transform error: " << ex.what());
      RCLCPP_WARN_THROTTLE(
        get_logger(), steady_clock, 1000.0,
        "The tf from '%s' to '%s' is not available.",
        mGnssFrameId.c_str(), mBaseFrameId.c_str());
      RCLCPP_WARN_THROTTLE(
        get_logger(), steady_clock, 1000.0,
        "Note: one of the possible cause of the problem is the absense of an "
        "instance "
        "of the `robot_state_publisher` node publishing the correct static "
        "TF transformations "
        "or a modified URDF not correctly reproducing the "
        "TF chain '%s' -> '%s'",
        mBaseFrameId.c_str(), mGnssFrameId.c_str());
      mGnss2BaseTransfFirstErr = false;
    }

    mGnss2BaseTransf.setIdentity();
    return false;
  }
  // <---- Static transforms

  mGnss2BaseTransfValid = true;
  return true;
}

const std::string & ZedCamera::poseFrameId() const
{
  switch (mPoseFrame) {
    case PoseFrame::CENTER:
      return mCenterFrameId;
    case PoseFrame::SENSOR:
      return mDepthFrameId;
    default:
      return mBaseFrameId;
  }
}

void ZedCamera::selectPoseFrame(bool keepOdometry)
{
  // The pose is referred to the base frame. Without the static transform to
  // the base frame (no Robot State Publisher) it is referred to the camera
  // center, the root of the frames that this node publishes; to the left
  // camera frame until that one is known. See also `publishOdomTF`.
  PoseFrame frame = PoseFrame::SENSOR;
  tf2::Transform sens2pose = tf2::Transform::getIdentity();
  if (mSensor2BaseTransfValid) {
    frame = PoseFrame::BASE;
    sens2pose = mSensor2BaseTransf;
  } else if (mSensor2CameraTransfValid) {
    frame = PoseFrame::CENTER;
    sens2pose = mSensor2CameraTransf;
  }

  if (keepOdometry) {
    // Move the integrated odometry to the new frame. The pose in the map
    // frame is computed again at each frame.
    mOdom2BaseTransf = mOdom2BaseTransf * mSensor2PoseTransf.inverse() * sens2pose;
  }
  mSensor2PoseTransf = sens2pose;

  if (frame != mPoseFrame) {
    mPoseFrame = frame;
    if (keepOdometry) {
      RCLCPP_INFO(
        get_logger(),
        " * The pose and the odometry are now referred to '%s'%s.",
        poseFrameId().c_str(),
        frame == PoseFrame::BASE ? ", their TF is published" : "");
    }
  }
}

void ZedCamera::updateStaticTransforms()
{
  if (mSensor2BaseTransfValid && mSensor2CameraTransfValid &&
    mCamera2BaseTransfValid)
  {
    return;
  }

  // Search the missing transforms once per second, not at each frame
  const auto now = std::chrono::steady_clock::now();
  if (now - mLastStaticTfCheck < 1s) {
    return;
  }
  mLastStaticTfCheck = now;

  const bool base = mSensor2BaseTransfValid;
  const bool center = mSensor2CameraTransfValid;

  if (!mSensor2BaseTransfValid) {
    getSens2BaseTransform();
  }

  if (!mSensor2CameraTransfValid) {
    getSens2CameraTransform();
  }

  if (!mCamera2BaseTransfValid) {
    getCamera2BaseTransform();
  }

  if (base != mSensor2BaseTransfValid || center != mSensor2CameraTransfValid) {
    selectPoseFrame(true);
  }
}

bool ZedCamera::setPose(
  float xt, float yt, float zt, float rr, float pr,
  float yr)
{
  initTransforms();

  if (!mSensor2BaseTransfValid) {
    getSens2BaseTransform();
  }

  if (!mSensor2CameraTransfValid) {
    getSens2CameraTransform();
  }

  if (!mCamera2BaseTransfValid) {
    getCamera2BaseTransform();
  }

  // `initTransforms` reset the odometry: nothing to keep
  selectPoseFrame(false);

  // Apply Base to sensor transform
  tf2::Transform initPose;
  tf2::Vector3 origin(xt, yt, zt);
  initPose.setOrigin(origin);
  tf2::Quaternion quat;
  quat.setRPY(rr, pr, yr);
  initPose.setRotation(quat);

  initPose = initPose * mSensor2PoseTransf.inverse();

  // SL pose
  sl::float3 t_vec;
  t_vec[0] = initPose.getOrigin().x();
  t_vec[1] = initPose.getOrigin().y();
  t_vec[2] = initPose.getOrigin().z();

  sl::float4 q_vec;
  q_vec[0] = initPose.getRotation().x();
  q_vec[1] = initPose.getRotation().y();
  q_vec[2] = initPose.getRotation().z();
  q_vec[3] = initPose.getRotation().w();

  sl::Translation trasl(t_vec);
  sl::Orientation orient(q_vec);
  mInitialPoseSl.setTranslation(trasl);
  mInitialPoseSl.setOrientation(orient);

  return mSensor2BaseTransfValid & mSensor2CameraTransfValid &
         mCamera2BaseTransfValid;
}

void ZedCamera::publishImuFrameAndTopic()
{
  if (!mPublishSensImuTransf && !mPublishImuTF) {
    return;
  }

  if (mStaticTfAvailable && mStaticImuTfPublished) {
    DEBUG_ONCE_TF("Static Imu TF and Transient Local message already published");
    return;
  }

  sl::Orientation sl_rot = mSlCamImuTransf.getOrientation();
  sl::Translation sl_tr = mSlCamImuTransf.getTranslation();

  auto cameraImuTransfMgs = std::make_unique<geometry_msgs::msg::TransformStamped>();

  cameraImuTransfMgs->header.stamp = get_clock()->now();

  cameraImuTransfMgs->header.frame_id = mLeftCamFrameId;
  cameraImuTransfMgs->child_frame_id = mImuFrameId;

  cameraImuTransfMgs->transform.rotation.x = sl_rot.ox;
  cameraImuTransfMgs->transform.rotation.y = sl_rot.oy;
  cameraImuTransfMgs->transform.rotation.z = sl_rot.oz;
  cameraImuTransfMgs->transform.rotation.w = sl_rot.ow;

  cameraImuTransfMgs->transform.translation.x = sl_tr.x;
  cameraImuTransfMgs->transform.translation.y = sl_tr.y;
  cameraImuTransfMgs->transform.translation.z = sl_tr.z;

  try {
    if (mPubCamImuTransf) {
      mPubCamImuTransf->publish(std::move(cameraImuTransfMgs));
    }
  } catch (std::system_error & e) {
    DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
  } catch (...) {
    DEBUG_STREAM_COMM("Message publishing generic exception: ");
  }

  // Publish IMU TF as static TF
  if (!mPublishImuTF) {
    // Only the transient local message is required: it is published once too
    mStaticImuTfPublished = true;
    return;
  }

  // ----> Publish TF
  // RCLCPP_INFO(get_logger(), "Broadcasting Camera-IMU TF ");

  geometry_msgs::msg::TransformStamped transformStamped;

  transformStamped.header.stamp =
    get_clock()->now() + rclcpp::Duration(0, mTfOffset * 1e9);

  transformStamped.header.frame_id = mLeftCamFrameId;
  transformStamped.child_frame_id = mImuFrameId;

  transformStamped.transform.rotation.x = sl_rot.ox;
  transformStamped.transform.rotation.y = sl_rot.oy;
  transformStamped.transform.rotation.z = sl_rot.oz;
  transformStamped.transform.rotation.w = sl_rot.ow;

  transformStamped.transform.translation.x = sl_tr.x;
  transformStamped.transform.translation.y = sl_tr.y;
  transformStamped.transform.translation.z = sl_tr.z;

  if (!mStaticTfAvailable) {
    mTfBroadcaster->sendTransform(transformStamped);
    DEBUG_STREAM_TF(
      "Broadcasted new IMU dynamic transform: "
        << transformStamped.header.frame_id << " -> " << transformStamped.child_frame_id);
  } else {
    mStaticTfBroadcaster->sendTransform(transformStamped);
    DEBUG_STREAM_TF(
      "Broadcasted new IMU static transform: "
        << transformStamped.header.frame_id << " -> " << transformStamped.child_frame_id);
  }
  // <---- Publish TF

  // IMU TF publishing diagnostic
  double elapsed_sec = mImuTfFreqTimer.toc();
  mPubImuTF_sec->addValue(elapsed_sec);
  mImuTfFreqTimer.tic();

  // Debug info
  if (_debugTf) {
    double roll, pitch, yaw;
    tf2::Matrix3x3(
      tf2::Quaternion(
        transformStamped.transform.rotation.x,
        transformStamped.transform.rotation.y,
        transformStamped.transform.rotation.z,
        transformStamped.transform.rotation.w))
    .getRPY(roll, pitch, yaw);
    DEBUG_STREAM_TF(
      " - Broadcasted IMU static transform: "
      "TF ["
        << transformStamped.header.frame_id << " -> "
        << transformStamped.child_frame_id << "] Position: ("
        << transformStamped.transform.translation.x << ", "
        << transformStamped.transform.translation.y << ", "
        << transformStamped.transform.translation.z
        << ") - Orientation RPY: (" << roll * RAD2DEG << ", "
        << pitch * RAD2DEG << ", " << yaw * RAD2DEG << ")");
  }

  // At the end
  mStaticImuTfPublished = true;
}

void ZedCamera::threadFunc_zedGrab()
{
  DEBUG_STREAM_COMM("Grab thread started");

  // Set the name of the zedGrab thread for easier identification in
  // system monitors
  pthread_setname_np(pthread_self(), (get_name() + std::string("_zedGrab")).c_str());

  // ----> Advanced thread settings
  if (mChangeThreadSched) {
    DEBUG_STREAM_ADV("Grab thread settings");
    if (_debugAdvanced) {
      int policy;
      sched_param par;
      if (pthread_getschedparam(pthread_self(), &policy, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to get thread policy! - "
            << std::strerror(errno));
      } else {
        DEBUG_STREAM_ADV(
          " * Default GRAB thread (#"
            << pthread_self() << ") settings - Policy: "
            << sl_tools::threadSched2Str(policy).c_str()
            << " - Priority: " << par.sched_priority);
      }
    }

    if (mThreadSchedPolicy == "SCHED_OTHER") {
      sched_param par;
      par.sched_priority = 0;
      if (pthread_setschedparam(pthread_self(), SCHED_OTHER, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to set thread params! - "
            << std::strerror(errno));
      }
    } else if (mThreadSchedPolicy == "SCHED_BATCH") {
      sched_param par;
      par.sched_priority = 0;
      if (pthread_setschedparam(pthread_self(), SCHED_BATCH, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to set thread params! - "
            << std::strerror(errno));
      }
    } else if (mThreadSchedPolicy == "SCHED_FIFO") {
      sched_param par;
      par.sched_priority = mThreadPrioGrab;
      if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to set thread params! - "
            << std::strerror(errno));
      }
    } else if (mThreadSchedPolicy == "SCHED_RR") {
      sched_param par;
      par.sched_priority = mThreadPrioGrab;
      if (pthread_setschedparam(pthread_self(), SCHED_RR, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to set thread params! - "
            << std::strerror(errno));
      }
    } else {
      RCLCPP_WARN_STREAM(
        get_logger(), " ! Failed to set thread params! - Policy not supported");
    }

    if (_debugAdvanced) {
      int policy;
      sched_param par;
      if (pthread_getschedparam(pthread_self(), &policy, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to get thread policy! - "
            << std::strerror(errno));
      } else {
        DEBUG_STREAM_ADV(
          " * New GRAB thread (#"
            << pthread_self() << ") settings - Policy: "
            << sl_tools::threadSched2Str(policy).c_str()
            << " - Priority: " << par.sched_priority);
      }
    }
  }
  // <---- Advanced thread settings

  mFrameCount = 0;

  // ----> Grab Runtime parameters
  mRunParams.enable_depth = false;
  mRunParams.measure3D_reference_frame = sl::REFERENCE_FRAME::CAMERA;
  mRunParams.remove_saturated_areas = mRemoveSatAreas;
  // <---- Grab Runtime parameters

  // ----> Camera disconnection handling
  // A disconnected camera is waited for 'general.camera_timeout_sec' x
  // 'general.camera_max_reconnect' seconds, then the node is stopped
  const int cam_disconn_timeout_sec = mCamTimeoutSec * mMaxReconnectTemp;
  // <---- Camera disconnection handling

  // Infinite grab thread
  while (1) {
    try {
      RCLCPP_INFO_STREAM_ONCE(get_logger(), "=== " << mCameraName << " started ===");

      // ----> Interruption check
      DEBUG_STREAM_GRAB("Grab thread: checking for interruption");
      if (!rclcpp::ok()) {
        mThreadStop = true;
        DEBUG_STREAM_COMM("Ctrl+C received: stopping grab thread");
        break;
      }

      if (mThreadStop) {
        DEBUG_STREAM_COMM("Grab thread stopped");
        break;
      }
      // <---- Interruption check

      if (mSvoMode && mSvoPause) {
        if (!mGrabOnce) {
          rclcpp::sleep_for(100ms);
          continue;
        } else {
          mGrabOnce = false; // Reset the flag and grab once
        }
      }

      if (mUseSimTime && !mClockAvailable) {
        rclcpp::Clock steady_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(
          get_logger(), steady_clock, 5000.0,
          "Waiting for a valid simulation time on the '/clock' topic...");
        rclcpp::sleep_for(1ms);
        continue;
      }

      sl_tools::StopWatch grabElabTimer(get_clock());

      // ----> Apply depth settings
      DEBUG_STREAM_GRAB("Grab thread: applying depth settings");
      applyDepthSettings();
      // Timestamp-sync mode: predictive depth gating. Compute depth only on
      // the grabbed frames we will actually publish (the first of each
      // pub_frame_rate window). This frame's timestamp isn't known before the
      // grab, so predict it from the previous grab timestamp plus one grab
      // period: the capture grid is regular, so this is reliable. Forced true
      // at startup and after a deferred window so a window is never published
      // without depth. This only ever *reduces* enable_depth set by
      // applyDepthSettings, and only when publishing is the only depth user:
      // Object Detection, Body Tracking, Spatial Mapping and the positional
      // tracking modes other than GEN_3 need the depth of every frame.
      bool depth_used_by_modules = mObjDetRunning || mBodyTrkRunning || mSpatialMappingRunning;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 52
      depth_used_by_modules |= mPosTrackingStarted &&
        mPosTrkMode != sl::POSITIONAL_TRACKING_MODE::GEN_3;
#else
      depth_used_by_modules |= mPosTrackingStarted;
#endif
      if (isSyncPubGated() && mRunParams.enable_depth && !depth_used_by_modules) {
        bool want_depth = true;
        if (!mForceDepthNextFrame && mLastGrabTsNs > 0) {
          const int64_t period_ns = static_cast<int64_t>(1.0e9 / mVdPubRate);
          const int64_t grab_ns = static_cast<int64_t>(1.0e9 / mCamGrabFrameRate);
          const int64_t predicted_ns = mLastGrabTsNs + grab_ns;
          want_depth = (predicted_ns / period_ns) != mLastPubBucket;
        }
        mRunParams.enable_depth = want_depth;
      }
      // <---- Apply depth settings

      // ----> Apply video dynamic parameters
      if (!mSvoMode && (!mSimMode || SIM_VIDEO_SETTINGS)) {
        DEBUG_STREAM_GRAB("Grab thread: applying video settings");
        applyVideoSettings();
      }
      // <---- Apply video dynamic parameters

      // ----> Check for Positional Tracking requirement
      DEBUG_STREAM_GRAB(
        "Grab thread: checking Positional Tracking requirement");
      if (isPosTrackingRequired() && !mPosTrackingStarted) {
        if (!startPosTracking()) {
          if (++mPosTrkStartErrCount >= 3) {
            stopOnFatalError("The required Positional Tracking module cannot be enabled");
            break;
          }
        } else {
          mPosTrkStartErrCount = 0;
        }
      }

      if (mGnssFusionEnabled && !mGnssFixValid) {
        rclcpp::Clock steady_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(
          get_logger(), steady_clock, 5000.0,
          " * Waiting for the first valid GNSS fix...");
      }
      // ----> Check for Positional Tracking requirement

      if (!mDepthDisabled) {
        // ----> Check for Spatial Mapping requirement

        DEBUG_STREAM_GRAB("Grab thread: checking Spatial Mapping requirement");
        {
          std::lock_guard<std::mutex> lock(mMappingMutex);
          if (mMappingEnabled && !mSpatialMappingRunning) {
            start3dMapping();
          }
          if (!mMappingEnabled && mSpatialMappingRunning) {
            stop3dMapping();
          }
        }

        // <---- Check for Spatial Mapping requirement

        // ----> Check for Object Detection requirement
        DEBUG_STREAM_GRAB("Grab thread: checking Object Detection requirement");
        {
          std::lock_guard<std::mutex> lock(mObjDetMutex);
          if (mObjDetEnabled && !mObjDetRunning) {
            startObjDetect();
            if (!sl_tools::isObjDetAvailable(mCamRealModel)) {
              mObjDetEnabled = false;
            }
          }
        }
        // ----> Check for Object Detection requirement

        // ----> Check for Body Tracking requirement
        DEBUG_STREAM_GRAB("Grab thread: checking Body Tracking requirement");
        {
          std::lock_guard<std::mutex> lock(mBodyTrkMutex);
          if (mBodyTrkEnabled && !mBodyTrkRunning) {
            startBodyTracking();
            if (!sl_tools::isObjDetAvailable(mCamRealModel)) {
              mBodyTrkEnabled = false;
            }
          }
        }
        // ----> Check for Object Detection requirement
      }

      // ----> Grab freq calculation
      double elapsed_sec = mGrabFreqTimer.toc();
      mGrabPeriodMean_sec->addValue(elapsed_sec);
      mGrabFreqTimer.tic();

      // RCLCPP_INFO_STREAM(get_logger(), "Grab period: "
      // << mGrabPeriodMean_sec->getAvg() / 1e6
      // << " Freq: " << 1e6 / mGrabPeriodMean_usec->getAvg());
      // <---- Grab freq calculation

      // ----> Publish SVO Status information
      if (mSvoMode) {
        publishSvoStatus(mFrameTimestamp.nanoseconds());
      }
      // <---- Publish SVO Status information

      // Lock on Positional Tracking mutex to avoid race conditions
      DEBUG_STREAM_GRAB("Grab thread: locking PT mutex for grab");
      std::lock_guard<std::mutex> lock(mPtMutex);

      // Start processing timer for diagnostic
      grabElabTimer.tic();

      // ZED grab
      DEBUG_STREAM_GRAB("Grab thread: grabbing frame #" << mFrameCount);

      // ----> Params Debug info
      if (_debugGrab) {
        sl::String json;
        mRunParams.encode(json);
        DEBUG_STREAM_GRAB(
          "Grab thread: Grab parameters: " << std::string(json));

        mInitParams.encode(json);
        DEBUG_STREAM_GRAB(
          "Grab thread: Init parameters: " << std::string(json));
      }
      // <---- Params Debug info

      // ----> Safe grab
      {
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 54
        // Before ZED SDK 5.4 the SVO recording is fed by grab() only: read()
        // does not push frames to the encoder, so the SVO file would be empty
        bool recording;
        {
          std::lock_guard<std::mutex> rec_lock(mRecMutex);
          recording = mRecording;
        }
#else
        // Since ZED SDK 5.4 read() also records the SVO
        const bool recording = false;
#endif
        std::lock_guard<std::mutex> grab_lock(mGrabMutex);
        if (recording || isDepthRequired() || isPosTrackingRequired()) {
          DEBUG_STREAM_GRAB("Grab thread: grabbing...");
          mGrabDepthComputed = mRunParams.enable_depth;
          mGrabStatus = mZed->grab(mRunParams);  // Process the full pipeline with depth

        } else {
          DEBUG_GRAB("Grab thread: reading...");
          mGrabDepthComputed = false;
          mGrabStatus = mZed->read();  // Image and sensor data reading with no depth processing
        }
      }
      // <---- Safe grab

      DEBUG_GRAB("Grab thread: frame grabbed");

      // ----> Grab errors?
      // Note: disconnection are automatically handled by the ZED SDK
      if (mGrabStatus != sl::ERROR_CODE::SUCCESS) {
        if (mSvoMode && mGrabStatus == sl::ERROR_CODE::END_OF_SVOFILE_REACHED) {
          // ----> Check SVO status
          if (mSvoLoop) {
            mSvoLoopCount++;
            mZed->setSVOPosition(mSvoFrameStart);
            RCLCPP_WARN_STREAM(
              get_logger(),
              "SVO reached the end and it has been restarted from frame #" << mSvoFrameStart);
            rclcpp::sleep_for(
              std::chrono::microseconds(
                static_cast<int>(mGrabPeriodMean_sec->getAvg() * 1e6)));
            // Only a running positional tracking has a pose to reset: starting
            // it here when it is disabled would block the grab loop waiting for
            // the camera static transforms.
            if (mResetPoseWithSvoLoop && mPosTrackingStarted) {
              RCLCPP_WARN(
                get_logger(),
                " * Camera pose reset to initial conditions.");

              mResetOdomFromSrv = true;
              clearPaths();

              // Restart tracking: mPtMutex is already held by the grab loop
              startPosTrackingLocked();
            }
            continue;
          } else {
            // ----> Stop all the other threads and Timers
            mThreadStop = true;
            if (mPathTimer) {mPathTimer->cancel();}
            if (mFusedPcTimer) {mFusedPcTimer->cancel();}
            if (mTempPubTimer) {mTempPubTimer->cancel();}
            if (mGnssPubCheckTimer) {mGnssPubCheckTimer->cancel();}
            // <---- Stop all the other threads and Timers

            RCLCPP_WARN(get_logger(), "SVO reached the end.");

            // Force SVO status update
            if (!publishSvoStatus(mFrameTimestamp.nanoseconds())) {
              RCLCPP_WARN(get_logger(), "Node stopped. Press Ctrl+C to exit.");
              break;
            } else {
              if (mPubSvoStatus) {
                RCLCPP_WARN_STREAM(
                  get_logger(),
                  "Waiting for SVO status subscribers to unsubscribe. Active subscribers: " <<
                    mPubSvoStatus->get_subscription_count());
              }
              mDiagUpdater.force_update();
              rclcpp::sleep_for(1s);
              continue;
            }
          }
          // <---- Check SVO status
        } else if (mGrabStatus == sl::ERROR_CODE::CAMERA_REBOOTING ||
          mGrabStatus == sl::ERROR_CODE::CAMERA_NOT_DETECTED)
        {
          // The ZED SDK reopens a lost camera by itself: CAMERA_REBOOTING while it
          // does (USB recovery, GMSL restart), CAMERA_NOT_DETECTED when unplugged
          if (mCamDisconn.start()) {
            RCLCPP_ERROR_STREAM(
              get_logger(),
              "Camera disconnected (" << sl::toString(mGrabStatus).c_str()
                                      << "). Waiting up to " << cam_disconn_timeout_sec
                                      << " sec for it to come back...");
          }
          if (mCamDisconn.elapsedSec() > cam_disconn_timeout_sec) {
            stopOnFatalError(
              "The camera did not come back within " + std::to_string(cam_disconn_timeout_sec) +
              " sec ('general.camera_timeout_sec' x 'general.camera_max_reconnect')");
            break;
          }
          rclcpp::sleep_for(1s);
          continue;
        } else if (mGrabStatus == sl::ERROR_CODE::CAMERA_NOT_INITIALIZED ||
          mGrabStatus == sl::ERROR_CODE::FAILURE)
        {
          RCLCPP_ERROR_STREAM(
            get_logger(),
            "Camera issue detected: "
              << sl::toString(mGrabStatus).c_str() << ". Trying to recover the connection...");
          rclcpp::sleep_for(1s);
          continue;
        } else if (mGrabStatus == sl::ERROR_CODE::CORRUPTED_FRAME) {
          rclcpp::Clock steady_clock(RCL_STEADY_TIME);
          RCLCPP_WARN_STREAM_THROTTLE(
            get_logger(), steady_clock, 1000.0,
            "Grab status degraded: "
              << sl::toString(mGrabStatus).c_str());
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
        } else if (mGrabStatus == sl::ERROR_CODE::CONFIGURATION_FALLBACK) {
          // The depth accelerator stopped and the GPU took over: the frame is valid
          mDepthComputeDeviceInUse = mZed->getInitParameters().depth_compute_device;
          RCLCPP_WARN_STREAM(
            get_logger(),
            "The depth now runs on the " << sl::toString(mDepthComputeDeviceInUse).c_str()
                                         << ": see the ZED SDK messages above for the reason.");
          mGrabStatus = sl::ERROR_CODE::SUCCESS;
#endif
        } else {
          // The camera is closed by `deInitNode`, once the data threads have
          // stopped using it
          stopOnFatalError(
            std::string("Critical camera error: ") + sl::toString(mGrabStatus).c_str());
          break;
        }
      }
      // <---- Grab errors?

      if (mCamDisconn.stop()) {
        RCLCPP_INFO(get_logger(), "Camera reconnected.");
      }

      mFrameCount++;
      if (mSvoMode) {
        mSvoFrameId = mZed->getSVOPosition();
        mSvoFrameCount = mZed->getSVONumberOfFrames();

        // ----> Publish Clock if required
        if (mUseSvoTimestamp && mPublishSvoClock) {
          publishClock(mZed->getTimestamp(sl::TIME_REFERENCE::IMAGE));
        }
        // <---- Publish Clock if required
      }

      if (mGnssFusionEnabled) {
        // Process Fusion data
        mFusionStatus = mFusion.process();
        // ----> Fusion errors?
        if (mFusionStatus != sl::FUSION_ERROR_CODE::SUCCESS &&
          mFusionStatus != sl::FUSION_ERROR_CODE::NO_NEW_DATA_AVAILABLE)
        {
          rclcpp::Clock steady_clock(RCL_STEADY_TIME);
          RCLCPP_ERROR_STREAM_THROTTLE(
            get_logger(), steady_clock, 1000.0,
            "Fusion error: " << sl::toString(mFusionStatus).c_str());
        }
        // <---- Fusion errors?
      }

      // ----> Timestamp
      if (mSvoMode) {
        if (mUseSvoTimestamp) {
          mFrameTimestamp = sl_tools::slTime2Ros(getFrameSdkTimestamp());
        } else {
          mFrameTimestamp =
            sl_tools::slTime2Ros(mZed->getTimestamp(sl::TIME_REFERENCE::CURRENT));
        }
      } else if (mSimMode) {
        if (mUseSimTime) {
          mFrameTimestamp = get_clock()->now();
        } else {
          mFrameTimestamp = sl_tools::slTime2Ros(
            mZed->getTimestamp(sl::TIME_REFERENCE::IMAGE));
        }
      } else {
        mFrameTimestamp = sl_tools::slTime2Ros(getFrameSdkTimestamp());
      }
      //DEBUG_STREAM_COMM("Grab timestamp: " << mFrameTimestamp.nanoseconds() << " nsec");
      // <---- Timestamp

      if (mStreamingServerRequired && !mStreamingServerRunning) {
        DEBUG_STR("Streaming server required, but not running");
        startStreamingServer();
      }

      if (!mSimMode) {
        if (mGnssFusionEnabled && mGnssFixNew) {
          mGnssFixNew = false;

          rclcpp::Time real_frame_ts = sl_tools::slTime2Ros(
            mZed->getTimestamp(sl::TIME_REFERENCE::IMAGE));
          DEBUG_STREAM_GNSS(
            "GNSS synced frame ts: "
              << real_frame_ts.nanoseconds() << " nsec");
          float dT_sec = (static_cast<float>(real_frame_ts.nanoseconds()) -
            static_cast<float>(mGnssTimestamp.nanoseconds())) /
            1e9;
          DEBUG_STREAM_GNSS(
            "DeltaT: "
              << dT_sec << " sec [" << std::fixed << std::setprecision(9)
              << static_cast<float>(real_frame_ts.nanoseconds()) / 1e9 << "-"
              << static_cast<float>(mGnssTimestamp.nanoseconds()) / 1e9 << "]");

          if (dT_sec < 0.0) {
            RCLCPP_WARN_STREAM(
              get_logger(),
              "GNSS sensor and ZED Timestamps are not good. dT = " << dT_sec
                                                                   << " sec");
          }
        }
      }

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
      // Refresh the scene illuminance from the camera. This must not live in
      // applyVideoSettings(): that only runs while mCamSettingsDirty is set, so
      // the value would be read once at start-up and then stay frozen for the
      // whole session. Both the health status message and the diagnostic
      // updater read it, so it is refreshed here regardless of subscribers.
      DEBUG_STREAM_GRAB("Grab thread: reading scene illuminance");
      readSceneIlluminance();
#endif

      DEBUG_STREAM_GRAB("Grab thread: reading health status");
      readHealthStatus();

      DEBUG_STREAM_GRAB("Grab thread: publishing health status");
      publishHealthStatus();

      // ----> Check recording status
      DEBUG_STREAM_GRAB("Grab thread: checking recording status");
      {
        std::lock_guard<std::mutex> rec_lock(mRecMutex);
        if (mRecording) {
          mRecStatus = mZed->getRecordingStatus();
          if (mRecStatus.is_recording && !mRecStatus.status) {
            if (++mSvoRecErrCount > 3) {
              rclcpp::Clock steady_clock(RCL_STEADY_TIME);
              RCLCPP_WARN_THROTTLE(
                get_logger(), steady_clock, 1000.0,
                "Error saving frame to SVO");
            }
          } else {
            mSvoRecErrCount = 0;
          }
        }
      }
      // <---- Check recording status

      // Timestamp-sync mode: timestamp-bucket gate. Publish only the first
      // grabbed frame of each pub_frame_rate window, keyed on the synchronized
      // hardware IMAGE timestamp so GMSL-synced cameras pick the same frame
      // and publish in phase. Retrieval happens right here in the grab thread
      // (async_image_retrieval off => the retrieved frame IS this grab), so
      // the selection is deterministic. If a new window arrives whose depth
      // was not computed (a dropped/mispredicted frame), publishing is
      // deferred one grab and depth is forced on the next frame. The point
      // cloud is gated on the same bucket so it stays on depth-computed
      // frames (in sync mode point_cloud_freq is effectively pub_frame_rate).
      // When mSyncPubToTs is false this stays true; behavior unchanged.
      // The bucket is computed on the raw image timestamp: the published one can
      // include a per-process clock offset and half of each camera's exposure,
      // which would make synchronized cameras select different frames.
      bool pub_this_frame = true;
      if (isSyncPubGated() && !mSvoPause) {
        const int64_t period_ns = static_cast<int64_t>(1.0e9 / mVdPubRate);
        const int64_t img_ts_ns = static_cast<int64_t>(
          mZed->getTimestamp(sl::TIME_REFERENCE::IMAGE).getNanoseconds());
        const int64_t bucket = img_ts_ns / period_ns;
        pub_this_frame = false;
        if (bucket != mLastPubBucket) {
          if (mRunParams.enable_depth || !isDepthRequired()) {
            mLastPubBucket = bucket;
            pub_this_frame = true;
            mForceDepthNextFrame = false;
          } else {
            // Deferring shifts this window's publish one grab period later
            // than the other cameras': visible downstream as a one-frame stamp
            // offset for this window only.
            mForceDepthNextFrame = true;  // wait one grab for depth
            rclcpp::Clock steady_clock(RCL_STEADY_TIME);
            RCLCPP_INFO_THROTTLE(
              get_logger(), steady_clock, 1000.0,
              "Synchronized publishing: a frame is published one grab period "
              "late because its depth was not computed (a frame was dropped).");
          }
        }
        mLastGrabTsNs = img_ts_ns;
      }

      // ----> Retrieve Image/Depth data if someone has subscribed to
      DEBUG_STREAM_GRAB("Grab thread: retrieving Image/Depth data");
      if (pub_this_frame) {
        processVideoDepth();
      }
      // <---- Retrieve Image/Depth data if someone has subscribed to

      if (!mDepthDisabled) {
        // ----> Retrieve the point cloud if someone has subscribed to
        DEBUG_STREAM_GRAB("Grab thread: retrieving Point Cloud data");
        if (pub_this_frame) {
          processPointCloud();
        }
        // <---- Retrieve the point cloud if someone has subscribed to
      }

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 52
      // With ZED SDK v5.2 we can use `GEN_3` even if depth is disabled
      if (!mDepthDisabled || mPosTrkMode == sl::POSITIONAL_TRACKING_MODE::GEN_3) {
#else
      if (!mDepthDisabled) {
#endif
        // ----> Localization processing
        DEBUG_STREAM_GRAB("Grab thread: Localization processing");
        if (mPosTrackingStarted) {
          if (!mSvoPause) {
            DEBUG_PT(
              "=============================================================="
              "==");
            DEBUG_PT("=== Positional Tracking status ===");
            // Update Positional Tracking status
            mPosTrackingStatus = mZed->getPositionalTrackingStatus();

            DEBUG_STREAM_PT(
              " * Odometry: "
                << sl::toString(mPosTrackingStatus.odometry_status).c_str() );
            DEBUG_STREAM_PT(
              " * Spatial Memory: "
                << sl::toString(mPosTrackingStatus.spatial_memory_status).c_str());
            DEBUG_STREAM_PT(
              " * Tracking fusion: "
                << sl::toString(mPosTrackingStatus.tracking_fusion_status).c_str());

            DEBUG_PT("=== processOdometry ===");
            processOdometry();
            DEBUG_PT("=== processPose ===");
            processPose();
            if (mGnssFusionEnabled) {
              if (mSvoMode) {
                DEBUG_PT("=== processSvoGnssData ===");
                processSvoGnssData();
              }
              DEBUG_PT("=== processGeoPose ===");
              processGeoPose();
            }

            // The path timer runs in another thread: it reads a copy of the poses
            {
              std::lock_guard<std::mutex> path_lock(mPathMutex);
              mPathOdom2BaseTransf = mOdom2BaseTransf;
              mPathMap2BaseTransf = mMap2BaseTransf;
              mPathMap2UtmTransf = mMap2UtmTransf;
              mPathPoseStamp = mFrameTimestamp;
              mPathPosesValid = true;
            }
          }

          // Publish `odom` and `map` TFs at the grab frequency
          // RCLCPP_INFO(get_logger(), "Publishing TF -> threadFunc_zedGrab");
          DEBUG_TF("=== publishTFs ===");
          publishTFs(mFrameTimestamp);
        }
        // <---- Localization processing
      }

      if (!mDepthDisabled) {
        DEBUG_STREAM_GRAB("Grab thread: Object Detection processing");
        {
          std::lock_guard<std::mutex> lock(mObjDetMutex);
          if (mObjDetRunning) {
            processDetectedObjects(mFrameTimestamp);
          }
        }

        DEBUG_STREAM_GRAB("Grab thread: Body Tracking processing");
        {
          std::lock_guard<std::mutex> lock(mBodyTrkMutex);
          if (mBodyTrkRunning) {
            processBodies(mFrameTimestamp);
          }
        }

        DEBUG_STREAM_GRAB("Grab thread: Region of interest processing");
        // ----> Region of interest
        processRtRoi(mFrameTimestamp);
        // <---- Region of interest
      }

      // Diagnostic statistics update
      mElabPeriodMean_sec->addValue(grabElabTimer.toc());
    } catch (const std::exception & e) {
      rcutils_reset_error();
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "threadFunc_zedGrab: Exception: " << e.what());
      continue;
    } catch (...) {
      rcutils_reset_error();
      RCLCPP_ERROR(
        get_logger(),
        "threadFunc_zedGrab: Unknown exception.");
      continue;
    }

    if (mSvoMode && !mSvoRealtime) {
      double effective_grab_period = mElabPeriodMean_sec->getAvg();
      mSvoExpectedPeriod = 1.0 / (mSvoRate * static_cast<double>(mCamGrabFrameRate));
      double sleep = std::max(0.001, mSvoExpectedPeriod - effective_grab_period);
      rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(sleep * 1000)));


      DEBUG_STREAM_COMM(
        "SVO sleep time: " << sleep << " sec - Expecter grab period:"
                           << mSvoExpectedPeriod << " sec - Elab time:"
                           << effective_grab_period << " sec");
    }

    DEBUG_STREAM_GRAB("Grab thread: iteration completed");
  }

  // Stop the heartbeat
  mHeartbeatTimer->cancel();

  DEBUG_STREAM_COMM("Grab thread finished");
}

bool ZedCamera::isSensorsDataUnavailable(sl::ERROR_CODE err)
{
  // These errors depend on the input only (SVO v1, stream without high
  // frequency IMU data, input without IMU), so they come back at every call:
  // stop polling instead of warning at the IMU rate. Only before the first
  // sample: once the input delivered data, an error is transient (e.g. while
  // an SVO restarts)
  if (mSensDataReceived) {
    return false;
  }
  if (err != sl::ERROR_CODE::INVALID_FUNCTION_PARAMETERS &&
    err != sl::ERROR_CODE::MOTION_SENSORS_REQUIRED &&
    err != sl::ERROR_CODE::SENSORS_NOT_AVAILABLE)
  {
    return false;
  }

  if (!mSensDataUnavailable.exchange(true)) {
    if (err == sl::ERROR_CODE::INVALID_FUNCTION_PARAMETERS && !mSensCameraSync) {
      RCLCPP_WARN(
        get_logger(),
        "The input does not provide the IMU data at the sensor rate (e.g. an SVO v1 or a "
        "stream without high-frequency IMU data): the sensors topics are not published. Set "
        "'sensors.sensors_image_sync' to 'true' to publish them at the camera frame rate.");
    } else {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "The input does not provide sensors data (" << sl::toString(err).c_str()
                                                    << "): the sensors topics are not published.");
    }
  }
  return true;
}

bool ZedCamera::publishSensorsData(rclcpp::Time force_ts)
{
  if (mSensDataUnavailable) {
    return false;
  }

  if (mGrabStatus != sl::ERROR_CODE::SUCCESS && mGrabStatus != sl::ERROR_CODE::CORRUPTED_FRAME) {
    DEBUG_SENS("Camera not ready. Sensor data not published");
    rclcpp::sleep_for(1s);
    return false;
  }

  // ----> Subscribers count
  DEBUG_STREAM_SENS("Sensors callback: counting subscribers");

  size_t imu_TempSubCount = 0;

  // The sensors thread polls at several kHz, so the subscriber counts are
  // refreshed on a timer rather than on every iteration: each count is a graph
  // query, and querying them in the hot loop cost ~5% of a CPU core even when
  // nothing was subscribed to the sensors topics.
  auto sub_count_now = std::chrono::steady_clock::now();
  if (!mSensSubCountInit ||
    std::chrono::duration<double>(sub_count_now - mSensSubCountLastCheck).count() >=
    SENS_SUB_COUNT_REFRESH_SEC)
  {
    try {
      mImuSubCountCache = mPubImu ? mPubImu->get_subscription_count() : 0;
      mImuRawSubCountCache = mPubImuRaw ? mPubImuRaw->get_subscription_count() : 0;
      mImuMagSubCountCache = 0;
      mPressSubCountCache = 0;

      if (sl_tools::isZED2OrZED2i(mCamRealModel)) {
        if (mPubImuMag) {
          mImuMagSubCountCache = mPubImuMag->get_subscription_count();
        }
        if (mPubPressure) {
          mPressSubCountCache = mPubPressure->get_subscription_count();
        }
      }
    } catch (...) {
      rcutils_reset_error();
      DEBUG_STREAM_SENS("pubSensorsData: Exception while counting subscribers");
      return false;
    }
    mSensSubCountLastCheck = sub_count_now;
    mSensSubCountInit = true;
  }

  size_t imu_SubCount = mImuSubCountCache;
  size_t imu_RawSubCount = mImuRawSubCountCache;
  size_t imu_MagSubCount = mImuMagSubCountCache;
  size_t pressSubCount = mPressSubCountCache;
  // <---- Subscribers count

  // ----> Live mode: read the IMU decoupled from grab()
  // getSensorsDataBatch() only returns the samples attached to the most recent
  // grabbed frame, so its latency is tied to the grab/compute cadence: with
  // `general.grab_compute_capping_fps` set to 5 Hz the samples reach this thread
  // in 5 Hz bursts, hundreds of milliseconds late, even though the IMU keeps
  // running at its own ODR. getSensorsData(TIME_REFERENCE::CURRENT) reads the
  // newest sample straight from the sensors stream instead, so the publish delay
  // stays around one millisecond whatever the grab rate is.
  // Every sample is still captured: the sensors thread polls faster than the
  // hardware ODR (see IMU_POLL_OVERSAMPLING), because polling exactly at the ODR
  // aliases and silently drops ~10% of the samples - which is what made the
  // published rate unstable in issues #249 and #445.
  if (!mSensCameraSync && !mSvoMode && !mSimMode) {
    sl::SensorsData sens_data;
    sl::ERROR_CODE err =
      mZed->getSensorsData(sens_data, sl::TIME_REFERENCE::CURRENT);
    if (err == sl::ERROR_CODE::CAMERA_NOT_DETECTED) {
      // Camera disconnected: the grab thread reports it. Do not spin on the
      // error while the ZED SDK reopens the camera
      DEBUG_SENS("[publishSensorsData] Camera not detected");
      rclcpp::sleep_for(100ms);
      return false;
    }
    if (isSensorsDataUnavailable(err)) {
      return false;
    }
    if (err != sl::ERROR_CODE::SUCCESS) {
      rclcpp::Clock steady_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_STREAM_THROTTLE(
        get_logger(), steady_clock, 1000.0,
        "[publishSensorsData] sl::getSensorsData error: "
          << sl::toString(err).c_str());
      return false;
    }
    mSensDataReceived = true;

    bool published = false;
    rclcpp::Time s_ts_imu = sl_tools::slTime2Ros(sens_data.imu.timestamp);

    // ----> IMU (decimated to the requested rate)
    // The poll runs faster than the IMU ODR, so the same sample is read back
    // several times in a row: only a brand new hardware timestamp feeds the
    // decimator, otherwise the accumulator would count one sample many times.
    if (mLastSeenTs_imu == TIMEZERO_ROS || s_ts_imu > mLastSeenTs_imu) {
      // Track the real interval between samples. The ODR advertised by the SDK is
      // not always the rate the IMU actually delivers (a ZED X One GS reports
      // 400 Hz and delivers 200 Hz), and decimating against the advertised value
      // then halves the output rate, so `sensors.sensors_pub_rate` is not honored.
      if (mLastSeenTs_imu != TIMEZERO_ROS) {
        double dt = s_ts_imu.seconds() - mLastSeenTs_imu.seconds();
        if (dt > 0.0 && dt < 1.0) {
          mImuSamplePeriod =
            (mImuSamplePeriod > 0.0) ? (0.99 * mImuSamplePeriod + 0.01 * dt) : dt;
        }
      }
      mLastSeenTs_imu = s_ts_imu;

      // Decimate the IMU stream down to the requested `sensors.sensors_pub_rate`.
      // A fractional accumulator selects samples as uniformly as possible so the
      // average output rate matches mSensPubRate (capped at the real sample rate),
      // while every published sample keeps its real hardware timestamp. The
      // measured rate is used, falling back to the advertised ODR until enough
      // samples have been seen to measure it.
      double sample_rate =
        (mImuSamplePeriod > 0.0) ? (1.0 / mImuSamplePeriod) : mImuOdr;
      double decim_ratio = 1.0;
      if (sample_rate > 0.0 && mSensPubRate > 0.0 && mSensPubRate < sample_rate) {
        decim_ratio = mSensPubRate / sample_rate;
      }

      mImuDecimAccum += decim_ratio;
      if (mImuDecimAccum >= 1.0) {
        mImuDecimAccum -= 1.0;

        // Defensive: never publish a non-increasing stamp.
        if (mLastTs_imu == TIMEZERO_ROS || s_ts_imu > mLastTs_imu) {
          double s_dT = s_ts_imu.seconds() - mLastTs_imu.seconds();
          mLastTs_imu = s_ts_imu;

          // IMU frequency diagnostic (measured on the real published cadence)
          double imu_mean = mImuPeriodMean_sec->addValue(mImuFreqTimer.toc());
          mImuFreqTimer.tic();
          DEBUG_STREAM_SENS(
            "SENSOR LAST PERIOD: " << s_dT << " sec @" << 1. / s_dT
                                   << " Hz - MEAN freq: " << 1. / imu_mean);

          publishImuFrameAndTopic();
          publishImuMessages(sens_data, s_ts_imu, imu_SubCount, imu_RawSubCount);
          published = true;
        }
      }
    }
    // <---- IMU

    // ----> Barometer (lower rate, de-duplicated by its own hardware ts)
    if (sens_data.barometer.is_available) {
      rclcpp::Time s_ts_baro = sl_tools::slTime2Ros(sens_data.barometer.timestamp);
      if (s_ts_baro != mLastTs_baro) {
        mLastTs_baro = s_ts_baro;
        double baro_mean = mBaroPeriodMean_sec->addValue(mBaroFreqTimer.toc());
        mBaroFreqTimer.tic();
        DEBUG_STREAM_SENS("Barometer freq: " << 1. / baro_mean);
        publishBaroMessage(sens_data, s_ts_baro, pressSubCount);
      }
    }
    // <---- Barometer

    // ----> Magnetometer (lower rate, de-duplicated by its own hardware ts)
    if (sens_data.magnetometer.is_available) {
      rclcpp::Time s_ts_mag = sl_tools::slTime2Ros(sens_data.magnetometer.timestamp);
      if (s_ts_mag != mLastTs_mag) {
        mLastTs_mag = s_ts_mag;
        double mag_mean = mMagPeriodMean_sec->addValue(mMagFreqTimer.toc());
        mMagFreqTimer.tic();
        DEBUG_STREAM_SENS("Magnetometer freq: " << 1. / mag_mean);
        publishMagMessage(sens_data, s_ts_mag, imu_MagSubCount);
      }
    }
    // <---- Magnetometer

    return published;
  }
  // <---- Live mode: read the IMU decoupled from grab()

  // ----> Simulation mode: drain the whole IMU FIFO
  // The simulator streams the IMU faster than the image rate and is not subject
  // to the grab-compute capping, so draining the batch is both correct and cheap
  // here. Only the IMU is simulated: barometer and magnetometer are not.
  if (!mSensCameraSync && !mSvoMode) {
    std::vector<sl::SensorsData> sens_data_batch;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
    sl::ERROR_CODE batch_err = mZed->getSensorsDataBatch(sens_data_batch);
#else
    // `getSensorsDataBatch` requires ZED SDK 5.1: read the latest sample only
    sens_data_batch.resize(1);
    sl::ERROR_CODE batch_err =
      mZed->getSensorsData(sens_data_batch[0], sl::TIME_REFERENCE::CURRENT);
#endif
    if (batch_err != sl::ERROR_CODE::SUCCESS) {
      // E.g. a simulated camera without an IMU reports SENSORS_NOT_AVAILABLE at
      // every call
      if (!isSensorsDataUnavailable(batch_err)) {
        rclcpp::Clock steady_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_STREAM_THROTTLE(
          get_logger(), steady_clock, 1000.0,
          "[publishSensorsData] sl::getSensorsDataBatch error: "
            << sl::toString(batch_err).c_str());
      }
      return false;
    }
    mSensDataReceived = true;
    if (sens_data_batch.empty()) {
      DEBUG_STREAM_SENS("No new sensors data");
      return false;
    }

    // In simulation with `use_sim_time`, the timestamps carried by the stream
    // do not belong to the simulation timeline, so every sample is stamped with
    // the current ROS (simulation) time. All the samples drained by a single
    // call would then share the same stamp, and the duplicate/decimation gates
    // below cannot tell apart samples with identical timestamps: keep only the
    // most recent one.
    if (mUseSimTime && sens_data_batch.size() > 1) {
      sens_data_batch.erase(sens_data_batch.begin(), sens_data_batch.end() - 1);
    }

    double decim_ratio = 1.0;
    if (mImuOdr > 0.0 && mSensPubRate > 0.0 && mSensPubRate < mImuOdr) {
      decim_ratio = mSensPubRate / mImuOdr;
    }

    bool published = false;
    for (const auto & sample : sens_data_batch) {
      rclcpp::Time s_ts_imu = mUseSimTime ?
        get_clock()->now() :
        sl_tools::slTime2Ros(sample.imu.timestamp);

      // Skip duplicated / out-of-order samples (defensive: the FIFO is already
      // ordered and de-duplicated, but never publish a non-increasing stamp).
      if (mLastTs_imu == TIMEZERO_ROS || s_ts_imu > mLastTs_imu) {
        mImuDecimAccum += decim_ratio;
        if (mImuDecimAccum >= 1.0) {
          mImuDecimAccum -= 1.0;

          double s_dT = s_ts_imu.seconds() - mLastTs_imu.seconds();
          mLastTs_imu = s_ts_imu;

          double imu_mean = mImuPeriodMean_sec->addValue(mImuFreqTimer.toc());
          mImuFreqTimer.tic();
          DEBUG_STREAM_SENS(
            "SENSOR LAST PERIOD: " << s_dT << " sec @" << 1. / s_dT
                                   << " Hz - MEAN freq: " << 1. / imu_mean);

          publishImuFrameAndTopic();
          publishImuMessages(sample, s_ts_imu, imu_SubCount, imu_RawSubCount);
          published = true;
        }
      }
    }
    return published;
  }
  // <---- Simulation mode: drain the whole IMU FIFO

  // ----> Grab data and setup timestamps
  DEBUG_STREAM_ONCE_SENS("Sensors callback: Grab data and setup timestamps");
  rclcpp::Time ts_imu;
  rclcpp::Time ts_baro;
  rclcpp::Time ts_mag;

  rclcpp::Time now = get_clock()->now();

  sl::SensorsData sens_data;
  sl::ERROR_CODE err;

  if (mSensCameraSync) {
    err = mZed->getSensorsData(sens_data, sl::TIME_REFERENCE::IMAGE);
  } else {
    err = mZed->getSensorsData(sens_data, sl::TIME_REFERENCE::CURRENT);
  }

  if (err != sl::ERROR_CODE::SUCCESS) {
    if (!isSensorsDataUnavailable(err)) {
      rclcpp::Clock steady_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_STREAM_THROTTLE(
        get_logger(), steady_clock, 1000.0,
        "[publishSensorsData] sl::getSensorsData error: "
          << sl::toString(err).c_str());
    }
    return false;
  }
  mSensDataReceived = true;

  if (mSensCameraSync) {
    ts_imu = force_ts;
    ts_baro = force_ts;
    ts_mag = force_ts;
  } else if (mSvoMode && !mUseSvoTimestamp) {
    ts_imu = now;
    ts_baro = now;
    ts_mag = now;
  } else if (mSimMode) {
    if (mUseSimTime) {
      ts_imu = now;
    } else {
      ts_imu = sl_tools::slTime2Ros(sens_data.imu.timestamp);
    }
    ts_baro = ts_imu;
    ts_mag = ts_imu;
  } else {
    ts_imu = sl_tools::slTime2Ros(sens_data.imu.timestamp);
    ts_baro = sl_tools::slTime2Ros(sens_data.barometer.timestamp);
    ts_mag = sl_tools::slTime2Ros(sens_data.magnetometer.timestamp);
  }
  // <---- Grab data and setup timestamps

  // ----> Check for duplicated data
  bool new_imu_data = ts_imu != mLastTs_imu;
  double dT = ts_imu.seconds() - mLastTs_imu.seconds();

  bool new_baro_data = ts_baro != mLastTs_baro;
  mLastTs_baro = ts_baro;
  bool new_mag_data = ts_mag != mLastTs_mag;
  mLastTs_mag = ts_mag;

  // ----> Respect data frequency for SVO2
  if (mSvoMode) {
    const double imu_period = 1.0 / mSensPubRate;

    if (dT < imu_period) {
      DEBUG_SENS("SENSOR: IMU data not ready yet");
      return false;
    }
  }
  DEBUG_STREAM_SENS(
    "IMU TS: " << ts_imu.seconds() << " - Grab TS: " << mFrameTimestamp.seconds() << " - Diff: " <<
      mFrameTimestamp.seconds() - ts_imu.seconds());
  // <---- Respect data frequency for SVO2

  if (!new_imu_data && !new_baro_data && !new_mag_data) {
    DEBUG_STREAM_SENS("No new sensors data");
    return false;
  }

  if (mSimMode) {
    new_baro_data = false;
    new_mag_data = false;
  }
  // <---- Check for duplicated data

  mLastTs_imu = ts_imu;

  DEBUG_STREAM_SENS("SENSOR LAST PERIOD: " << dT << " sec @" << 1. / dT << " Hz");

  // ----> Sensors freq for diagnostic
  if (new_imu_data) {
    double mean = mImuPeriodMean_sec->addValue(mImuFreqTimer.toc());
    mImuFreqTimer.tic();

    DEBUG_STREAM_SENS("Thread New data MEAN freq: " << 1. / mean);
  }

  if (new_baro_data) {
    double mean = mBaroPeriodMean_sec->addValue(mBaroFreqTimer.toc());
    mBaroFreqTimer.tic();
    DEBUG_STREAM_SENS("Barometer freq: " << 1. / mean);
  }

  if (new_mag_data) {
    double mean = mMagPeriodMean_sec->addValue(mMagFreqTimer.toc());
    mMagFreqTimer.tic();

    DEBUG_STREAM_SENS("Magnetometer freq: " << 1. / mean);
  }
  // <---- Sensors freq for diagnostic

  // ----> Sensors data publishing (single-sample path: sync / SVO / sim modes)
  if (new_imu_data) {
    publishImuFrameAndTopic();
    publishImuMessages(sens_data, ts_imu, imu_SubCount, imu_RawSubCount);
  }

  if (sens_data.barometer.is_available && new_baro_data) {
    publishBaroMessage(sens_data, ts_baro, pressSubCount);
  }

  if (sens_data.magnetometer.is_available && new_mag_data) {
    publishMagMessage(sens_data, ts_mag, imu_MagSubCount);
  }
  // <---- Sensors data publishing

  return true;
}

void ZedCamera::publishImuMessages(
  const sl::SensorsData & sens_data, const rclcpp::Time & ts_imu,
  size_t imu_SubCount, size_t imu_RawSubCount)
{
  if (imu_SubCount > 0) {
    mImuPublishing = true;

    auto imuMsg = std::make_unique<sensor_msgs::msg::Imu>();

    imuMsg->header.stamp = mUsePubTimestamps ? get_clock()->now() : ts_imu;
    imuMsg->header.frame_id = mImuFrameId;

    imuMsg->orientation.x = sens_data.imu.pose.getOrientation()[0];
    imuMsg->orientation.y = sens_data.imu.pose.getOrientation()[1];
    imuMsg->orientation.z = sens_data.imu.pose.getOrientation()[2];
    imuMsg->orientation.w = sens_data.imu.pose.getOrientation()[3];

    imuMsg->angular_velocity.x = sens_data.imu.angular_velocity[0] * DEG2RAD;
    imuMsg->angular_velocity.y = sens_data.imu.angular_velocity[1] * DEG2RAD;
    imuMsg->angular_velocity.z = sens_data.imu.angular_velocity[2] * DEG2RAD;

    imuMsg->linear_acceleration.x = sens_data.imu.linear_acceleration[0];
    imuMsg->linear_acceleration.y = sens_data.imu.linear_acceleration[1];
    imuMsg->linear_acceleration.z = sens_data.imu.linear_acceleration[2];

    // ----> Covariances copy
    // Note: memcpy not allowed because ROS 2 uses double and ZED SDK uses
    // float
    for (int i = 0; i < 3; ++i) {
      int r = 0;

      if (i == 0) {
        r = 0;
      } else if (i == 1) {
        r = 1;
      } else {
        r = 2;
      }

      imuMsg->orientation_covariance[i * 3 + 0] =
        sens_data.imu.pose_covariance.r[r * 3 + 0] * DEG2RAD * DEG2RAD;
      imuMsg->orientation_covariance[i * 3 + 1] =
        sens_data.imu.pose_covariance.r[r * 3 + 1] * DEG2RAD * DEG2RAD;
      imuMsg->orientation_covariance[i * 3 + 2] =
        sens_data.imu.pose_covariance.r[r * 3 + 2] * DEG2RAD * DEG2RAD;

      imuMsg->linear_acceleration_covariance[i * 3 + 0] =
        sens_data.imu.linear_acceleration_covariance.r[r * 3 + 0];
      imuMsg->linear_acceleration_covariance[i * 3 + 1] =
        sens_data.imu.linear_acceleration_covariance.r[r * 3 + 1];
      imuMsg->linear_acceleration_covariance[i * 3 + 2] =
        sens_data.imu.linear_acceleration_covariance.r[r * 3 + 2];

      imuMsg->angular_velocity_covariance[i * 3 + 0] =
        sens_data.imu.angular_velocity_covariance.r[r * 3 + 0] * DEG2RAD *
        DEG2RAD;
      imuMsg->angular_velocity_covariance[i * 3 + 1] =
        sens_data.imu.angular_velocity_covariance.r[r * 3 + 1] * DEG2RAD *
        DEG2RAD;
      imuMsg->angular_velocity_covariance[i * 3 + 2] =
        sens_data.imu.angular_velocity_covariance.r[r * 3 + 2] * DEG2RAD *
        DEG2RAD;
    }
    // <---- Covariances copy

    DEBUG_STREAM_SENS("Publishing IMU message");
    try {
      if (mPubImu) {mPubImu->publish(std::move(imuMsg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  } else {
    mImuPublishing = false;
  }

  if (imu_RawSubCount > 0) {
    mImuPublishing = true;

    auto imuRawMsg = std::make_unique<sensor_msgs::msg::Imu>();

    imuRawMsg->header.stamp = mUsePubTimestamps ? get_clock()->now() : ts_imu;
    imuRawMsg->header.frame_id = mImuFrameId;

    // No orientation estimate in raw data (REP-145)
    imuRawMsg->orientation_covariance[0] = -1.0;

    imuRawMsg->angular_velocity.x =
      sens_data.imu.angular_velocity_uncalibrated[0] * DEG2RAD;
    imuRawMsg->angular_velocity.y =
      sens_data.imu.angular_velocity_uncalibrated[1] * DEG2RAD;
    imuRawMsg->angular_velocity.z =
      sens_data.imu.angular_velocity_uncalibrated[2] * DEG2RAD;

    imuRawMsg->linear_acceleration.x = sens_data.imu.linear_acceleration_uncalibrated[0];
    imuRawMsg->linear_acceleration.y = sens_data.imu.linear_acceleration_uncalibrated[1];
    imuRawMsg->linear_acceleration.z = sens_data.imu.linear_acceleration_uncalibrated[2];

    // ----> Covariances copy
    // Note: memcpy not allowed because ROS 2 uses double and ZED SDK uses
    // float
    for (int i = 0; i < 3; ++i) {
      int r = 0;

      if (i == 0) {
        r = 0;
      } else if (i == 1) {
        r = 1;
      } else {
        r = 2;
      }

      imuRawMsg->linear_acceleration_covariance[i * 3 + 0] =
        sens_data.imu.linear_acceleration_covariance.r[r * 3 + 0];
      imuRawMsg->linear_acceleration_covariance[i * 3 + 1] =
        sens_data.imu.linear_acceleration_covariance.r[r * 3 + 1];
      imuRawMsg->linear_acceleration_covariance[i * 3 + 2] =
        sens_data.imu.linear_acceleration_covariance.r[r * 3 + 2];

      imuRawMsg->angular_velocity_covariance[i * 3 + 0] =
        sens_data.imu.angular_velocity_covariance.r[r * 3 + 0] * DEG2RAD *
        DEG2RAD;
      imuRawMsg->angular_velocity_covariance[i * 3 + 1] =
        sens_data.imu.angular_velocity_covariance.r[r * 3 + 1] * DEG2RAD *
        DEG2RAD;
      imuRawMsg->angular_velocity_covariance[i * 3 + 2] =
        sens_data.imu.angular_velocity_covariance.r[r * 3 + 2] * DEG2RAD *
        DEG2RAD;
    }
    // <---- Covariances copy

    DEBUG_STREAM_SENS("Publishing IMU RAW message");
    try {
      if (mPubImuRaw) {mPubImuRaw->publish(std::move(imuRawMsg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  }
}

void ZedCamera::publishBaroMessage(
  const sl::SensorsData & sens_data, const rclcpp::Time & ts_baro,
  size_t pressSubCount)
{
  if (pressSubCount > 0) {
    mBaroPublishing = true;

    auto pressMsg = std::make_unique<sensor_msgs::msg::FluidPressure>();

    pressMsg->header.stamp = mUsePubTimestamps ? get_clock()->now() : ts_baro;
    pressMsg->header.frame_id = mBaroFrameId;
    pressMsg->fluid_pressure =
      sens_data.barometer.pressure;    // Pascals -> see
    // https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/FluidPressure.msg
    pressMsg->variance = 1.0585e-2;

    DEBUG_STREAM_SENS("Publishing PRESS message");
    try {
      if (mPubPressure) {mPubPressure->publish(std::move(pressMsg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  } else {
    mBaroPublishing = false;
  }
}

void ZedCamera::publishMagMessage(
  const sl::SensorsData & sens_data, const rclcpp::Time & ts_mag,
  size_t imu_MagSubCount)
{
  if (imu_MagSubCount > 0) {
    mMagPublishing = true;

    auto magMsg = std::make_unique<sensor_msgs::msg::MagneticField>();

    magMsg->header.stamp = mUsePubTimestamps ? get_clock()->now() : ts_mag;
    magMsg->header.frame_id = mMagFrameId;
    magMsg->magnetic_field.x =
      sens_data.magnetometer.magnetic_field_calibrated.x * 1e-6;    // Tesla
    magMsg->magnetic_field.y =
      sens_data.magnetometer.magnetic_field_calibrated.y * 1e-6;    // Tesla
    magMsg->magnetic_field.z =
      sens_data.magnetometer.magnetic_field_calibrated.z * 1e-6;    // Tesla
    magMsg->magnetic_field_covariance[0] = 0.039e-6;
    magMsg->magnetic_field_covariance[1] = 0.0f;
    magMsg->magnetic_field_covariance[2] = 0.0f;
    magMsg->magnetic_field_covariance[3] = 0.0f;
    magMsg->magnetic_field_covariance[4] = 0.037e-6;
    magMsg->magnetic_field_covariance[5] = 0.0f;
    magMsg->magnetic_field_covariance[6] = 0.0f;
    magMsg->magnetic_field_covariance[7] = 0.0f;
    magMsg->magnetic_field_covariance[8] = 0.047e-6;

    DEBUG_STREAM_SENS("Publishing MAG message");
    try {
      if (mPubImuMag) {mPubImuMag->publish(std::move(magMsg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  } else {
    mMagPublishing = false;
  }
}

void ZedCamera::publishTFs(rclcpp::Time t)
{
  // DEBUG_STREAM_TF("publishTFs");

  // RCLCPP_INFO_STREAM(get_logger(), "publishTFs - t type:" <<
  // t.get_clock_type());

  if (!mPosTrackingReady) {
    return;
  }

  if (t == TIMEZERO_ROS) {
    DEBUG_STREAM_TF("Time zero: not publishing TFs");
    return;
  }

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 52
  // With ZED SDK v5.2 we can use Positional Tracking `GEN_3` even if depth is
  // disabled
  if (!mDepthDisabled || mPosTrkMode == sl::POSITIONAL_TRACKING_MODE::GEN_3) {
#else
  if (!mDepthDisabled) {
#endif
    if (mPublishTF) {
      publishOdomTF(t); // publish the base Frame in odometry frame

      if (mPublishMapTF) {
        publishPoseTF(t); // publish the odometry Frame in map frame
      }
    }
  }

  // Publish the camera TFs at the grab frequency, as they can be used by other nodes even if localization is not working
  publishCameraTFs(t);
}

void ZedCamera::publishCameraTFs(rclcpp::Time t)
{
  // DEBUG_STREAM_TF("publishCameraTFs");

  if (!mZed) {
    DEBUG_STREAM_TF("ZED Camera not initialized");
    return;
  }

  if (mStaticTfAvailable && mStaticTfPublished) {
    DEBUG_ONCE_TF("Static Camera TF already broadcasted");
    return;
  }

  auto calib_params = mZed->getCameraInformation().camera_configuration.calibration_parameters;
  const double baseline = static_cast<double>(calib_params.getCameraBaseline());
  sl::Transform stereo_transform = calib_params.stereo_transform;

  DEBUG_STREAM_TF("Calibrated Camera baseline: " << baseline << " m");
  DEBUG_STREAM_TF(
    "SDK Stereo Transform T: [" << stereo_transform.getTranslation().x << ", "
                                << stereo_transform.getTranslation().y << ", "
                                << stereo_transform.getTranslation().z << "]");
  DEBUG_STREAM_TF(
    "SDK Stereo Transform R: ["
      << stereo_transform.getOrientation().x << ", "
      << stereo_transform.getOrientation().y << ", "
      << stereo_transform.getOrientation().z << ", "
      << stereo_transform.getOrientation().w << "]");

  // ----> Validate data
  bool not_valid = false;
  const double EPSILON = 1e-6;

  if (std::abs(stereo_transform.getTranslation().x) > EPSILON ||
    std::abs(stereo_transform.getTranslation().z) > EPSILON)
  {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "Unexpected calibrated stereo transform translation: ["
        << stereo_transform.getTranslation().x << ", "
        << stereo_transform.getTranslation().y << ", "
        << stereo_transform.getTranslation().z << "]. Expected [0, " << baseline << ", 0].");
    not_valid = true;
  }
  if (std::abs(stereo_transform.getOrientation().x) > EPSILON ||
    std::abs(stereo_transform.getOrientation().y) > EPSILON ||
    std::abs(stereo_transform.getOrientation().z) > EPSILON ||
    std::abs(stereo_transform.getOrientation().w - 1.0) > EPSILON)
  {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "Unexpected calibrated stereo transform rotation: ["
        << stereo_transform.getOrientation().x << ", "
        << stereo_transform.getOrientation().y << ", "
        << stereo_transform.getOrientation().z << ", "
        << stereo_transform.getOrientation().w << "]. Expected [0, 0, 0, 1].");
    not_valid = true;
  }
  // Note: "baseline" is a positive value, while the stereo transform y-translation is expected to be a negative value.
  if (std::abs(baseline + stereo_transform.getTranslation().y) > EPSILON) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "Baseline mismatch: Camera baseline is " << baseline <<
        " m but calibrated stereo transform y-translation is " <<
        stereo_transform.getTranslation().y << " m.");
    not_valid = true;
  }

  if (not_valid) {
    RCLCPP_WARN_STREAM(
      get_logger(), "Please report this problem to Stereolabs support if you see this message, "
      "adding information about your camera model and serial number: "
        << sl::toString(mCamRealModel) << " - " << mCamSerialNumber);
    return;
  }
  // <---- Validate data

  double optical_offset_x = 0.0;

  switch (mCamRealModel) {
    case sl::MODEL::ZED:
      optical_offset_x = -0.005;
      break;
    case sl::MODEL::ZED_M:
      optical_offset_x = 0.0;
      break;
    case sl::MODEL::ZED2:
      optical_offset_x = -0.005;
      break;
    case sl::MODEL::ZED2i:
      optical_offset_x = -0.005;
      break;
    case sl::MODEL::ZED_X:
    case sl::MODEL::ZED_XM:
    case sl::MODEL::ZED_X_HDR:
    case sl::MODEL::ZED_X_HDR_MAX:
    case sl::MODEL::ZED_X_HDR_MINI:
      optical_offset_x = -0.005;
      break;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
    case sl::MODEL::ZED_X_NANO:
      optical_offset_x = -0.0035;
      break;
#endif
    case sl::MODEL::VIRTUAL_ZED_X:
      optical_offset_x = -0.01;
      break;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
    case sl::MODEL::ZED_XONE_CORE:
      optical_offset_x = 0.00086;
      break;
#endif
    default:
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "Unknown camera model for static TF publishing: "
          << sl::toString(mCamRealModel).c_str());
      stopOnFatalError("Unsupported camera model");
      return;
  }

  // ----> Lambda function to publish transform with debug info
  auto publishTransform = [&](const geometry_msgs::msg::TransformStamped & tf) {
      if (!mStaticTfAvailable) {
        mTfBroadcaster->sendTransform(tf);
        DEBUG_STREAM_TF(
          "Broadcasted new dynamic transform: "
            << tf.header.frame_id << " -> " << tf.child_frame_id);
      } else {
        mStaticTfBroadcaster->sendTransform(tf);
        DEBUG_STREAM_TF(
          "Broadcasted new static transform: "
            << tf.header.frame_id << " -> " << tf.child_frame_id);
      }
      if (_debugTf) {
        double roll, pitch, yaw;
        tf2::Matrix3x3(
          tf2::Quaternion(
            tf.transform.rotation.x, tf.transform.rotation.y,
            tf.transform.rotation.z, tf.transform.rotation.w)).getRPY(roll, pitch, yaw);
        DEBUG_STREAM_TF(
          tf.header.stamp.sec << "." << tf.header.stamp.nanosec
                              << " - TF ["
                              << tf.header.frame_id << " -> " << tf.child_frame_id
                              << "] Position: (" << tf.transform.translation.x << ", "
                              << tf.transform.translation.y << ", "
                              << tf.transform.translation.z << ") - Orientation RPY: ("
                              << roll * RAD2DEG << ", " << pitch * RAD2DEG << ", "
                              << yaw * RAD2DEG << ")");
      }
    };
  // <---- Lambda function to publish transform with debug info

  // ----> Common info
  geometry_msgs::msg::TransformStamped transformStamped;
  transformStamped.header.stamp =
    mUsePubTimestamps ? get_clock()->now() :
    (t + rclcpp::Duration(0, mTfOffset * 1e9));
  // <---- Common info

  // ----> New camera_center -> left_camera_frame
  transformStamped.header.frame_id = mCenterFrameId;
  transformStamped.child_frame_id = mLeftCamFrameId;

  transformStamped.transform.translation.x = optical_offset_x;
  transformStamped.transform.translation.y = baseline / 2.0;
  transformStamped.transform.translation.z = 0.0;
  transformStamped.transform.rotation.x = 0.0;
  transformStamped.transform.rotation.y = 0.0;
  transformStamped.transform.rotation.z = 0.0;
  transformStamped.transform.rotation.w = 1.0;

  // Publish transformation
  publishTransform(transformStamped);
  // <---- New camera_center -> left_camera_frame

  // ----> New camera_center -> right_camera_frame
  transformStamped.header.frame_id = mCenterFrameId;
  transformStamped.child_frame_id = mRightCamFrameId;

  transformStamped.transform.translation.x = optical_offset_x;
  transformStamped.transform.translation.y = -baseline / 2.0;
  transformStamped.transform.translation.z = 0.0;
  transformStamped.transform.rotation.x = 0.0;
  transformStamped.transform.rotation.y = 0.0;
  transformStamped.transform.rotation.z = 0.0;
  transformStamped.transform.rotation.w = 1.0;

  // Publish transformation
  publishTransform(transformStamped);
  // <---- New camera_center -> right_camera_frame

  // at the end
  mStaticTfPublished = true;
}

void ZedCamera::publishOdomTF(rclcpp::Time t)
{
  // DEBUG_STREAM_TF("publishOdomTF");

  // ----> Avoid duplicated TF publishing
  if (t == mLastTs_odom) {
    return;
  }
  mLastTs_odom = t;
  // <---- Avoid duplicated TF publishing

  // Only the base frame can be linked to the odometry frame. The camera
  // frames are children of the base frame: giving one of them the odometry
  // frame as parent would hide the transform to the base frame from the TF
  // buffer when it becomes available, and the pose would never go back to it.
  if (mPoseFrame != PoseFrame::BASE) {
    return;
  }

  geometry_msgs::msg::TransformStamped transformStamped;

  transformStamped.header.stamp =
    mUsePubTimestamps ? get_clock()->now() :
    (t + rclcpp::Duration(0, mTfOffset * 1e9));

  // RCLCPP_INFO_STREAM(get_logger(), "Odom TS: " <<
  // transformStamped.header.stamp);

  transformStamped.header.frame_id = mOdomFrameId;
  transformStamped.child_frame_id = poseFrameId();
  // conversion from Tranform to message
  tf2::Vector3 translation = mOdom2BaseTransf.getOrigin();
  tf2::Quaternion quat = mOdom2BaseTransf.getRotation();
  transformStamped.transform.translation.x = translation.x();
  transformStamped.transform.translation.y = translation.y();
  transformStamped.transform.translation.z = translation.z();
  transformStamped.transform.rotation.x = quat.x();
  transformStamped.transform.rotation.y = quat.y();
  transformStamped.transform.rotation.z = quat.z();
  transformStamped.transform.rotation.w = quat.w();

  // Publish transformation
  mTfBroadcaster->sendTransform(transformStamped);

  // Odom TF publishing diagnostic
  double elapsed_sec = mOdomFreqTimer.toc();
  mPubOdomTF_sec->addValue(elapsed_sec);
  mOdomFreqTimer.tic();

  // Debug info
  if (_debugTf) {
    double roll, pitch, yaw;
    tf2::Matrix3x3(
      tf2::Quaternion(
        transformStamped.transform.rotation.x,
        transformStamped.transform.rotation.y,
        transformStamped.transform.rotation.z,
        transformStamped.transform.rotation.w))
    .getRPY(roll, pitch, yaw);
    DEBUG_STREAM_TF(
      transformStamped.header.stamp.sec << "." << transformStamped.header.stamp.nanosec
                                        << " - TF [" << transformStamped.header.frame_id << " -> "
                                        << transformStamped.child_frame_id << "] Position: ("
                                        << transformStamped.transform.translation.x << ", "
                                        << transformStamped.transform.translation.y << ", "
                                        << transformStamped.transform.translation.z
                                        << ") - Orientation RPY: (" << roll * RAD2DEG << ", "
                                        << pitch * RAD2DEG << ", " << yaw * RAD2DEG << ")");
  }
}

void ZedCamera::publishPoseTF(rclcpp::Time t)
{
  // DEBUG_STREAM_TF("publishPoseTF");

  // ----> Avoid duplicated TF publishing
  if (t == mLastTs_pose) {
    return;
  }
  mLastTs_pose = t;
  // <---- Avoid duplicated TF publishing

  geometry_msgs::msg::TransformStamped transformStamped;

  transformStamped.header.stamp =
    mUsePubTimestamps ? get_clock()->now() :
    (t + rclcpp::Duration(0, mTfOffset * 1e9));
  transformStamped.header.frame_id = mMapFrameId;
  transformStamped.child_frame_id = mOdomFrameId;
  // conversion from Tranform to message
  tf2::Vector3 translation = mMap2OdomTransf.getOrigin();
  tf2::Quaternion quat = mMap2OdomTransf.getRotation();
  transformStamped.transform.translation.x = translation.x();
  transformStamped.transform.translation.y = translation.y();
  transformStamped.transform.translation.z = translation.z();
  transformStamped.transform.rotation.x = quat.x();
  transformStamped.transform.rotation.y = quat.y();
  transformStamped.transform.rotation.z = quat.z();
  transformStamped.transform.rotation.w = quat.w();

  // Publish transformation
  mTfBroadcaster->sendTransform(transformStamped);

  // Pose TF publishing diagnostic
  double elapsed_sec = mPoseFreqTimer.toc();
  mPubPoseTF_sec->addValue(elapsed_sec);
  mPoseFreqTimer.tic();

  // Debug info
  if (_debugTf) {
    double roll, pitch, yaw;
    tf2::Matrix3x3(
      tf2::Quaternion(
        transformStamped.transform.rotation.x,
        transformStamped.transform.rotation.y,
        transformStamped.transform.rotation.z,
        transformStamped.transform.rotation.w))
    .getRPY(roll, pitch, yaw);
    DEBUG_STREAM_TF(
      transformStamped.header.stamp.sec << "." << transformStamped.header.stamp.nanosec
                                        << " - TF [" << transformStamped.header.frame_id << " -> "
                                        << transformStamped.child_frame_id << "] Position: ("
                                        << transformStamped.transform.translation.x << ", "
                                        << transformStamped.transform.translation.y << ", "
                                        << transformStamped.transform.translation.z
                                        << ") - Orientation RPY: (" << roll * RAD2DEG << ", "
                                        << pitch * RAD2DEG << ", " << yaw * RAD2DEG << ")");
  }
}

void ZedCamera::threadFunc_pubSensorsData()
{
  DEBUG_STREAM_SENS("Sensors thread started");

  // Set the name of the pubSensorsData thread for easier identification in
  // system monitors
  pthread_setname_np(pthread_self(), (get_name() + std::string("_pubSensorsData")).c_str());

  // ----> Advanced thread settings
  if (mChangeThreadSched) {
    DEBUG_STREAM_ADV("Sensors thread settings");
    if (_debugAdvanced) {
      int policy;
      sched_param par;
      if (pthread_getschedparam(pthread_self(), &policy, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to get thread policy! - "
            << std::strerror(errno));
      } else {
        DEBUG_STREAM_ADV(
          " * Default Sensors thread (#"
            << pthread_self() << ") settings - Policy: "
            << sl_tools::threadSched2Str(policy).c_str()
            << " - Priority: " << par.sched_priority);
      }
    }

    if (mThreadSchedPolicy == "SCHED_OTHER") {
      sched_param par;
      par.sched_priority = 0;
      if (pthread_setschedparam(pthread_self(), SCHED_OTHER, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to set thread params! - "
            << std::strerror(errno));
      }
    } else if (mThreadSchedPolicy == "SCHED_BATCH") {
      sched_param par;
      par.sched_priority = 0;
      if (pthread_setschedparam(pthread_self(), SCHED_BATCH, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to set thread params! - "
            << std::strerror(errno));
      }
    } else if (mThreadSchedPolicy == "SCHED_FIFO") {
      sched_param par;
      par.sched_priority = mThreadPrioSens;
      if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to set thread params! - "
            << std::strerror(errno));
      }
    } else if (mThreadSchedPolicy == "SCHED_RR") {
      sched_param par;
      par.sched_priority = mThreadPrioSens;
      if (pthread_setschedparam(pthread_self(), SCHED_RR, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to set thread params! - "
            << std::strerror(errno));
      }
    } else {
      RCLCPP_WARN_STREAM(
        get_logger(),
        " ! Failed to set thread params! - Policy not supported");
    }

    if (_debugAdvanced) {
      int policy;
      sched_param par;
      if (pthread_getschedparam(pthread_self(), &policy, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to get thread policy! - "
            << std::strerror(errno));
      } else {
        DEBUG_STREAM_ADV(
          " * New Sensors thread (#"
            << pthread_self() << ") settings - Policy: "
            << sl_tools::threadSched2Str(policy).c_str()
            << " - Priority: " << par.sched_priority);
      }
    }
  }
  // <---- Advanced thread settings

  while (1) {
    try {
      if (!rclcpp::ok()) {
        DEBUG_STREAM_SENS("Ctrl+C received: stopping sensors thread");
        mThreadStop = true;
        break;
      }
      if (mThreadStop) {
        DEBUG_STREAM_SENS(
          "threadFunc_pubSensorsData (2): Sensors thread stopped");
        break;
      }

      if (mSvoMode && mSvoPause) {
        if (!mGrabImuOnce) {
          rclcpp::sleep_for(100ms);
          continue;
        } else {
          mGrabImuOnce = false;    // Reset the flag and grab the IMU data
        }
      }

      // std::lock_guard<std::mutex> lock(mCloseZedMutex);
      if (!mZed->isOpened()) {
        DEBUG_STREAM_SENS(
          "threadFunc_pubSensorsData: the camera is not open");
        continue;
      }

      publishSensorsData();

      if (mSensDataUnavailable) {
        DEBUG_STREAM_SENS("threadFunc_pubSensorsData: no sensors data from this input");
        break;
      }

      if (!areSensorsDataNeeded()) {
        // Nothing to publish: do not poll at the IMU rate. The subscribers are
        // counted again at the next call.
        rclcpp::sleep_for(200ms);
        continue;
      }

      // ----> Poll cadence
      // In live mode publishSensorsData() reads the newest sample with
      // getSensorsData(TIME_REFERENCE::CURRENT), so the poll must run FASTER
      // than the hardware ODR to catch every sample: polling exactly at the ODR
      // aliases and loses ~10% of them (the cause of the unstable rate in issues
      // #249 and #445). Oversampling by IMU_POLL_OVERSAMPLING captures the whole
      // stream and keeps the publish delay around one millisecond, independently
      // of `general.grab_compute_capping_fps`.
      // SVO and simulation still drain the FIFO with getSensorsDataBatch(), for
      // which one poll per sample period is enough.
      // The output rate is set by decimation, not by this period.
      double poll_rate;
      if (!mSensCameraSync && !mSvoMode && !mSimMode && mImuOdr > 0.0) {
        poll_rate = std::min(mImuOdr * IMU_POLL_OVERSAMPLING, IMU_POLL_MAX_HZ);
      } else {
        poll_rate = (mImuOdr > 0.0) ? mImuOdr : mSensPubRate;
      }
      int poll_usec = static_cast<int>(1000000. / poll_rate);
      poll_usec = std::max(100, poll_usec);
      DEBUG_STREAM_SENS(
        "[threadFunc_pubSensorsData] Poll period: " << poll_usec << " µsec");
      rclcpp::sleep_for(
        std::chrono::microseconds(poll_usec));      // Avoid busy-waiting
      // <---- Poll cadence
    } catch (...) {
      rcutils_reset_error();
      DEBUG_STREAM_COMM("threadFunc_pubSensorsData: Generic exception.");
      continue;
    }
  }

  DEBUG_STREAM_SENS("Sensors thread finished");
}

bool ZedCamera::areSensorsDataNeeded() const
{
  if (mImuSubCountCache > 0 || mImuRawSubCountCache > 0 ||
    mImuMagSubCountCache > 0 || mPressSubCountCache > 0)
  {
    return true;
  }
  // The camera to IMU transform is sent once, or with each sample when no
  // static TF is available
  return (mPublishImuTF || mPublishSensImuTransf) &&
         (!mStaticTfAvailable || !mStaticImuTfPublished);
}

bool ZedCamera::isTrackedPoseValid() const
{
  if (mPosTrackingStatus.odometry_status == sl::ODOMETRY_STATUS::OK) {
    return true;
  }
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
  // When the images cannot be used, the ZED SDK keeps `odometry_status` on the
  // reason (e.g. INSUFFICIENT_FEATURES without IMU fusion) while the pose
  // follows the motion prior
  if (mPosTrackingStatus.tracking_fusion_status ==
    sl::POSITIONAL_TRACKING_FUSION_STATUS::MOTION_PRIOR)
  {
    return true;
  }
#endif
  return false;
}

void ZedCamera::processOdometry()
{
  rclcpp::Clock steady_clock(RCL_STEADY_TIME);

  // The only place where missing static transforms are searched again
  updateStaticTransforms();

  sl::Pose deltaOdom;
  linear_base = tf2::Vector3(0.0, 0.0, 0.0);
  angular_base = tf2::Vector3(0.0, 0.0, 0.0);

  if (mResetOdomFromSrv || (mResetOdomWhenLoopClosure &&
    mPosTrackingStatus.spatial_memory_status ==
    sl::SPATIAL_MEMORY_STATUS::LOOP_CLOSED))
  {

    if (mPosTrackingStatus.spatial_memory_status ==
      sl::SPATIAL_MEMORY_STATUS::LOOP_CLOSED)
    {
      DEBUG_PT("=== Odometry reset for LOOP CLOSURE event ===");
    }

    // Propagate Odom transform in time
    mOdom2BaseTransf.setIdentity();
    {
      std::lock_guard<std::mutex> lock(mPathMutex);
      mOdomPath.clear();
    }

    mResetOdomFromSrv = false;
  } else {
    if (!mGnssFusionEnabled) {
      mZed->getPosition(deltaOdom, sl::REFERENCE_FRAME::CAMERA);
    } else {
      mFusion.getPosition(
        deltaOdom, sl::REFERENCE_FRAME::CAMERA /*,mCamUuid*/,
        sl::CameraIdentifier(), sl::POSITION_TYPE::FUSION);
    }

    DEBUG_STREAM_PT(
      "MAP -> Odometry Status: "
        << sl::toString(mPosTrackingStatus.odometry_status).c_str());

    DEBUG_PT(
      "delta ODOM %s- [%s]:\n%s", _debugGnss ? "(`sl::Fusion`) " : "",
      sl::toString(mPosTrackingStatus.odometry_status).c_str(),
      deltaOdom.pose_data.getInfos().c_str());

    if (_debugGnss) {
      sl::Pose camera_delta_odom;
      auto status =
        mZed->getPosition(camera_delta_odom, sl::REFERENCE_FRAME::CAMERA);

      DEBUG_PT(
        "delta ODOM (`sl::Camera`) [%s]:\n%s",
        sl::toString(status).c_str(),
        camera_delta_odom.pose_data.getInfos().c_str());
    }

    if (isTrackedPoseValid()) {
      sl::Translation translation = deltaOdom.getTranslation();
      sl::Orientation quat = deltaOdom.getOrientation();

      // Transform ZED delta odom pose in TF2 Transformation
      tf2::Transform deltaOdomTf;
      deltaOdomTf.setOrigin(
        tf2::Vector3(translation(0), translation(1), translation(2)));
      // w at the end in the constructor
      deltaOdomTf.setRotation(
        tf2::Quaternion(quat(0), quat(1), quat(2), quat(3)));

      // delta odom from sensor to base frame
      tf2::Transform deltaOdomTf_base =
        mSensor2PoseTransf.inverse() * deltaOdomTf * mSensor2PoseTransf;

      // Propagate Odom transform in time
      mOdom2BaseTransf = mOdom2BaseTransf * deltaOdomTf_base;

      if (mTwoDMode) {
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 51
        tf2::Vector3 tr_2d = mOdom2BaseTransf.getOrigin();
        tr_2d.setZ(mFixedZValue);
        mOdom2BaseTransf.setOrigin(tr_2d);

        double roll, pitch, yaw;
        tf2::Matrix3x3(mOdom2BaseTransf.getRotation()).getRPY(roll, pitch, yaw);

        tf2::Quaternion quat_2d;
        quat_2d.setRPY(0.0, 0.0, yaw);

        mOdom2BaseTransf.setRotation(quat_2d);
#else
        if (mPosTrkMode != sl::POSITIONAL_TRACKING_MODE::GEN_3) {
          tf2::Vector3 tr_2d = mOdom2BaseTransf.getOrigin();
          tr_2d.setZ(mFixedZValue);
          mOdom2BaseTransf.setOrigin(tr_2d);

          double roll, pitch, yaw;
          tf2::Matrix3x3(mOdom2BaseTransf.getRotation())
          .getRPY(roll, pitch, yaw);

          tf2::Quaternion quat_2d;
          quat_2d.setRPY(0.0, 0.0, yaw);

          mOdom2BaseTransf.setRotation(quat_2d);
        } else if (fabs(mFixedZValue) > 1e-6) {
          tf2::Vector3 tr_2d = mOdom2BaseTransf.getOrigin();
          tr_2d.setZ(mFixedZValue);
          mOdom2BaseTransf.setOrigin(tr_2d);
        }
#endif
      }

      // Transform twist from sensor frame to base frame
      // Linear velocity: v_base = R * v_sensor + omega_sensor x r
      // Angular velocity: omega_base = R * omega_sensor
      tf2::Vector3 linear_sensor(deltaOdom.twist[0], deltaOdom.twist[1], deltaOdom.twist[2]);
      tf2::Vector3 angular_sensor(deltaOdom.twist[3], deltaOdom.twist[4], deltaOdom.twist[5]);

      DEBUG_STREAM_PT(
        "Delta ODOM Twist - Linear:" <<
          linear_sensor.x() << "," << linear_sensor.y() << "," << linear_sensor.z() <<
          " - Angular:" << angular_sensor.x() << "," << angular_sensor.y() << "," <<
          angular_sensor.z());

      // Get rotation from sensor to base
      tf2::Matrix3x3 rotation_sensor2base(mSensor2PoseTransf.getRotation());
      tf2::Vector3 translation_sensor2base = mSensor2PoseTransf.getOrigin();

      // Transform angular velocity
      angular_base = rotation_sensor2base * angular_sensor;

      // Transform linear velocity: v_base = R * v_sensor + omega_sensor x r
      tf2::Vector3 linear_rotated = rotation_sensor2base * linear_sensor;
      tf2::Vector3 cross_product = angular_base.cross(translation_sensor2base);
      linear_base = linear_rotated + cross_product;

      DEBUG_STREAM_PT(
        "Delta ODOM Twist - Transformed Linear:" <<
          linear_base.x() << "," << linear_base.y() << "," <<
          linear_base.z() << " - Transformed Angular:" <<
          angular_base.x() << "," << angular_base.y() << "," <<
          angular_base.z());

      mPosTrackingReady = true;
    } else if (mFloorAlignment) {
      DEBUG_STREAM_THROTTLE_PT(
        5000.0,
        "Odometry will be published as soon as the floor as "
        "been detected for the first time");
    }
  }

  if (_debugPosTracking) {
    double roll, pitch, yaw;
    tf2::Matrix3x3(mOdom2BaseTransf.getRotation()).getRPY(roll, pitch, yaw);

    DEBUG_PT(
      "+++ Odometry [%s -> %s] - {%.3f,%.3f,%.3f} {%.3f,%.3f,%.3f}",
      mOdomFrameId.c_str(), mBaseFrameId.c_str(),
      mOdom2BaseTransf.getOrigin().x(), mOdom2BaseTransf.getOrigin().y(),
      mOdom2BaseTransf.getOrigin().z(), roll * RAD2DEG, pitch * RAD2DEG,
      yaw * RAD2DEG);
  }

  // Publish odometry message
  publishOdom(mOdom2BaseTransf, deltaOdom, linear_base, angular_base, mFrameTimestamp);
}

void ZedCamera::publishOdom(
  tf2::Transform & odom2baseTransf, sl::Pose & slPose, const tf2::Vector3 & linear_velocity,
  const tf2::Vector3 & angular_velocity,
  rclcpp::Time t)
{
  size_t odomSub = 0;

  try {
    odomSub = mPubOdom ? mPubOdom->get_subscription_count() : 0;
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_PT("publishPose: Exception while counting subscribers");
    return;
  }

  if (odomSub) {
    auto odomMsg = std::make_unique<nav_msgs::msg::Odometry>();

    odomMsg->header.stamp = mUsePubTimestamps ? get_clock()->now() : t;
    odomMsg->header.frame_id = mOdomFrameId;  // frame
    odomMsg->child_frame_id = poseFrameId();   // camera_frame

    // Add all value in odometry message
    odomMsg->pose.pose.position.x = odom2baseTransf.getOrigin().x();
    odomMsg->pose.pose.position.y = odom2baseTransf.getOrigin().y();
    odomMsg->pose.pose.position.z = odom2baseTransf.getOrigin().z();
    odomMsg->pose.pose.orientation.x = odom2baseTransf.getRotation().x();
    odomMsg->pose.pose.orientation.y = odom2baseTransf.getRotation().y();
    odomMsg->pose.pose.orientation.z = odom2baseTransf.getRotation().z();
    odomMsg->pose.pose.orientation.w = odom2baseTransf.getRotation().w();

    // Odometry pose covariance
    for (size_t i = 0; i < odomMsg->pose.covariance.size(); i++) {
      odomMsg->pose.covariance[i] =
        static_cast<double>(slPose.pose_covariance[i]);

      if (mTwoDMode) {
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 51
        if (i == 14 || i == 21 || i == 28) {
          odomMsg->pose.covariance[i] = 1e-9;  // Very low covariance if 2D mode
        } else if ((i >= 2 && i <= 4) || (i >= 8 && i <= 10) ||
          (i >= 12 && i <= 13) || (i >= 15 && i <= 16) ||
          (i >= 18 && i <= 20) || (i == 22) || (i >= 24 && i <= 27))
        {
          odomMsg->pose.covariance[i] = 0.0;
        }
#else
        if (mPosTrkMode != sl::POSITIONAL_TRACKING_MODE::GEN_3) {
          if (i == 14 || i == 21 || i == 28) {
            odomMsg->pose.covariance[i] = 1e-9;  // Very low covariance if 2D mode
          } else if ((i >= 2 && i <= 4) || (i >= 8 && i <= 10) ||
            (i >= 12 && i <= 13) || (i >= 15 && i <= 16) ||
            (i >= 18 && i <= 20) || (i == 22) || (i >= 24 && i <= 27))
          {
            odomMsg->pose.covariance[i] = 0.0;
          }
        }
#endif
      }
    }

    // Odometry twist
    if (mTwoDMode) {
      odomMsg->twist.twist.linear.x = linear_velocity.x();
      odomMsg->twist.twist.linear.y = linear_velocity.y();
      odomMsg->twist.twist.linear.z = 0.0;
      odomMsg->twist.twist.angular.x = 0.0;
      odomMsg->twist.twist.angular.y = 0.0;
      odomMsg->twist.twist.angular.z = angular_velocity.z();
    } else {
      odomMsg->twist.twist.linear.x = linear_velocity.x();
      odomMsg->twist.twist.linear.y = linear_velocity.y();
      odomMsg->twist.twist.linear.z = linear_velocity.z();
      odomMsg->twist.twist.angular.x = angular_velocity.x();
      odomMsg->twist.twist.angular.y = angular_velocity.y();
      odomMsg->twist.twist.angular.z = angular_velocity.z();
    }

    // Publish odometry message
    DEBUG_STREAM_PT("Publishing ODOM message");
    try {
      if (mPubOdom) {mPubOdom->publish(std::move(odomMsg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  }
}

void ZedCamera::processPose()
{
  sl::Pose pose;
  sl::POSITIONAL_TRACKING_STATE pt_state;
  if (!mGnssFusionEnabled && mFusionStatus != sl::FUSION_ERROR_CODE::SUCCESS) {
    pt_state = mZed->getPosition(pose, sl::REFERENCE_FRAME::WORLD);
  } else {
    pt_state = mFusion.getPosition(
      pose, sl::REFERENCE_FRAME::WORLD /*,mCamUuid*/,
      sl::CameraIdentifier(),
      sl::POSITION_TYPE::FUSION);
  }
  mPosTrackingState = pt_state;

#ifdef ENABLE_PT_LOCK_CHECK
  // ----> Check for locked Positional Tracking
  float dist = std::sqrt(
    std::pow(pose.getTranslation()(0) - mLastZedPose.getTranslation()(0), 2) +
    std::pow(pose.getTranslation()(1) - mLastZedPose.getTranslation()(1), 2) +
    std::pow(pose.getTranslation()(2) - mLastZedPose.getTranslation()(2), 2));
  if (dist < 1e-9 && pt_state == sl::POSITIONAL_TRACKING_STATE::OK &&
    mPosTrackingStatus.spatial_memory_status != sl::SPATIAL_MEMORY_STATUS::LOST)
  {
    mPoseLocked = true;
    mPoseLockCount++;

    if (mPoseLockCount > mCamGrabFrameRate) {   // > 1 second
      RCLCPP_WARN_STREAM(
        get_logger(),
        "Pos. Track. seems to be locked (pose diff.: "
          << dist << " m) since " << mPoseLockCount << " frames - Status: "
          << sl::toString(mPosTrackingStatus.spatial_memory_status)
          .c_str());
    }
  } else {
    mPoseLocked = false;
    mPoseLockCount = 0;
  }
  // <---- Check for locked Positional Tracking
#endif

  // Update last pose
  mLastZedPose = pose;

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 54
  // Confidence of the pose estimation [0,100]: 0 means the tracking is lost, 100
  // that it can be fully trusted. Only 'POSITIONAL_TRACKING_MODE::GEN_3' fills it.
  mPoseConfidence.store(mLastZedPose.pose_confidence);
#endif

  publishPoseStatus();
  publishGnssPoseStatus();

  sl::Translation translation = mLastZedPose.getTranslation();
  sl::Orientation quat = mLastZedPose.getOrientation();

  if (quat.sum() == 0) {
    return;
  }

  DEBUG_STREAM_PT(
    "MAP -> Tracking Status: "
      << sl::toString(mPosTrackingStatus.spatial_memory_status).c_str());

  DEBUG_PT(
    "Sensor POSE %s- [%s -> %s]:\n%s}",
    _debugGnss ? "(`sl::Fusion`) " : "", mLeftCamFrameId.c_str(),
    mMapFrameId.c_str(), mLastZedPose.pose_data.getInfos().c_str());

  if (_debugGnss) {
    sl::Pose camera_pose;
    mZed->getPosition(camera_pose, sl::REFERENCE_FRAME::WORLD);

    DEBUG_PT(
      "Sensor POSE (`sl::Camera`) [%s -> %s]:\n%s",
      mLeftCamFrameId.c_str(), mMapFrameId.c_str(),
      camera_pose.pose_data.getInfos().c_str());
  }

  if (isTrackedPoseValid()) {
    double roll, pitch, yaw;
    tf2::Matrix3x3(tf2::Quaternion(quat.ox, quat.oy, quat.oz, quat.ow))
    .getRPY(roll, pitch, yaw);

    tf2::Transform map_to_sens_transf;
    map_to_sens_transf.setOrigin(
      tf2::Vector3(translation(0), translation(1), translation(2)));
    map_to_sens_transf.setRotation(
      tf2::Quaternion(quat(0), quat(1), quat(2), quat(3)));

    mMap2BaseTransf =
      map_to_sens_transf * mSensor2PoseTransf;    // Base position in map frame

    if (mTwoDMode) {
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 51
      tf2::Vector3 tr_2d = mMap2BaseTransf.getOrigin();
      tr_2d.setZ(mFixedZValue);
      mMap2BaseTransf.setOrigin(tr_2d);

      tf2::Matrix3x3(mMap2BaseTransf.getRotation()).getRPY(roll, pitch, yaw);

      tf2::Quaternion quat_2d;
      quat_2d.setRPY(0.0, 0.0, yaw);

      mMap2BaseTransf.setRotation(quat_2d);
#else
      if (mPosTrkMode != sl::POSITIONAL_TRACKING_MODE::GEN_3) {
        tf2::Vector3 tr_2d = mMap2BaseTransf.getOrigin();
        tr_2d.setZ(mFixedZValue);
        mMap2BaseTransf.setOrigin(tr_2d);

        tf2::Matrix3x3(mMap2BaseTransf.getRotation()).getRPY(roll, pitch, yaw);

        tf2::Quaternion quat_2d;
        quat_2d.setRPY(0.0, 0.0, yaw);

        mMap2BaseTransf.setRotation(quat_2d);
      } else if (fabs(mFixedZValue) > 1e-6) {
        tf2::Vector3 tr_2d = mMap2BaseTransf.getOrigin();
        tr_2d.setZ(mFixedZValue);
        mMap2BaseTransf.setOrigin(tr_2d);
      }
#endif
    }

    // double roll, pitch, yaw;
    tf2::Matrix3x3(mMap2BaseTransf.getRotation()).getRPY(roll, pitch, yaw);

    DEBUG_PT(
      "=== Base POSE [%s -> %s] - {%.3f,%.3f,%.3f} {%.3f,%.3f,%.3f}",
      mMapFrameId.c_str(), mBaseFrameId.c_str(),
      mMap2BaseTransf.getOrigin().x(), mMap2BaseTransf.getOrigin().y(),
      mMap2BaseTransf.getOrigin().z(), roll * RAD2DEG, pitch * RAD2DEG,
      yaw * RAD2DEG);

    // Transformation from map to odometry frame
    mMap2OdomTransf = mMap2BaseTransf * mOdom2BaseTransf.inverse();

    tf2::Matrix3x3(mMap2OdomTransf.getRotation()).getRPY(roll, pitch, yaw);

    DEBUG_PT(
      "+++ Diff [%s -> %s] - {%.3f,%.3f,%.3f} {%.3f,%.3f,%.3f}",
      mMapFrameId.c_str(), mOdomFrameId.c_str(),
      mMap2OdomTransf.getOrigin().x(), mMap2OdomTransf.getOrigin().y(),
      mMap2OdomTransf.getOrigin().z(), roll * RAD2DEG, pitch * RAD2DEG,
      yaw * RAD2DEG);


    // Publish Pose message
    publishPose();
    if (mPublish3DLandmarks) {
      if (mFrameSkipCountLandmarks == 0) {
        publishPoseLandmarks();
        mFrameSkipCountLandmarks = mPublishLandmarkSkipFrame;
      } else {
        mFrameSkipCountLandmarks--;
      }
    }
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
    // Motion prior links, about once per second
    if (mPubMotionPriorLinks) {
      if (mFrameSkipCountMpLinks <= 0) {
        publishMotionPriorLinks();
        mFrameSkipCountMpLinks = mCamGrabFrameRate;
      } else {
        mFrameSkipCountMpLinks--;
      }
    }
#endif
    mPosTrackingReady = true;
  }
}

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
void ZedCamera::publishMotionPriorLinks()
{
  size_t sub_count = 0;
  try {
    sub_count = mPubMotionPriorLinks->get_subscription_count();
  } catch (...) {
    rcutils_reset_error();
    return;
  }
  if (sub_count == 0) {
    return;
  }

  std::map<uint64_t, sl::MotionPriorLink> links;
  std::map<uint64_t, sl::KeyFrame> keyframes;
  if (mZed->getPositionalTrackingMotionPriorLinks(links) != sl::ERROR_CODE::SUCCESS ||
    mZed->getPositionalTrackingKeyframes(keyframes) != sl::ERROR_CODE::SUCCESS)
  {
    DEBUG_PT("publishMotionPriorLinks: links or keyframes not available");
    return;
  }

  // One segment per link, between the positions of its two keyframes, colored
  // by how the motion prior holds it: green OK, yellow DEFERRED, red REJECTED
  auto marker = std::make_unique<visualization_msgs::msg::Marker>();
  marker->header.stamp = mUsePubTimestamps ? get_clock()->now() : mFrameTimestamp;
  marker->header.frame_id = mMapFrameId;
  marker->ns = "motion_prior_links";
  marker->id = 0;
  marker->type = visualization_msgs::msg::Marker::LINE_LIST;
  marker->action = visualization_msgs::msg::Marker::ADD;
  marker->pose.orientation.w = 1.0;
  marker->scale.x = 0.02;
  for (const auto & [id, link] : links) {
    (void)id;
    auto from = keyframes.find(link.from_keyframe_id);
    auto to = keyframes.find(link.to_keyframe_id);
    if (from == keyframes.end() || to == keyframes.end()) {
      continue;
    }
    std_msgs::msg::ColorRGBA color;
    color.a = 1.0f;
    switch (link.status) {
      case sl::RELATIVE_POSE_FUSION_STATUS::OK:
        color.g = 1.0f;
        break;
      case sl::RELATIVE_POSE_FUSION_STATUS::DEFERRED:
        color.r = 1.0f;
        color.g = 1.0f;
        break;
      default:
        color.r = 1.0f;
        break;
    }
    for (const auto * kf : {&from->second, &to->second}) {
      const sl::Translation t = kf->pose.getTranslation();
      geometry_msgs::msg::Point pt;
      pt.x = t.x;
      pt.y = t.y;
      pt.z = t.z;
      marker->points.push_back(pt);
      marker->colors.push_back(color);
    }
  }

  try {
    mPubMotionPriorLinks->publish(std::move(marker));
  } catch (std::system_error & e) {
    DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
  } catch (...) {
    DEBUG_STREAM_COMM("Message publishing generic exception: ");
  }
}

#endif
void ZedCamera::publishPoseStatus()
{
  size_t statusSub = 0;

  try {
    statusSub = mPubPoseStatus ? mPubPoseStatus->get_subscription_count() : 0;
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_PT("publishPose: Exception while counting subscribers");
    return;
  }

  if (statusSub > 0) {
    auto msg = std::make_unique<zed_msgs::msg::PosTrackStatus>();
    msg->odometry_status = static_cast<uint8_t>(mPosTrackingStatus.odometry_status);
    msg->spatial_memory_status = static_cast<uint8_t>(mPosTrackingStatus.spatial_memory_status);
    // Deprecated field, kept for backward compatibility: `sl::POSITIONAL_TRACKING_STATE`
    msg->status = static_cast<uint8_t>(mPosTrackingState);
#if defined(ZED_MSGS_POSE_CONFIDENCE_AVAIL) && \
    (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 54
    // Cached by processPose(); -1 until the first pose is retrieved.
    // Clamp to [0,100] to avoid wrap-around in the uint8 message field.
    msg->pose_confidence = static_cast<uint8_t>(std::clamp(mPoseConfidence.load(), 0, 100));
#endif
#if defined(ZED_MSGS_FUSION_STATUS_AVAIL)
    msg->tracking_fusion_status =
      static_cast<uint8_t>(mPosTrackingStatus.tracking_fusion_status);
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
    msg->motion_prior_status =
      static_cast<uint8_t>(mPosTrackingStatus.relative_pose_fusion_status);
#endif
#endif

    try {
      if (mPubPoseStatus) {mPubPoseStatus->publish(std::move(msg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  }
}

void ZedCamera::publishGnssPoseStatus()
{
  size_t statusSub = 0;

  try {
    statusSub = mPubGnssPoseStatus ? mPubGnssPoseStatus->get_subscription_count() : 0;
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_PT("publishPose: Exception while counting subscribers");
    return;
  }

  if (statusSub > 0) {
    auto msg = std::make_unique<zed_msgs::msg::GnssFusionStatus>();

    msg->gnss_fusion_status = static_cast<uint8_t>(mFusedPosTrackingStatus.gnss_fusion_status);

    try {
      if (mPubGnssPoseStatus) {mPubGnssPoseStatus->publish(std::move(msg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  }
}

void ZedCamera::publishGeoPoseStatus()
{
  size_t statusSub = 0;

  try {
    statusSub = mPubGeoPoseStatus ? mPubGeoPoseStatus->get_subscription_count() : 0;
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_PT("publishPose: Exception while counting subscribers");
    return;
  }

  if (statusSub > 0) {
    auto msg = std::make_unique<zed_msgs::msg::GnssFusionStatus>();

    msg->gnss_fusion_status =
      static_cast<uint8_t>(mFusedPosTrackingStatus.gnss_fusion_status);

    try {
      if (mPubGeoPoseStatus) {mPubGeoPoseStatus->publish(std::move(msg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  }
}

void ZedCamera::publishPoseLandmarks()
{
  size_t landmarksSub = 0;

  try {
#ifdef FOUND_POINT_CLOUD_TRANSPORT
    landmarksSub = mPub3DLandmarks.getNumSubscribers();
#else
    landmarksSub = mPub3DLandmarks ? mPub3DLandmarks->get_subscription_count() : 0;
#endif
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_PT("publishPose: Exception while counting subscribers");
    return;
  }

  DEBUG_STREAM_PT(
    " * [publishPoseLandmarks] Subscribers to topic '" << mPointcloud3DLandmarksTopic << "': " <<
      landmarksSub);

  if (landmarksSub > 0) {
    std::map<uint64_t, sl::Landmark> map_lm3d;
    std::vector<sl::Landmark2D> map_lm2d;
    auto res1 = mZed->getPositionalTrackingLandmarks(map_lm3d); // 3D landmarks (all the landmarks in world coords)
    auto res2 = mZed->getPositionalTrackingLandmarks2D(map_lm2d); // 2D landmarks (currently tracked in image)

    if (res1 != sl::ERROR_CODE::SUCCESS) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        " * [publishPoseLandmarks] getPositionalTrackingLandmarks error: " <<
          sl::toString(res1));
      return;
    }
    if (res2 != sl::ERROR_CODE::SUCCESS) {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        " * [publishPoseLandmarks] getPositionalTrackingLandmarks2D error: " <<
          sl::toString(res2));
      return;
    }

    auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();

    // Initialize Point Cloud message
    // https://github.com/ros/common_msgs/blob/jade-devel/sensor_msgs/include/sensor_msgs/point_cloud2_iterator.h

    int ptsCount = map_lm3d.size();

    DEBUG_STREAM_PT(" * [publishPoseLandmarks] " << ptsCount << " landmarks to publish");

    if (ptsCount == 0) {
      DEBUG_STREAM_PT(" * [publishPoseLandmarks] No landmarks to publish, skipping...");
      return;
    }

    if (mSvoMode) {
      msg->header.stamp = mUsePubTimestamps ? get_clock()->now() : mFrameTimestamp;
    } else if (mSimMode) {
      if (mUseSimTime) {
        msg->header.stamp = mUsePubTimestamps ? get_clock()->now() : mFrameTimestamp;
      } else {
        msg->header.stamp = mUsePubTimestamps ? get_clock()->now() : sl_tools::slTime2Ros(
          mMatCloud.timestamp);
      }
    } else {
      msg->header.stamp = mUsePubTimestamps ? get_clock()->now() : sl_tools::slTime2Ros(
        mMatCloud.timestamp);
    }

    msg->header.frame_id = mMapFrameId;      // Set the header values of the ROS message

    int val = 1;
    msg->is_bigendian = !(*reinterpret_cast<char *>(&val) == 1);
    msg->is_dense = true;

    msg->width = ptsCount;
    msg->height = 1;

    sensor_msgs::PointCloud2Modifier modifier(*(msg.get()));
    modifier.setPointCloud2Fields(
      4,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "rgb", 1, sensor_msgs::msg::PointField::FLOAT32);

    DEBUG_STREAM_PT(
      " * [publishPoseLandmarks] PointCloud2 msg - Width: " << msg->width <<
        " - Height: " << msg->height <<
        " - PointStep: " << msg->point_step <<
        " - RowStep: " << msg->row_step <<
        " - Data size: " << msg->data.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*msg, "z");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_r(*msg, "r");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_g(*msg, "g");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_b(*msg, "b");
    sensor_msgs::PointCloud2Iterator<uint8_t> iter_a(*msg, "a");

    for (const auto & landmark : map_lm3d) {
      // ----> Set the landmark coordinates
      *iter_x = landmark.second.position.x;
      *iter_y = landmark.second.position.y;
      *iter_z = landmark.second.position.z;
      // <---- Set the landmark coordinates
      // ----> Set the landmark color (green if tracked in 2D, red if not)
      // If a landmark is listed in the 2D landmarks, it means that it is currently tracked, so that we can color it in green
      if (std::any_of(
          map_lm2d.begin(), map_lm2d.end(),
          [&landmark](const sl::Landmark2D & lm2d) {return lm2d.id == landmark.first;}))
      {
        *iter_r = 63;
        *iter_g = 255;
        *iter_b = 67;
        *iter_a = 255;
      } else {
        *iter_r = 255;
        *iter_g = 100;
        *iter_b = 100;
        *iter_a = 150;
      }
      // <---- Set the landmark color (green if tracked in 2D, red if not)

      // Increment iterators
      ++iter_x;
      ++iter_y;
      ++iter_z;
      ++iter_r;
      ++iter_g;
      ++iter_b;
      ++iter_a;
    }

    // Pointcloud publishing
    DEBUG_PT(" * [publishPoseLandmarks] Publishing LANDMARK 3D POINT CLOUD message");

#ifdef FOUND_POINT_CLOUD_TRANSPORT
    try {
      mPub3DLandmarks.publish(std::move(msg));
    } catch (std::system_error & e) {
      DEBUG_STREAM_PT(" * [publishPoseLandmarks] Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_PT(" * [publishPoseLandmarks] Message publishing generic exception");
    }
#else
    try {
      if (mPub3DLandmarks) {
        mPub3DLandmarks->publish(std::move(msg));
      } else {
        DEBUG_STREAM_PT(" * [publishPoseLandmarks] Publisher not initialized");
      }
    } catch (std::system_error & e) {
      DEBUG_STREAM_PT(" * [publishPoseLandmarks] Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_PT(" * [publishPoseLandmarks] Message publishing generic exception");
    }
#endif
  }
}

void ZedCamera::publishPose()
{
  size_t poseSub = 0;
  size_t poseCovSub = 0;

  try {
    poseSub = mPubPose ? mPubPose->get_subscription_count() : 0;
    poseCovSub = mPubPoseCov ? mPubPoseCov->get_subscription_count() : 0;
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_PT("publishPose: Exception while counting subscribers");
    return;
  }

  tf2::Transform base_pose;
  base_pose.setIdentity();

  base_pose = mMap2BaseTransf;

  std_msgs::msg::Header header;
  header.stamp = mUsePubTimestamps ? get_clock()->now() : mFrameTimestamp;
  header.frame_id = mMapFrameId;   // frame

  geometry_msgs::msg::Pose pose;

  // Add all value in Pose message
  pose.position.x = mMap2BaseTransf.getOrigin().x();
  pose.position.y = mMap2BaseTransf.getOrigin().y();
  pose.position.z = mMap2BaseTransf.getOrigin().z();
  pose.orientation.x = mMap2BaseTransf.getRotation().x();
  pose.orientation.y = mMap2BaseTransf.getRotation().y();
  pose.orientation.z = mMap2BaseTransf.getRotation().z();
  pose.orientation.w = mMap2BaseTransf.getRotation().w();

  if (poseSub > 0) {
    auto poseNoCov = std::make_unique<geometry_msgs::msg::PoseStamped>();

    poseNoCov->header = header;
    poseNoCov->pose = pose;

    // Publish pose stamped message
    DEBUG_STREAM_PT("Publishing POSE NO COV message");
    try {
      if (mPubPose) {mPubPose->publish(std::move(poseNoCov));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  }

  if (mPublishPoseCov) {
    if (poseCovSub > 0) {
      auto poseCov = std::make_unique<geometry_msgs::msg::PoseWithCovarianceStamped>();

      poseCov->header = header;
      poseCov->pose.pose = pose;

      // Odometry pose covariance if available

      for (size_t i = 0; i < poseCov->pose.covariance.size(); i++) {
        poseCov->pose.covariance[i] =
          static_cast<double>(mLastZedPose.pose_covariance[i]);
        if (mTwoDMode) {
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 51
          if ((i >= 2 && i <= 4) || (i >= 8 && i <= 10) ||
            (i >= 12 && i <= 29) || (i >= 32 && i <= 34))
          {
            poseCov->pose.covariance[i] =
              1e-9;    // Very low covariance if 2D mode
          }
#else
          if (mPosTrkMode != sl::POSITIONAL_TRACKING_MODE::GEN_3) {
            if ((i >= 2 && i <= 4) || (i >= 8 && i <= 10) ||
              (i >= 12 && i <= 29) || (i >= 32 && i <= 34))
            {
              poseCov->pose.covariance[i] =
                1e-9;    // Very low covariance if 2D mode
            }
          }
#endif
        }
      }

      // Publish pose with covariance stamped message
      DEBUG_STREAM_PT("Publishing POSE COV message");
      try {
        if (mPubPoseCov) {mPubPoseCov->publish(std::move(poseCov));}
      } catch (std::system_error & e) {
        DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
      } catch (...) {
        DEBUG_STREAM_COMM("Message publishing generic exception: ");
      }
    }
  }
}

void ZedCamera::processGeoPose()
{
  if (!mGnssMsgReceived) {
    return;
  }

  if (!mGnssFusionEnabled) {
    return;
  }

  if (!mGnss2BaseTransfValid) {
    getGnss2BaseTransform();
  }

  // Update GeoPose
  mFusion.getGeoPose(mLastGeoPose);

  // ----> Update GeoPose status
  mFusedPosTrackingStatus = mFusion.getFusedPositionalTrackingStatus();
  publishGeoPoseStatus();

  // Logged on change only: this runs at every frame
  const bool gnss_status_changed =
    mFusedPosTrackingStatus.gnss_fusion_status != mGnssStatusLogged;
  mGnssStatusLogged = mFusedPosTrackingStatus.gnss_fusion_status;
  if (mFusedPosTrackingStatus.gnss_fusion_status !=
    sl::GNSS_FUSION_STATUS::OK)
  {
    if (gnss_status_changed) {
      RCLCPP_INFO_STREAM(
        get_logger(),
        "GNSS fusion status: " << sl::toString(
          mFusedPosTrackingStatus.gnss_fusion_status));
    }
    mGnssInitGood = false;
  }
  // <---- Update GeoPose status

  // ----> Setup Lat/Long
  double altitude = mLastGeoPose.latlng_coordinates.getAltitude();
  if (mGnssZeroAltitude) {
    altitude = 0.0;
  }
  mLastLatLongPose.setCoordinates(
    mLastGeoPose.latlng_coordinates.getLatitude(),
    mLastGeoPose.latlng_coordinates.getLongitude(), altitude, true);

  mLastHeading = mLastGeoPose.heading;
  // <---- Setup Lat/Long

  // Get ECEF
  sl::GeoConverter::latlng2ecef(mLastLatLongPose, mLastEcefPose);

  // Get UTM
  sl::GeoConverter::latlng2utm(mLastLatLongPose, mLastUtmPose);

  DEBUG_GNSS("Good GNSS localization:");
  DEBUG_GNSS(
    " * ECEF: %.6f m, %.6f m, %.6f m", mLastEcefPose.x,
    mLastEcefPose.y, mLastEcefPose.z);
  DEBUG_GNSS(
    " * Lat. Long.: %.6f°, %.6f°,%.3f m", mLastLatLongPose.getLatitude(false),
    mLastLatLongPose.getLongitude(false), mLastLatLongPose.getAltitude());
  DEBUG_GNSS(" * Heading: %.3f°", mLastHeading * RAD2DEG);
  DEBUG_GNSS(
    " * UTM: %.5f m, %.5f m, %.5f°, %s", mLastUtmPose.easting,
    mLastUtmPose.northing, mLastUtmPose.gamma,
    mLastUtmPose.UTMZone.c_str());

  // If calibration is not good me must update the `utm -> map` transform
  if (!mGnssInitGood) {
    mInitLatLongPose = mLastLatLongPose;

    if (mFusedPosTrackingStatus.gnss_fusion_status == sl::GNSS_FUSION_STATUS::OK) {
      mGnssInitGood = true;
    } else {
      mGnssInitGood = false;
    }

    // Re-initialized at every frame until the GNSS calibration is good: log on change only
    if (gnss_status_changed) {
      RCLCPP_INFO(get_logger(), "GNSS reference localization initialized");
    }

    // ----> Create (static) transform UTM to MAP
    // Add only Heading to pose
    tf2::Quaternion pose_quat_yaw;
    pose_quat_yaw.setRPY(0.0, 0.0, mLastHeading);
    mLastHeadingQuat = pose_quat_yaw;

    // Set UTM transform
    // Get position from ZED SDK UTM pose
    mMap2UtmTransf.setOrigin(
      tf2::Vector3(
        mLastUtmPose.easting, mLastUtmPose.northing,
        mLastGeoPose.latlng_coordinates.getAltitude()));
    mMap2UtmTransf.setRotation(pose_quat_yaw);
    // ----> Create (static) transform UTM to MAP

    mMap2UtmTransfValid = true;

    if (!mUtmAsParent) {
      tf2::Transform map2utmInverse = mMap2UtmTransf.inverse();

      double roll, pitch, yaw;
      tf2::Matrix3x3(map2utmInverse.getRotation()).getRPY(roll, pitch, yaw);

      RCLCPP_INFO_EXPRESSION(
        get_logger(), gnss_status_changed, " Static transform UTM to MAP [%s -> %s]",
        mUtmFrameId.c_str(), mMapFrameId.c_str());
      RCLCPP_INFO_EXPRESSION(
        get_logger(), gnss_status_changed, "  * Translation: {%.3f,%.3f,%.3f}",
        map2utmInverse.getOrigin().x(),
        map2utmInverse.getOrigin().y(),
        map2utmInverse.getOrigin().z());
      RCLCPP_INFO_EXPRESSION(
        get_logger(), gnss_status_changed, "  * Rotation: {%.3f,%.3f,%.3f}",
        roll * RAD2DEG, pitch * RAD2DEG, yaw * RAD2DEG);
    } else {
      double roll, pitch, yaw;
      tf2::Matrix3x3(mMap2UtmTransf.getRotation()).getRPY(roll, pitch, yaw);

      RCLCPP_INFO_EXPRESSION(
        get_logger(), gnss_status_changed, " Static transform MAP to UTM [%s -> %s]",
        mMapFrameId.c_str(), mUtmFrameId.c_str());
      RCLCPP_INFO_EXPRESSION(
        get_logger(), gnss_status_changed, "  * Translation: {%.3f,%.3f,%.3f}",
        mMap2UtmTransf.getOrigin().x(),
        mMap2UtmTransf.getOrigin().y(),
        mMap2UtmTransf.getOrigin().z());
      RCLCPP_INFO_EXPRESSION(
        get_logger(), gnss_status_changed, "  * Rotation: {%.3f,%.3f,%.3f}",
        roll * RAD2DEG, pitch * RAD2DEG, yaw * RAD2DEG);
    }
  }

  if (mMap2UtmTransfValid && mPublishUtmTf) {
    // Publish the transform
    // Note: we cannot use a static TF publisher because IPC is enabled
    geometry_msgs::msg::TransformStamped transformStamped;

    transformStamped.header.stamp =
      mUsePubTimestamps ?
      get_clock()->now() :
      (mFrameTimestamp + rclcpp::Duration(0, mTfOffset * 1e9));
    transformStamped.header.frame_id = mUtmAsParent ? mUtmFrameId : mMapFrameId;
    transformStamped.child_frame_id = mUtmAsParent ? mMapFrameId : mUtmFrameId;

    // conversion from Transform to message
    transformStamped.transform = mUtmAsParent ?
      (tf2::toMsg(mMap2UtmTransf)) :
      (tf2::toMsg(mMap2UtmTransf.inverse()));

    mTfBroadcaster->sendTransform(transformStamped);

    // Debug info
    if (_debugTf) {
      double roll, pitch, yaw;
      tf2::Matrix3x3(
        tf2::Quaternion(
          transformStamped.transform.rotation.x,
          transformStamped.transform.rotation.y,
          transformStamped.transform.rotation.z,
          transformStamped.transform.rotation.w))
      .getRPY(roll, pitch, yaw);
      DEBUG_STREAM_TF(
        transformStamped.header.stamp.sec << "." << transformStamped.header.stamp.nanosec
                                          << " - TF ["
                                          << transformStamped.header.frame_id << " -> "
                                          << transformStamped.child_frame_id << "] Position: ("
                                          << transformStamped.transform.translation.x << ", "
                                          << transformStamped.transform.translation.y << ", "
                                          << transformStamped.transform.translation.z
                                          << ") - Orientation RPY: (" << roll * RAD2DEG << ", "
                                          << pitch * RAD2DEG << ", " << yaw * RAD2DEG << ")");
    }
  }

  publishGnssPose();
}

void ZedCamera::publishGnssPose()
{
  DEBUG_GNSS("=== publishGnssPose ===");

  size_t gnssSub = 0;
  size_t geoPoseSub = 0;
  size_t fusedFixSub = 0;
  size_t originFixSub = 0;

  try {
    gnssSub = mPubGnssPose ? mPubGnssPose->get_subscription_count() : 0;
    geoPoseSub = mPubGeoPose ? mPubGeoPose->get_subscription_count() : 0;
    fusedFixSub = mPubFusedFix ? mPubFusedFix->get_subscription_count() : 0;
    originFixSub = mPubOriginFix ? mPubOriginFix->get_subscription_count() : 0;
  } catch (...) {
    rcutils_reset_error();
    DEBUG_GNSS("publishGnssPose: Exception while counting subscribers");
    return;
  }

  if (gnssSub > 0) {
    auto msg = std::make_unique<nav_msgs::msg::Odometry>();

    msg->header.stamp =
      mUsePubTimestamps ? get_clock()->now() : mFrameTimestamp;
    msg->header.frame_id = mMapFrameId;
    msg->child_frame_id = poseFrameId();

    // Add all value in odometry message
    msg->pose.pose.position.x = mMap2BaseTransf.getOrigin().x();
    msg->pose.pose.position.y = mMap2BaseTransf.getOrigin().y();
    msg->pose.pose.position.z = mMap2BaseTransf.getOrigin().z();
    msg->pose.pose.orientation.x = mMap2BaseTransf.getRotation().x();
    msg->pose.pose.orientation.y = mMap2BaseTransf.getRotation().y();
    msg->pose.pose.orientation.z = mMap2BaseTransf.getRotation().z();
    msg->pose.pose.orientation.w = mMap2BaseTransf.getRotation().w();

    // Odometry pose covariance
    for (size_t i = 0; i < msg->pose.covariance.size(); i++) {
      msg->pose.covariance[i] =
        static_cast<double>(mLastZedPose.pose_covariance[i]);

      if (mTwoDMode) {
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 51
        if (i == 14 || i == 21 || i == 28) {
          msg->pose.covariance[i] = 1e-9;   // Very low covariance if 2D mode
        } else if ((i >= 2 && i <= 4) || (i >= 8 && i <= 10) ||
          (i >= 12 && i <= 13) || (i >= 15 && i <= 16) ||
          (i >= 18 && i <= 20) || (i == 22) || (i >= 24 && i <= 27))
        {
          msg->pose.covariance[i] = 0.0;
        }
#else
        if (mPosTrkMode != sl::POSITIONAL_TRACKING_MODE::GEN_3) {
          if (i == 14 || i == 21 || i == 28) {
            msg->pose.covariance[i] = 1e-9;  // Very low covariance if 2D mode
          } else if ((i >= 2 && i <= 4) || (i >= 8 && i <= 10) ||
            (i >= 12 && i <= 13) || (i >= 15 && i <= 16) ||
            (i >= 18 && i <= 20) || (i == 22) ||
            (i >= 24 && i <= 27))
          {
            msg->pose.covariance[i] = 0.0;
          }
        }
#endif
      }
    }

    // Publish gnss message
    // DEBUG_GNSS("Publishing GNSS pose message");
    try {
      if (mPubGnssPose) {mPubGnssPose->publish(std::move(msg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  }

  if (geoPoseSub > 0) {
    auto msg = std::make_unique<geographic_msgs::msg::GeoPoseStamped>();

    msg->header.stamp =
      mUsePubTimestamps ? get_clock()->now() : mFrameTimestamp;
    msg->header.frame_id = mMapFrameId;

    // Latest Lat Long data
    msg->pose.position.latitude = mLastLatLongPose.getLatitude(false);
    msg->pose.position.longitude = mLastLatLongPose.getLongitude(false);
    msg->pose.position.altitude = mLastLatLongPose.getAltitude();

    // Latest Heading Quaternion
    msg->pose.orientation.x = mLastHeadingQuat.getX();
    msg->pose.orientation.y = mLastHeadingQuat.getY();
    msg->pose.orientation.z = mLastHeadingQuat.getZ();
    msg->pose.orientation.w = mLastHeadingQuat.getW();

    // Publish gnss message
    // DEBUG_GNSS("Publishing GeoPose message");
    try {
      if (mPubGeoPose) {mPubGeoPose->publish(std::move(msg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  }

  if (fusedFixSub > 0) {
    auto msg = std::make_unique<sensor_msgs::msg::NavSatFix>();

    msg->header.stamp =
      mUsePubTimestamps ? get_clock()->now() :
      mFrameTimestamp;
    msg->header.frame_id = mMapFrameId;

    msg->status.status = sensor_msgs::msg::NavSatStatus::STATUS_SBAS_FIX;
    msg->status.service = mGnssService;
    msg->latitude = mLastLatLongPose.getLatitude(false);
    msg->longitude = mLastLatLongPose.getLongitude(false);
    msg->altitude = mLastLatLongPose.getAltitude();

    // ----> Covariance
    // Extract 3x3 position submatrix from 6x6 row-major pose covariance
    // pose_covariance is [tx,ty,tz,rx,ry,rz], we need the upper-left 3x3
    msg->position_covariance_type =
      sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_KNOWN;
    for (size_t r = 0; r < 3; r++) {
      for (size_t c = 0; c < 3; c++) {
        msg->position_covariance[r * 3 + c] =
          static_cast<double>(mLastZedPose.pose_covariance[r * 6 + c]);
      }
    }

    if (mTwoDMode) {
      bool apply2d = true;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
      if (mPosTrkMode == sl::POSITIONAL_TRACKING_MODE::GEN_3) {
        apply2d = false;
      }
#endif
      if (apply2d) {
        // Zero out z-related cross terms (row 2 and col 2), set cov(z,z) small
        msg->position_covariance[2] = 0.0;  // cov(x,z)
        msg->position_covariance[5] = 0.0;  // cov(y,z)
        msg->position_covariance[6] = 0.0;  // cov(z,x)
        msg->position_covariance[7] = 0.0;  // cov(z,y)
        msg->position_covariance[8] = 1e-9; // cov(z,z) very low in 2D mode
      }
    }
    // <---- Covariance

    // Publish Fused Fix message
    // DEBUG_GNSS("Publishing Fused Fix message");ù
    try {
      if (mPubFusedFix) {mPubFusedFix->publish(std::move(msg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  }

  if (originFixSub > 0) {
    auto msg = std::make_unique<sensor_msgs::msg::NavSatFix>();

    msg->header.stamp = mUsePubTimestamps ?
      get_clock()->now() :
      mFrameTimestamp;
    msg->header.frame_id =
      mGnssOriginFrameId;

    msg->status.status = sensor_msgs::msg::NavSatStatus::STATUS_SBAS_FIX;
    msg->status.service = mGnssService;
    msg->latitude = mInitLatLongPose.getLatitude(false);
    msg->longitude = mInitLatLongPose.getLongitude(false);
    msg->altitude = mInitLatLongPose.getAltitude();

    // ----> Covariance
    msg->position_covariance_type =
      sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
    for (size_t i = 0; i < msg->position_covariance.size(); i++) {
      msg->position_covariance[i] = -1.0;
    }
    // <---- Covariance

    // Publish Fused Fix message
    // DEBUG_GNSS("Publishing Fused Fix message");
    try {
      if (mPubOriginFix) {mPubOriginFix->publish(std::move(msg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  }
}

bool ZedCamera::isPosTrackingRequired()
{
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 52
  // With ZED SDK v5.2 we can use Positional Tracking `GEN_3` even if depth is
  // disabled
  if (mDepthDisabled && mPosTrkMode != sl::POSITIONAL_TRACKING_MODE::GEN_3) {
#else
  if (mDepthDisabled) {
#endif
    DEBUG_ONCE_PT("POS. TRACKING not required: Depth disabled (unless GEN3 mode).");
    return false;
  }

  if (mPosTrackingEnabled) {
    DEBUG_ONCE_PT("POS. TRACKING required: enabled by param.");
    return true;
  }

  if (mPublishTF) {
    DEBUG_ONCE_PT("POS. TRACKING required: enabled by TF param.");

    if (!mPosTrackingEnabled) {
      RCLCPP_WARN_ONCE(
        get_logger(),
        "POSITIONAL TRACKING disabled in the parameters, but forced to "
        "ENABLE because required by `pos_tracking.publish_tf: true`");
    }
    return true;
  }

  if (mDepthStabilization != 0) {  // -1 = SDK default (> 0), so also forces tracking
    DEBUG_ONCE_PT(
      "POS. TRACKING required: enabled by depth stabilization param.");

#if ((ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 52)
    if (mDepthStabilization < 0) {
      mDepthStabilization = 30; // Set a default value if stabilization is enabled with the SDK default setting
    }
#endif

    if (!mPosTrackingEnabled) {
      RCLCPP_WARN_ONCE(
        get_logger(),
        "POSITIONAL TRACKING disabled in the parameters, but forced to "
        "ENABLE because required by `depth.depth_stabilization > 0 or -1 (SDK default)`");
    }

    return true;
  }

  if (mMappingEnabled) {
    DEBUG_ONCE_PT("POS. TRACKING required: enabled by mapping");

    if (!mPosTrackingEnabled) {
      RCLCPP_WARN_ONCE(
        get_logger(),
        "POSITIONAL TRACKING disabled in the parameters, but forced to "
        "ENABLE because required by `mapping.mapping_enabled: true`");
    }

    return true;
  }

  if (mObjDetEnabled && mObjDetTracking) {
    DEBUG_ONCE_PT("POS. TRACKING required: enabled by object detection.");

    if (!mPosTrackingEnabled) {
      RCLCPP_WARN_ONCE(
        get_logger(),
        "POSITIONAL TRACKING disabled in the parameters, but forced to "
        "ENABLE because required by `object_detection.enable_tracking: true`");
    }

    return true;
  }

  if (mBodyTrkEnabled && mBodyTrkEnableTracking) {
    DEBUG_ONCE_PT("POS. TRACKING required: enabled by body tracking.");

    if (!mPosTrackingEnabled) {
      RCLCPP_WARN_ONCE(
        get_logger(),
        "POSITIONAL TRACKING disabled in the parameters, but forced to "
        "ENABLE because required by `body_tracking.enable_tracking: true`");
    }

    return true;
  }

  if (!updatePosTrackingSubscribers()) {
    RCLCPP_WARN(
      get_logger(),
      "isPosTrackingRequired: Exception while counting subscribers");
    return false;
  }

  if (mPosTrackingSubCount > 0) {
    DEBUG_ONCE_PT("POS. TRACKING required: topic subscribed.");
    return true;
  }

  if (mZed->isPositionalTrackingEnabled()) {

    DEBUG_ONCE_PT("POS. TRACKING required: enabled by ZED SDK.");

    RCLCPP_WARN_ONCE(
      get_logger(),
      "POSITIONAL TRACKING disabled in the parameters, enabled by the ZED SDK because required by one of the modules.");

    return true;
  }

  DEBUG_ONCE_PT("POS. TRACKING not required.");
  return false;
}

bool ZedCamera::updatePosTrackingSubscribers(bool force)
{
  constexpr auto kSubQueryInterval = std::chrono::milliseconds(200);
  auto now = std::chrono::steady_clock::now();

  if (!force && mPosTrackingSubCountInit &&
    (now - mLastPosTrackingSubCountQuery) < kSubQueryInterval)
  {
    return true;
  }

  mLastPosTrackingSubCountQuery = now;
  mPosTrackingSubCountInit = true;
  mPosTrackingSubCount = 0;

  try {
    if (mPubPose) {mPosTrackingSubCount += mPubPose->get_subscription_count();}
    if (mPubPoseCov) {mPosTrackingSubCount += mPubPoseCov->get_subscription_count();}
    if (mPubPosePath) {mPosTrackingSubCount += mPubPosePath->get_subscription_count();}
    if (mPubOdom) {mPosTrackingSubCount += mPubOdom->get_subscription_count();}
    if (mPubOdomPath) {mPosTrackingSubCount += mPubOdomPath->get_subscription_count();}
  } catch (...) {
    rcutils_reset_error();
    return false;
  }

  return true;
}

void ZedCamera::callback_pubTemp()
{
  auto cam_lock = lockCameraForCallback();
  if (!cam_lock.owns_lock()) {
    return;
  }

  DEBUG_STREAM_ONCE_SENS("Temperatures callback called");

  if (mGrabStatus != sl::ERROR_CODE::SUCCESS && mGrabStatus != sl::ERROR_CODE::CORRUPTED_FRAME) {
    // No sleep here: it would block every other callback of the node, and the
    // timer calls this again in a second
    DEBUG_SENS("Camera not ready. Temperature data not published");
    return;
  }

  if (sl_tools::isZED(mCamRealModel) || sl_tools::isZEDM(mCamRealModel)) {
    DEBUG_SENS(
      "callback_pubTemp: the callback should never be called for the ZED "
      "or "
      "ZEDM camera models!");
    return;
  }

  // ----> Always update temperature values for diagnostic
  // IMAGE reference: also available from an SVO v1 or a stream without high
  // frequency IMU data, which refuse CURRENT
  sl::SensorsData sens_data;
  sl::ERROR_CODE err =
    mZed->getSensorsData(sens_data, sl::TIME_REFERENCE::IMAGE);
  if (err != sl::ERROR_CODE::SUCCESS) {
    // Only warn if not in SVO mode or if the error is not a benign sensor
    // unavailability
    if (!mSvoMode || err != sl::ERROR_CODE::SENSORS_NOT_AVAILABLE) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "[callback_pubTemp] sl::getSensorsData error: "
          << sl::toString(err).c_str());
    }
    return;
  }

  if (sl_tools::isZED2OrZED2i(mCamRealModel)) {
    sens_data.temperature.get(
      sl::SensorsData::TemperatureData::SENSOR_LOCATION::ONBOARD_LEFT,
      mTempLeft);
    sens_data.temperature.get(
      sl::SensorsData::TemperatureData::SENSOR_LOCATION::ONBOARD_RIGHT,
      mTempRight);
  } else {
    mTempLeft = NOT_VALID_TEMP;
    mTempRight = NOT_VALID_TEMP;
  }

  sens_data.temperature.get(
    sl::SensorsData::TemperatureData::SENSOR_LOCATION::IMU, mTempImu);
  // <---- Always update temperature values for diagnostic

  // ----> Subscribers count
  size_t tempLeftSubCount = 0;
  size_t tempRightSubCount = 0;
  size_t tempImuSubCount = 0;

  try {
    tempLeftSubCount = 0;
    tempRightSubCount = 0;
    tempImuSubCount = 0;

    if (sl_tools::isZED2OrZED2i(mCamRealModel)) {
      if (mPubTempL) {tempLeftSubCount = mPubTempL->get_subscription_count();}
      if (mPubTempR) {tempRightSubCount = mPubTempR->get_subscription_count();}
    }
    if (mPubImuTemp) {tempImuSubCount = mPubImuTemp->get_subscription_count();}
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_SENS(
      "callback_pubTemp: Exception while counting subscribers");
    return;
  }
  // <---- Subscribers count

  rclcpp::Time now = get_clock()->now();

  if (tempLeftSubCount > 0) {
    auto leftTempMsg = std::make_unique<sensor_msgs::msg::Temperature>();

    leftTempMsg->header.stamp = now;

    leftTempMsg->header.frame_id = mTempLeftFrameId;
    leftTempMsg->temperature = static_cast<double>(mTempLeft);
    leftTempMsg->variance = 0.0;

    try {
      if (mPubTempL) {mPubTempL->publish(std::move(leftTempMsg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  }

  if (tempRightSubCount > 0) {
    auto rightTempMsg = std::make_unique<sensor_msgs::msg::Temperature>();

    rightTempMsg->header.stamp = now;

    rightTempMsg->header.frame_id = mTempRightFrameId;
    rightTempMsg->temperature = static_cast<double>(mTempRight);
    rightTempMsg->variance = 0.0;

    DEBUG_STREAM_SENS("Publishing RIGHT TEMP message");
    try {
      if (mPubTempR) {mPubTempR->publish(std::move(rightTempMsg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  }

  if (tempImuSubCount > 0) {
    auto imuTempMsg = std::make_unique<sensor_msgs::msg::Temperature>();

    imuTempMsg->header.stamp = now;

    imuTempMsg->header.frame_id = mImuFrameId;
    imuTempMsg->temperature = static_cast<double>(mTempImu);
    imuTempMsg->variance = 0.0;

    DEBUG_SENS("Publishing IMU TEMP message");
    try {
      if (mPubImuTemp) {mPubImuTemp->publish(std::move(imuTempMsg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  }
}

void ZedCamera::callback_pubFusedPc()
{
  auto cam_lock = lockCameraForCallback();
  if (!cam_lock.owns_lock()) {
    return;
  }

  DEBUG_STREAM_ONCE_MAP("Mapping callback called");

  // The Spatial Mapping service runs in its own callback group: it can stop
  // the mapping during this callback
  std::lock_guard<std::mutex> lock(mFusedPcMutex);
  if (!mSpatialMappingRunning) {
    return;
  }

  auto pointcloudFusedMsg = std::make_unique<sensor_msgs::msg::PointCloud2>();

  uint32_t fusedCloudSubCount = 0;
  try {
#ifdef FOUND_POINT_CLOUD_TRANSPORT
    fusedCloudSubCount = mPubFusedCloud.getNumSubscribers();
#else
    if (mPubFusedCloud) {fusedCloudSubCount = mPubFusedCloud->get_subscription_count();}
#endif
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_MAP("pubFusedPc: Exception while counting subscribers");
    return;
  }

  if (fusedCloudSubCount == 0) {
    return;
  }

  if (!mZed->isOpened()) {
    return;
  }

  mZed->requestSpatialMapAsync();

  while (mZed->getSpatialMapRequestStatusAsync() == sl::ERROR_CODE::FAILURE) {
    // Mesh is still generating
    rclcpp::sleep_for(1ms);
  }

  sl::ERROR_CODE res = mZed->retrieveSpatialMapAsync(mFusedPC);

  if (res != sl::ERROR_CODE::SUCCESS) {
    RCLCPP_WARN_STREAM(
      get_logger(), "Fused point cloud not extracted: "
        << sl::toString(res).c_str());
    return;
  }

  size_t ptsCount = mFusedPC.getNumberOfPoints();
  bool resized = false;

  if (pointcloudFusedMsg->width != ptsCount ||
    pointcloudFusedMsg->height != 1)
  {
    // Initialize Point Cloud message
    // https://github.com/ros/common_msgs/blob/jade-devel/sensor_msgs/include/sensor_msgs/point_cloud2_iterator.h
    pointcloudFusedMsg->header.frame_id =
      mMapFrameId;      // Set the header values of the ROS message
    pointcloudFusedMsg->is_bigendian = false;
    pointcloudFusedMsg->is_dense = false;
    pointcloudFusedMsg->width = ptsCount;
    pointcloudFusedMsg->height = 1;

    sensor_msgs::PointCloud2Modifier modifier(*pointcloudFusedMsg);
    modifier.setPointCloud2Fields(
      4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
      sensor_msgs::msg::PointField::FLOAT32, "z", 1,
      sensor_msgs::msg::PointField::FLOAT32, "rgb", 1,
      sensor_msgs::msg::PointField::FLOAT32);

    resized = true;
  }

  float * ptCloudPtr = reinterpret_cast<float *>(&pointcloudFusedMsg->data[0]);
  int updated = 0;

  for (size_t c = 0; c < mFusedPC.chunks.size(); c++) {
    if (mFusedPC.chunks[c].has_been_updated || resized) {
      updated++;
      size_t chunkSize = mFusedPC.chunks[c].vertices.size();

      if (chunkSize > 0) {
        float * cloud_pts =
          reinterpret_cast<float *>(mFusedPC.chunks[c].vertices.data());
        memcpy(ptCloudPtr, cloud_pts, 4 * chunkSize * sizeof(float));
        ptCloudPtr += 4 * chunkSize;
        if (mSvoMode) {
          pointcloudFusedMsg->header.stamp =
            mUsePubTimestamps ? get_clock()->now() : mFrameTimestamp;
        } else if (mSimMode) {
          if (mUseSimTime) {
            pointcloudFusedMsg->header.stamp =
              mUsePubTimestamps ? get_clock()->now() : mFrameTimestamp;
          } else {
            pointcloudFusedMsg->header.stamp = mUsePubTimestamps ? get_clock()->now() :
              sl_tools::slTime2Ros(mFusedPC.chunks[c].timestamp);
          }
        } else {
          pointcloudFusedMsg->header.stamp = mUsePubTimestamps ? get_clock()->now() :
            sl_tools::slTime2Ros(mFusedPC.chunks[c].timestamp);
        }
      }
    }
  }

  rclcpp::Time ros_ts = get_clock()->now();

  if (mPrevTs_pc != TIMEZERO_ROS) {
    mPubFusedCloudPeriodMean_sec->addValue((ros_ts - mPrevTs_pc).seconds());
  }
  mPrevTs_pc = ros_ts;

  // Pointcloud publishing
  DEBUG_STREAM_MAP("Publishing FUSED POINT CLOUD message");
#ifdef FOUND_POINT_CLOUD_TRANSPORT
  try {
    mPubFusedCloud.publish(std::move(pointcloudFusedMsg));
  } catch (std::system_error & e) {
    DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
  } catch (...) {
    DEBUG_STREAM_COMM("Message publishing generic exception: ");
  }
#else
  try {
    if (mPubFusedCloud) {mPubFusedCloud->publish(std::move(pointcloudFusedMsg));}
  } catch (std::system_error & e) {
    DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
  } catch (...) {
    DEBUG_STREAM_COMM("Message publishing generic exception: ");
  }
#endif
}

void ZedCamera::callback_pubPaths()
{
  uint32_t mapPathSub = 0;
  uint32_t odomPathSub = 0;
  uint32_t utmPathSub = 0;

  try {
    mapPathSub = mPubPosePath ? mPubPosePath->get_subscription_count() : 0;
    odomPathSub = mPubOdomPath ? mPubOdomPath->get_subscription_count() : 0;
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_PT("pubPaths: Exception while counting subscribers");
    return;
  }

  // The positional tracking services and the grab thread clear the paths, and the grab thread
  // updates the poses
  std::lock_guard<std::mutex> path_lock(mPathMutex);
  if (!mPathPosesValid) {
    // No pose since the tracking started or restarted
    return;
  }

  const tf2::Transform & odom2base = mPathOdom2BaseTransf;
  const tf2::Transform & map2base = mPathMap2BaseTransf;
  const tf2::Transform & map2utm = mPathMap2UtmTransf;
  const rclcpp::Time pose_stamp = mPathPoseStamp + rclcpp::Duration(0, mTfOffset * 1e9);

  geometry_msgs::msg::PoseStamped odomPose;
  geometry_msgs::msg::PoseStamped mapPose;
  geometry_msgs::msg::PoseStamped utmPose;

  odomPose.header.stamp = pose_stamp;
  odomPose.header.frame_id = mMapFrameId;    // map_frame
  odomPose.pose.position.x = odom2base.getOrigin().x();
  odomPose.pose.position.y = odom2base.getOrigin().y();
  odomPose.pose.position.z = odom2base.getOrigin().z();
  odomPose.pose.orientation.x = odom2base.getRotation().x();
  odomPose.pose.orientation.y = odom2base.getRotation().y();
  odomPose.pose.orientation.z = odom2base.getRotation().z();
  odomPose.pose.orientation.w = odom2base.getRotation().w();

  mapPose.header.stamp = pose_stamp;
  mapPose.header.frame_id = mMapFrameId;    // map_frame
  mapPose.pose.position.x = map2base.getOrigin().x();
  mapPose.pose.position.y = map2base.getOrigin().y();
  mapPose.pose.position.z = map2base.getOrigin().z();
  mapPose.pose.orientation.x = map2base.getRotation().x();
  mapPose.pose.orientation.y = map2base.getRotation().y();
  mapPose.pose.orientation.z = map2base.getRotation().z();
  mapPose.pose.orientation.w = map2base.getRotation().w();

  if (mGnssFusionEnabled) {
    utmPose.header.stamp = pose_stamp;
    utmPose.header.frame_id = mMapFrameId;    // mUtmFrameId;  // map_frame
    utmPose.pose.position.x = map2utm.getOrigin().x();
    utmPose.pose.position.y = map2utm.getOrigin().y();
    utmPose.pose.position.z = map2utm.getOrigin().z();
    utmPose.pose.orientation.x = map2utm.getRotation().x();
    utmPose.pose.orientation.y = map2utm.getRotation().y();
    utmPose.pose.orientation.z = map2utm.getRotation().z();
    utmPose.pose.orientation.w = map2utm.getRotation().w();
  }

  // Circular vector
  if (mPathMaxCount != -1) {
    if (mOdomPath.size() == mPathMaxCount) {
      DEBUG_STREAM_PT("Path vectors full: rotating ");
      std::rotate(mOdomPath.begin(), mOdomPath.begin() + 1, mOdomPath.end());
      std::rotate(mPosePath.begin(), mPosePath.begin() + 1, mPosePath.end());

      mPosePath[mPathMaxCount - 1] = mapPose;
      mOdomPath[mPathMaxCount - 1] = odomPose;
    } else {
      // DEBUG_STREAM_PT( "Path vectors adding last available poses");
      mPosePath.push_back(mapPose);
      mOdomPath.push_back(odomPose);
    }
  } else {
    // DEBUG_STREAM_PT( "No limit path vectors, adding last available
    // poses");
    mPosePath.push_back(mapPose);
    mOdomPath.push_back(odomPose);
  }

  if (mapPathSub > 0) {
    auto mapPathMsg = std::make_unique<nav_msgs::msg::Path>();
    mapPathMsg->header.frame_id = mMapFrameId;
    mapPathMsg->header.stamp =
      mUsePubTimestamps ? get_clock()->now() :
      mFrameTimestamp;
    mapPathMsg->poses = mPosePath;

    DEBUG_STREAM_PT("Publishing MAP PATH message");
    try {
      if (mPubPosePath) {mPubPosePath->publish(std::move(mapPathMsg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  }

  if (odomPathSub > 0) {
    auto odomPathMsg = std::make_unique<nav_msgs::msg::Path>();
    odomPathMsg->header.frame_id = mOdomFrameId;
    odomPathMsg->header.stamp =
      mUsePubTimestamps ? get_clock()->now() :
      mFrameTimestamp;
    odomPathMsg->poses = mOdomPath;

    DEBUG_STREAM_PT("Publishing ODOM PATH message");
    try {
      if (mPubOdomPath) {mPubOdomPath->publish(std::move(odomPathMsg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
  }
}

void ZedCamera::callback_enableDepth(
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

  RCLCPP_INFO(get_logger(), "** Enable Depth service called **");

  if (mDepthMode == sl::DEPTH_MODE::NONE) {
    RCLCPP_WARN(
      get_logger(),
      "The node was started with depth mode NONE. Depth cannot be enabled.");
    res->message = "Depth mode is NONE";
    res->success = false;
    return;
  }

  if (req->data) {
    RCLCPP_INFO(get_logger(), "Depth processing enabled");
    mDepthDisabled = false;
    res->message = "Depth processing enabled";
  } else {
    RCLCPP_INFO(get_logger(), "Depth processing disabled");
    mDepthDisabled = true;
    res->message = "Depth processing disabled";
  }

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 52
  // With ZED SDK v5.2 we can use Positional Tracking `GEN_3` even if depth is
  // disabled
  if (mDepthDisabled && mPosTrkMode != sl::POSITIONAL_TRACKING_MODE::GEN_3) {
#else
  if (mDepthDisabled) {
#endif
    RCLCPP_WARN(
      get_logger(),
      "Depth disabled: Positional Tracking data will not be processed.");
    if (mPublishTF) {
      RCLCPP_WARN(
        get_logger(),
        " * Unpredictable TF behavior may occur when Depth will be re-enabled.");
    }
  }

  if (mDepthDisabled && mObjDetEnabled) {
    RCLCPP_WARN(
      get_logger(),
      "Depth disabled: Object Detection processing will be disabled.");
  }

  if (mDepthDisabled && mBodyTrkEnabled) {
    RCLCPP_WARN(
      get_logger(),
      "Depth disabled: Body Tracking processing will be disabled.");
  }

  res->success = true;
}

void ZedCamera::callback_saveAreaMemory(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<zed_msgs::srv::SaveAreaMemory_Request> req,
  std::shared_ptr<zed_msgs::srv::SaveAreaMemory_Response> res)
{
  (void)request_header;

  RCLCPP_INFO(get_logger(), "** Save Area Memory service called **");

  // Own callback group: wait for a camera reboot in progress
  std::lock_guard<std::mutex> reboot_lock(mRebootMutex);
  if (mNodeDeinitialized || mZed == nullptr) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  // The positional tracking can be restarting in the grab thread: wait for the
  // restart, the area map cannot be exported while the module is disabled and
  // enabled again. `~/reset_pos_tracking` and `~/set_pose` share this callback
  // group, so they never run at the same time as this service.
  std::lock_guard<std::mutex> restart_lock(mPtRestartMutex);

  if (!mPosTrackingStarted) {
    RCLCPP_WARN(get_logger(), " * Pos. Tracking was not started");
    res->message = "Positional tracking not started";
    res->success = false;
    return;
  }

  std::string filename = req->area_file_path;

  if (filename.empty()) {
    if (mAreaMemoryFilePath.empty()) {
      RCLCPP_WARN(
        get_logger(),
        " * Empty filename and empty 'pos_tracking.area_file_path' parameter.");
      res->message = "Empty filename and empty 'pos_tracking.area_file_path' parameter.";
      res->success = false;
      return;
    }
    filename = mAreaMemoryFilePath;
  }

  filename = sl_tools::getFullFilePath(filename);

  if (!saveAreaMemoryFile(filename) ) {
    res->message = "Error saving Area Memory File. Read node log for more information.";
    res->success = false;
    return;
  }

  res->message = "Area Memory File saved";
  res->success = true;
}

void ZedCamera::callback_resetOdometry(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
  std::shared_ptr<std_srvs::srv::Trigger_Response> res)
{
  (void)request_header;
  (void)req;

  RCLCPP_INFO(get_logger(), "** Reset Odometry service called **");
  mResetOdomFromSrv = true;
  res->message = "Odometry reset OK";
  res->success = true;
}

void ZedCamera::callback_resetPosTracking(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
  std::shared_ptr<std_srvs::srv::Trigger_Response> res)
{
  (void)request_header;
  (void)req;

  RCLCPP_INFO(get_logger(), "** Reset Pos. Tracking service called **");

  // Own callback group: wait for a camera reboot in progress
  std::lock_guard<std::mutex> reboot_lock(mRebootMutex);
  if (mNodeDeinitialized || mZed == nullptr) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  if (!mPosTrackingStarted) {
    RCLCPP_WARN(get_logger(), "Pos. Tracking was not started");
    res->message = "Positional tracking not active";
    res->success = false;
    return;
  }

  // Restart tracking
  {
    std::lock_guard<std::mutex> lock(mPtMutex);
    mResetOdomFromSrv = true;
    clearPaths();
    startPosTrackingLocked();
  }

  res->message = "Positional tracking reset OK";
  res->success = true;
}

void ZedCamera::callback_setPose(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<zed_msgs::srv::SetPose_Request> req,
  std::shared_ptr<zed_msgs::srv::SetPose_Response> res)
{
  (void)request_header;

  RCLCPP_INFO(get_logger(), "** Set Pose service called **");

  // Own callback group: wait for a camera reboot in progress
  std::lock_guard<std::mutex> reboot_lock(mRebootMutex);
  if (mNodeDeinitialized || mZed == nullptr) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  if (mGnssFusionEnabled) {
    RCLCPP_WARN(
      get_logger(),
      "Service call not valid: GNSS fusion is enabled.");
    res->message = "GNSS fusion is enabled";
    res->success = false;
    return;
  }

  RCLCPP_INFO_STREAM(
    get_logger(),
    "New pose: [" << req->pos[0] << "," << req->pos[1] << ","
                  << req->pos[2] << ", " << req->orient[0]
                  << "," << req->orient[1] << ","
                  << req->orient[2] << "]");

  if (!mPosTrackingStarted) {
    RCLCPP_WARN(get_logger(), "Pos. Tracking was not active");
    res->message = "Positional tracking not active";
    res->success = false;
    return;
  }

  // Restart tracking from the new pose: the grab thread reads the initial pose
  // when it restarts the tracking, under the same mutex
  {
    std::lock_guard<std::mutex> lock(mPtMutex);
    mInitialBasePose[0] = req->pos[0];
    mInitialBasePose[1] = req->pos[1];
    mInitialBasePose[2] = req->pos[2];

    mInitialBasePose[3] = req->orient[0];
    mInitialBasePose[4] = req->orient[1];
    mInitialBasePose[5] = req->orient[2];

    mResetOdomFromSrv = true;
    clearPaths();
    startPosTrackingLocked();
  }

  res->message = "Positional Tracking new pose OK";
  res->success = true;
}

void ZedCamera::callback_enableObjDet(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::SetBool_Request> req,
  std::shared_ptr<std_srvs::srv::SetBool_Response> res)
{
  (void)request_header;

  RCLCPP_INFO(get_logger(), "** Enable Object Detection service called **");

  // Own callback group: wait for a camera reboot in progress
  std::lock_guard<std::mutex> reboot_lock(mRebootMutex);
  if (mNodeDeinitialized || mZed == nullptr) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  std::lock_guard<std::mutex> lock(mObjDetMutex);

  if (sl_tools::isZED(mCamRealModel)) {
    RCLCPP_WARN(get_logger(), "Object Detection not available for ZED");
    res->message = "Object Detection not available for ZED";
    res->success = false;
    return;
  }

  if (req->data) {
    RCLCPP_INFO(get_logger(), "Starting Object Detection");
    // Start
    if (mObjDetEnabled && mObjDetRunning) {
      RCLCPP_WARN(get_logger(), "Object Detection is already running");
      res->message = "Object Detection is already running";
      res->success = false;
      return;
    }

    mObjDetEnabled = true;

    if (startObjDetect()) {
      res->message = "Object Detection started";
      res->success = true;
      return;
    } else {
      res->message =
        "Error occurred starting Object Detection. Read the log for more info";
      res->success = false;
      return;
    }
  } else {
    RCLCPP_INFO(get_logger(), "Stopping Object Detection");
    // Stop
    if (!mObjDetEnabled || !mObjDetRunning) {
      RCLCPP_WARN(get_logger(), "Object Detection was not running");
      res->message = "Object Detection was not running";
      res->success = false;
      return;
    }

    stopObjDetect();

    res->message = "Object Detection stopped";
    res->success = true;
    return;
  }
}

void ZedCamera::callback_enableBodyTrk(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::SetBool_Request> req,
  std::shared_ptr<std_srvs::srv::SetBool_Response> res)
{
  (void)request_header;

  RCLCPP_INFO(get_logger(), "** Enable Body Tracking service called **");

  // Own callback group: wait for a camera reboot in progress
  std::lock_guard<std::mutex> reboot_lock(mRebootMutex);
  if (mNodeDeinitialized || mZed == nullptr) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  std::lock_guard<std::mutex> lock(mBodyTrkMutex);

  if (sl_tools::isZED(mCamRealModel)) {
    RCLCPP_WARN(get_logger(), "Body Tracking not available for ZED");
    res->message = "Body Tracking  not available for ZED";
    res->success = false;
    return;
  }

  if (req->data) {
    RCLCPP_INFO(get_logger(), "Starting Body Tracking");
    // Start
    if (mBodyTrkEnabled && mBodyTrkRunning) {
      RCLCPP_WARN(get_logger(), "Body Tracking is already running");
      res->message = "Body Tracking  is already running";
      res->success = false;
      return;
    }

    mBodyTrkEnabled = true;

    if (startBodyTracking()) {
      res->message = "Body Tracking started";
      res->success = true;
      return;
    } else {
      res->message =
        "Error occurred starting Body Tracking. Read the log for more info";
      res->success = false;
      return;
    }
  } else {
    RCLCPP_INFO(get_logger(), "Stopping Body Tracking");
    // Stop
    if (!mBodyTrkEnabled || !mBodyTrkRunning) {
      RCLCPP_WARN(get_logger(), "Body Tracking was not running");
      res->message = "Body Tracking was not running";
      res->success = false;
      return;
    }

    stopBodyTracking();

    res->message = "Body Tracking stopped";
    res->success = true;
    return;
  }
}

void ZedCamera::callback_enableMapping(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::SetBool_Request> req,
  std::shared_ptr<std_srvs::srv::SetBool_Response> res)
{
  (void)request_header;

  RCLCPP_INFO(get_logger(), "** Enable Spatial Mapping service called **");

  // Own callback group: wait for a camera reboot in progress
  std::lock_guard<std::mutex> reboot_lock(mRebootMutex);
  if (mNodeDeinitialized || mZed == nullptr) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  std::lock_guard<std::mutex> lock(mMappingMutex);

  if (req->data) {
    RCLCPP_INFO(get_logger(), "Starting Spatial Mapping");
    // Start
    if (mMappingEnabled && mSpatialMappingRunning) {
      RCLCPP_WARN(get_logger(), "Spatial Mapping is already running");
      res->message = "Spatial Mapping is already running";
      res->success = false;
      return;
    }

    mMappingEnabled = true;

    if (start3dMapping()) {
      res->message = "Spatial Mapping started";
      res->success = true;
      return;
    } else {
      res->message =
        "Error occurred starting Spatial Mapping. Read the log for more info";
      res->success = false;
      return;
    }
  } else {
    RCLCPP_INFO(get_logger(), "Stopping Spatial Mapping");
    // Stop
    if (!mMappingEnabled || !mSpatialMappingRunning) {
      mMappingEnabled = false;
      mSpatialMappingRunning = false;

      RCLCPP_WARN(get_logger(), "Spatial Mapping was not running");
      res->message = "Spatial Mapping was not running";
      res->success = false;

      return;
    }

    stop3dMapping();

    res->message = "Spatial Mapping stopped";
    res->success = true;
    return;
  }
}

void ZedCamera::callback_enableStreaming(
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

    if (mStreamingServerRunning) {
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
        "Error occurred starting the Streaming Server. Read the log for more info";
      res->success = false;
      return;
    }
  } else {
    // Stop
    if (!mStreamingServerRunning) {
      RCLCPP_WARN(get_logger(), "There is no Streaming Server active to be stopped");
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

void ZedCamera::callback_startSvoRec(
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

  if (mSvoMode) {
    RCLCPP_WARN(
      get_logger(),
      "Cannot start SVO recording while playing SVO as input");
    res->message = "Cannot start SVO recording while playing SVO as input";
    res->success = false;
    return;
  }

  std::lock_guard<std::mutex> lock(mRecMutex);

  if (mRecording) {
    RCLCPP_WARN(get_logger(), "SVO Recording is already enabled");
    res->message = "SVO Recording is already enabled";
    res->success = false;
    return;
  }

  mSvoRecBitrate = req->bitrate;
  if ((mSvoRecBitrate != 0) &&
    ((mSvoRecBitrate < 1000) || (mSvoRecBitrate > 60000)))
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
      mSvoRecCompression = sl::SVO_COMPRESSION_MODE::H264;
      break;
    case 3:
      mSvoRecCompression = sl::SVO_COMPRESSION_MODE::H264_LOSSLESS;
      break;
    case 4:
      mSvoRecCompression = sl::SVO_COMPRESSION_MODE::H265_LOSSLESS;
      break;
    case 5:
      mSvoRecCompression = sl::SVO_COMPRESSION_MODE::LOSSLESS;
      break;
    default:
      mSvoRecCompression = sl::SVO_COMPRESSION_MODE::H265;
      break;
  }
  mSvoRecFramerate = req->target_framerate;
  mSvoRecTranscode = req->input_transcode;
  mSvoRecFilename = req->svo_filename;

  if (mSvoRecFilename.empty()) {
    mSvoRecFilename = "zed.svo2";
  }

  std::string err;

  if (!startSvoRecording(err)) {
    res->message = "Error starting SVO recording: " + err;
    res->success = false;
    return;
  }

  RCLCPP_INFO(get_logger(), "SVO Recording started: ");
  RCLCPP_INFO_STREAM(get_logger(), " * Bitrate: " << mSvoRecBitrate);
  RCLCPP_INFO_STREAM(
    get_logger(), " * Compression mode: " << sl::toString(
      mSvoRecCompression).c_str());
  RCLCPP_INFO_STREAM(get_logger(), " * Framerate: " << mSvoRecFramerate);
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Input Transcode: " << (mSvoRecTranscode ? "TRUE" : "FALSE"));
  RCLCPP_INFO_STREAM(
    get_logger(),
    " * Filename: " << (mSvoRecFilename.empty() ? "zed.svo2" :
    mSvoRecFilename));

  res->message = "SVO Recording started";
  res->success = true;
}

void ZedCamera::callback_stopSvoRec(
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

  std::lock_guard<std::mutex> lock(mRecMutex);

  if (!mRecording) {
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


void ZedCamera::callback_pauseSvoRec(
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

  std::lock_guard<std::mutex> lock(mRecMutex);

  if (!mRecording) {
    RCLCPP_WARN(get_logger(), "SVO Recording is NOT enabled");
    res->message = "SVO Recording is NOT enabled";
    res->success = false;
    return;
  }

  // The frames grabbed while paused are simply not written: the recording stays
  // open and resumes into the same file.
  mZed->pauseRecording(req->data);

  res->message = req->data ? "SVO Recording paused" : "SVO Recording resumed";
  res->success = true;
  RCLCPP_INFO_STREAM(get_logger(), res->message);
}


void ZedCamera::callback_pauseSvoInput(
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

  std::lock_guard<std::mutex> lock(mRecMutex);

  if (!mSvoMode) {
    RCLCPP_WARN(get_logger(), "The node is not using an SVO as input");
    res->message = "The node is not using an SVO as input";
    res->success = false;
    return;
  }

  if (mSvoRealtime) {
    RCLCPP_WARN(
      get_logger(),
      "SVO input can be paused only if SVO is not in RealTime mode");
    res->message =
      "SVO input can be paused only if SVO is not in RealTime mode";
    res->success = false;
    mSvoPause = false;
    return;
  }

  if (!mSvoPause) {
    RCLCPP_WARN(get_logger(), "SVO is paused");
    res->message = "SVO is paused";
    mSvoPause = true;
  } else {
    RCLCPP_WARN(get_logger(), "SVO is playing");
    res->message = "SVO is playing";
    mSvoPause = false;
  }
  res->success = true;
}

void ZedCamera::callback_setSvoFrame(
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
  if (mSetSvoFrameCheckTimer.toc() < SVO_FRAME_SET_MIN_INTERVAL) {
    RCLCPP_WARN(get_logger(), "SVO frame set too fast");
    res->message = "SVO frame set too fast";
    res->success = false;
    return;
  }
  mSetSvoFrameCheckTimer.tic();
  // <---- Check service call frequency

  // NOTE: no mRecMutex here. This is a playback (seek) operation, not a
  // recording one: mSvoMode is set once at init, and recording is mutually
  // exclusive with SVO playback, so mRecMutex would guard nothing useful. The
  // only real hazard is calling the SDK concurrently with the grab thread's
  // grab(), which mGrabMutex covers. Taking mRecMutex here would also invert
  // the grab loop's mPtMutex -> mRecMutex order (via startPosTracking() below)
  // and deadlock the grab loop right after resetting the odometry.
  if (!mSvoMode) {
    RCLCPP_WARN(get_logger(), "The node is not using an SVO as input");
    res->message = "The node is not using an SVO as input";
    res->success = false;
    return;
  }

  int frame = req->frame_id;

  // ----> Set the SVO position
  int svo_frames = mZed->getSVONumberOfFrames();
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
    std::lock_guard<std::mutex> grab_lock(mGrabMutex);
    mZed->setSVOPosition(frame);
  }
  RCLCPP_INFO_STREAM(get_logger(), "SVO frame set to " << frame);
  res->message = "SVO frame set to " + std::to_string(frame);
  // <---- Set the SVO position

  if (isPosTrackingRequired()) {
    // Reset odometry and paths
    // ----> Set camera pose to identity
    RCLCPP_WARN(get_logger(), " * Camera pose reset to identity.");
    mInitialBasePose[0] = 0.0;
    mInitialBasePose[1] = 0.0;
    mInitialBasePose[2] = 0.0;

    mInitialBasePose[3] = 0.0;
    mInitialBasePose[4] = 0.0;
    mInitialBasePose[5] = 0.0;

    mResetOdomFromSrv = true;
    mOdomPath.clear();
    mPosePath.clear();

    // Restart tracking
    startPosTracking();
    // <---- Set camera pose to identity
  }

  //if svo is paused, ensure one grab can update topics
  if (mSvoPause) {
    mGrabOnce = true;
    mGrabImuOnce = true;
  }

  res->success = true;
}

void ZedCamera::callback_updateDiagnostic(
  diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  DEBUG_COMM("=== Update Diagnostic ===");

  if (mFatalError) {
    std::lock_guard<std::mutex> lock(mFatalErrMutex);
    stat.summaryf(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR,
      "Node stopped: %s", mFatalErrReason.c_str());
    return;
  }

  std::lock_guard<std::mutex> lock(mCloseCameraMutex);

  if (mCamReboot.active()) {
    stat.summaryf(
      diagnostic_msgs::msg::DiagnosticStatus::WARN,
      "Camera rebooting (%.0f sec)", mCamReboot.elapsedSec());
    stat.addf("Reboots", "%d", mCamReboot.count());
    return;
  }

  if (mZed == nullptr) {
    stat.summary(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR,
      "Camera not opened");
    return;
  }

  if (mConnStatus != sl::ERROR_CODE::SUCCESS) {
    stat.summary(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR,
      sl::toString(mConnStatus).c_str());
    return;
  }

  if (mPoseLocked && (mPoseLockCount > mCamGrabFrameRate)) {  // > 1 second
    stat.summary(
      diagnostic_msgs::msg::DiagnosticStatus::WARN,
      "Positional Tracking locked. Call the service 'reset_pos_tracking' to reset.");
  }

  stat.addf("Uptime", "%s", sl_tools::seconds2str(mUptimer.toc()).c_str());

  if (mCamDisconn.count() > 0) {
    const std::string last_reconn = mCamDisconn.lastReconnection();
    stat.addf(
      "Disconnections", "%d (last reconnection: %s)", mCamDisconn.count(),
      last_reconn.empty() ? "none" : last_reconn.c_str());
  }

  if (mCamReboot.count() > 0 && !mCamReboot.active()) {
    stat.addf("Reboots", "%d (last: %s)", mCamReboot.count(), mCamReboot.last().c_str());
  }

  if (mGrabStatus == sl::ERROR_CODE::SUCCESS || mGrabStatus == sl::ERROR_CODE::CORRUPTED_FRAME) {
    stat.addf("IPC Enabled", "%s", mUsingIPC ? "YES" : "NO");


    double freq = 1. / mGrabPeriodMean_sec->getAvg();
    double freq_perc = 0.0;
    if (mGrabComputeCappingFps > 0.0 &&
      mGrabComputeCappingFps < mCamGrabFrameRate)
    {
      stat.addf("Camera Grab rate -capped-", "%.1f Hz", mGrabComputeCappingFps);
      freq_perc = 100. * freq / mGrabComputeCappingFps;
      stat.addf(
        "Data Capture -capped-", "%.1f Hz (%.1f%%)", freq, freq_perc);
    } else {
      stat.addf("Camera Grab rate", "%d Hz", mCamGrabFrameRate);
      freq_perc = 100. * freq / mCamGrabFrameRate;
      stat.addf(
        "Data Capture", "Mean Frequency: %.1f Hz (%.1f%%)", freq,
        freq_perc);
    }

    double frame_proc_sec = mElabPeriodMean_sec->getAvg();
    double frame_grab_period = 1. / mCamGrabFrameRate;
    stat.addf(
      "Data Capture", "Tot. Processing Time: %.6f sec (Max. %.3f sec)",
      frame_proc_sec, frame_grab_period);

    // The processing time includes the wait for the next frame: it equals the
    // grab period when the system keeps up. Warn after 10 consecutive updates
    // more than 10% above it, i.e. when frames are lost
    if (frame_proc_sec > 1.1 * frame_grab_period) {
      if (mSysOverloadCount < 10) {
        mSysOverloadCount++;
      }
    } else {
      mSysOverloadCount = 0;
    }

    if (mSysOverloadCount >= 10) {
      stat.summary(
        diagnostic_msgs::msg::DiagnosticStatus::WARN,
        mSimMode ?
        "System overloaded. Consider reducing the `FPS` or `Resolution` "
        "fields of the `ZED Camera Helper` Action Graph node" :
        "System overloaded. Consider reducing "
        "'general.pub_frame_rate' or 'general.grab_resolution'");
    } else {

      if (!mPoseLocked) {
        stat.summary(
          diagnostic_msgs::msg::DiagnosticStatus::OK,
          "Camera grabbing");
      }
    }

    // ----> Frame drop count
    auto dropped = mZed->getFrameDroppedCount();
    uint64_t total = dropped + mFrameCount;
    auto perc_drop = 100. * static_cast<double>(dropped) / total;
    stat.addf(
      "Frame Drop rate", "%u/%lu (%g%%)",
      dropped, total, perc_drop);
    // <---- Frame drop count

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
    int scene_illuminance = mSceneIlluminance.load();
    if (sl_tools::isZEDX(mCamRealModel) && scene_illuminance >= 0) {
      stat.add("Scene Illuminance", scene_illuminance);
    }
#endif

    if (mSimMode) {
      stat.add("Input mode", "SIMULATION");
    } else if (mSvoMode) {
      stat.add("Input mode", "SVO");
    } else if (mStreamMode) {
      stat.add("Input mode", "LOCAL STREAM");
    } else {
      stat.add("Input mode", "Live Camera");
    }

    // ----> Camera health status
    if (mImageValidityCheck <= 0) {
      stat.add(
        "Camera Health", "DISABLED - enable 'general.enable_image_validity_check'");
    } else {
      // Values cached by readHealthStatus() in the grab thread.
      const bool low_img_qual = mHealthLowImageQuality.load();
      const bool low_light = mHealthLowLighting.load();
      const bool low_depth_rel = mHealthLowDepthReliability.load();
      const bool low_motion_rel = mHealthLowMotionSensReliability.load();

      stat.add("Health: Image quality", low_img_qual ? "LOW" : "OK");
      stat.add("Health: Lighting", low_light ? "LOW" : "OK");
      stat.add("Health: Depth reliability", low_depth_rel ? "LOW" : "OK");
      stat.add(
        "Health: Motion sensors reliability", low_motion_rel ? "LOW" : "OK");

      std::string health_issues;
      auto add_issue = [&health_issues](bool raised, const char * label) {
          if (!raised) {
            return;
          }
          if (!health_issues.empty()) {
            health_issues += ", ";
          }
          health_issues += label;
        };
      add_issue(low_img_qual, "low image quality");
      add_issue(low_light, "low lighting");
      add_issue(low_depth_rel, "low depth reliability");
      add_issue(low_motion_rel, "low motion sensors reliability");
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
      const bool dup_image = mHealthDuplicatedImage.load();
      stat.add("Health: Duplicated image", dup_image ? "YES" : "NO");
      add_issue(dup_image, "duplicated image");
#endif

      if (!health_issues.empty()) {
        stat.summary(
          diagnostic_msgs::msg::DiagnosticStatus::WARN,
          "Camera health issue: " + health_issues);
      }
    }
    // <---- Camera health status

    if (mVdPublishing) {
      if (mSvoMode && !mSvoRealtime) {
        freq = 1. / mGrabPeriodMean_sec->getAvg();
        freq_perc = 100. * freq / mVdPubRate;
        stat.addf(
          "Video/Depth", "Mean Frequency: %.1f Hz (%.1f%%)", freq,
          freq_perc);
      } else {
        freq = 1. / mVideoDepthPeriodMean_sec->getAvg();
        freq_perc = 100. * freq / mVdPubRate;
        frame_grab_period = 1. / mVdPubRate;
        stat.addf(
          "Video/Depth", "Mean Frequency: %.1f Hz (%.1f%%)", freq,
          freq_perc);
      }
      stat.addf(
        "Video/Depth", "Processing Time: %.6f sec (Max. %.3f sec)",
        mVideoDepthElabMean_sec->getAvg(), frame_grab_period);
    } else {
      stat.add("Video/Depth", "Topic not subscribed");
    }

    if (mSvoMode) {
      double svo_perc = 100. * (static_cast<double>(mSvoFrameId) / mSvoFrameCount);

      stat.addf(
        "Playing SVO", "%sFrame: %d/%d (%.1f%%)",
        (mSvoPause ? "PAUSED - " : ""), mSvoFrameId, mSvoFrameCount, svo_perc);
      stat.addf("SVO Loop", "%s", (mSvoLoop ? "ON" : "OFF"));
      if (mSvoLoop) {
        stat.addf("SVO Loop Count", "%d", mSvoLoopCount);
      }
      stat.addf("SVO Real Time mode", "%s", (mSvoRealtime ? "ON" : "OFF"));
      if (!mSvoRealtime) {
        stat.addf("SVO Playback rate", "%.1fx -> %.1f Hz", mSvoRate, mSvoRate * mCamGrabFrameRate);
      }
    }

    if (!mDepthDisabled) {
      stat.add("Depth status", "ACTIVE");
      stat.add("Depth mode", sl::toString(mDepthMode).c_str());
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
      // Requested precision. The ZED SDK falls back to FP16, and logs it, when
      // the depth mode or the GPU does not support INT8.
      stat.add("Depth precision (requested)", sl::toString(mDepthPrecision).c_str());
#endif
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
      stat.add("Depth compute device", sl::toString(mDepthComputeDeviceInUse).c_str());
#endif

      if (mPcPublishing) {
        freq = 1. / mPcPeriodMean_sec->getAvg();
        freq_perc = 100. * freq / mPcPubRate;
        stat.addf(
          "Point Cloud", "Mean Frequency: %.1f Hz (%.1f%%)", freq,
          freq_perc);
        stat.addf(
          "Point Cloud", "Processing Time: %.3f sec (Max. %.3f sec)",
          mPcProcMean_sec->getAvg(), 1. / mPcPubRate);
      } else {
        stat.add("Point Cloud", "Topic not subscribed");
      }

      if (mFloorAlignment) {
        if (mPosTrackingStatus.spatial_memory_status == sl::SPATIAL_MEMORY_STATUS::SEARCHING) {
          stat.add("Floor Detection", "NOT INITIALIZED");
        } else {
          stat.add("Floor Detection", "INITIALIZED");
        }
      }

      if (mAutoRoiEnabled) {
        stat.add("Automatic ROI", sl::toString(mAutoRoiStatus).c_str());
      } else if (mManualRoiEnabled) {
        stat.add("Manual ROI", "ENABLED");
      }

      if (mObjDetRunning) {
        if (mObjDetSubscribed) {
          freq = 1. / mObjDetPeriodMean_sec->getAvg();
          freq_perc = 100. * freq / mVdPubRate;
          frame_grab_period = 1. / mVdPubRate;
          stat.addf(
            "Object detection", "Mean Frequency: %.3f Hz  (%.1f%%)",
            freq, freq_perc);
          stat.addf(
            "Object detection",
            "Processing Time: %.3f sec (Max. %.3f sec)",
            mObjDetElabMean_sec->getAvg(), frame_grab_period);
        } else {
          stat.add("Object Detection", "Active, topic not subscribed");
        }
      } else {
        stat.add("Object Detection", "INACTIVE");
      }

      if (mBodyTrkRunning) {
        if (mBodyTrkSubscribed) {
          freq = 1. / mBodyTrkPeriodMean_sec->getAvg();
          freq_perc = 100. * freq / mVdPubRate;
          frame_grab_period = 1. / mVdPubRate;
          stat.addf(
            "Body Tracking", "Mean Frequency: %.3f Hz  (%.1f%%)",
            freq, freq_perc);
          stat.addf(
            "Body Tracking",
            "Processing Time: %.3f sec (Max. %.3f sec)",
            mBodyTrkElabMean_sec->getAvg(), frame_grab_period);
        } else {
          stat.add("Body Tracking", "Active, topic not subscribed");
        }
      } else {
        stat.add("Body Tracking", "INACTIVE");
      }
    } else {
      stat.add("Depth status", "INACTIVE");
    }

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 52
    if (!mDepthDisabled || mPosTrkMode == sl::POSITIONAL_TRACKING_MODE::GEN_3) { // With ZED SDK v5.2 we can use `GEN_3` even if depth is disabled
#else
    if (!mDepthDisabled) {
#endif
      stat.addf(
        "Positional Tracking mode", "%s",
        sl::toString(mPosTrkMode).c_str());

      if (mPosTrackingStarted) {
        stat.addf(
          "Odometry status", "%s",
          sl::toString(mPosTrackingStatus.odometry_status).c_str());
        stat.addf(
          "Spatial Memory status", "%s",
          sl::toString(mPosTrackingStatus.spatial_memory_status).c_str());
        stat.addf(
          "Tracking Fusion status", "%s",
          sl::toString(mPosTrackingStatus.tracking_fusion_status).c_str());
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
        if (mMotionPriorEnabled) {
          stat.addf(
            "Motion prior status", "%s",
            sl::toString(mPosTrackingStatus.relative_pose_fusion_status).c_str());
        }
#endif

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 54
        // Only 'GEN_3' fills the pose confidence, and it stays at -1 until the
        // first pose is retrieved.
        int pose_conf = mPoseConfidence.load();
        if (pose_conf >= 0) {
          stat.addf("Pose confidence", "%d%%", pose_conf);
        } else {
          stat.add("Pose confidence", "N/A");
        }
#endif

        if (mPublishTF) {
          freq = 1. / mPubOdomTF_sec->getAvg();
          stat.addf("TF Odometry", "Mean Frequency: %.1f Hz", freq);

          if (mPublishMapTF) {
            freq = 1. / mPubPoseTF_sec->getAvg();
            stat.addf("TF Pose", "Mean Frequency: %.1f Hz", freq);
          } else {
            stat.add("TF Pose", "DISABLED");
          }
        } else {
          stat.add("TF Odometry", "DISABLED");
          stat.add("TF Pose", "DISABLED");
        }

        if (mMappingEnabled) {
          if (mSpatialMappingRunning) {
            stat.add("3D Mapping", "ACTIVE");
          } else {
            stat.add("3D Mapping", "STARTING...");
          }
        } else {
          stat.add("3D Mapping", "INACTIVE");
        }
      } else {
        stat.add("Pos. Tracking status", "INACTIVE");
      }

      if (mGnssFusionEnabled) {
        stat.addf("Fusion status", sl::toString(mFusionStatus).c_str());
        if (mPosTrackingStarted) {
          stat.addf(
            "GNSS Tracking status", "%s",
            sl::toString(mFusedPosTrackingStatus.gnss_fusion_status).c_str());
        }
        if (mGnssMsgReceived) {
          freq = 1. / mGnssFix_sec->getAvg();
          stat.addf("GNSS input", "Mean Frequency: %.1f Hz", freq);
          stat.addf("GNSS Services", "%s", mGnssServiceStr.c_str());
          if (mGnssFixValid) {
            stat.add("GNSS Status", "FIX OK");
          } else {
            stat.add("GNSS Status", "NO FIX");
          }
        } else {
          stat.add("GNSS Fusion", "Waiting for GNSS messages");
        }
      } else {
        stat.add("GNSS Fusion", "DISABLED");
      }
    } else {
      stat.add("Positional Tracking", "N/A");
    }

    if (mPublishImuTF) {
      freq = 1. / mPubImuTF_sec->getAvg();
      stat.addf("TF IMU", "Mean Frequency: %.1f Hz", freq);
    } else {
      stat.add("TF IMU", "DISABLED");
    }

    if (mGrabStatus == sl::ERROR_CODE::CORRUPTED_FRAME) {
      stat.summary(
        diagnostic_msgs::msg::DiagnosticStatus::WARN,
        "Performance Degraded - Corrupted frame received");
    }
  } else if (mGrabStatus == sl::ERROR_CODE::LAST) {
    stat.summary(
      diagnostic_msgs::msg::DiagnosticStatus::OK,
      "Camera initializing");
  } else if (mCamDisconn.active()) {
    stat.summaryf(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR,
      "Camera disconnected: waiting for it to come back (%.0f / %d sec)",
      mCamDisconn.elapsedSec(), mCamTimeoutSec * mMaxReconnectTemp);
  } else {
    stat.summaryf(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR,
      "%s", sl::toString(mGrabStatus).c_str());
  }

  if (mImuPublishing) {
    double freq = 1. / mImuPeriodMean_sec->getAvg();
    stat.addf("IMU", "Mean Frequency: %.1f Hz", freq);
  } else {
    stat.add("IMU Sensor", "Topics not subscribed");
  }

  if (!mSvoMode && !mSimMode && sl_tools::isZED2OrZED2i(mCamRealModel)) {
    if (mMagPublishing) {
      double freq = 1. / mMagPeriodMean_sec->getAvg();
      stat.addf("Magnetometer", "Mean Frequency: %.1f Hz", freq);
    } else {
      stat.add("Magnetometer Sensor", "Topics not subscribed");
    }
  } else {
    stat.add("Magnetometer Sensor", "N/A");
  }

  if (!mSvoMode && !mSimMode && sl_tools::isZED2OrZED2i(mCamRealModel)) {
    if (mBaroPublishing) {
      double freq = 1. / mBaroPeriodMean_sec->getAvg();
      stat.addf("Barometer", "Mean Frequency: %.1f Hz", freq);
    } else {
      stat.add("Barometer Sensor", "Topics not subscribed");
    }
  } else {
    stat.add("Barometer Sensor", "N/A");
  }

  if (!mSvoMode && !mSimMode && sl_tools::isZED2OrZED2i(mCamRealModel)) {
    stat.addf("Left CMOS Temp.", "%.1f °C", mTempLeft);
    stat.addf("Right CMOS Temp.", "%.1f °C", mTempRight);

    if (mTempLeft > 70.f || mTempRight > 70.f) {
      stat.summary(
        diagnostic_msgs::msg::DiagnosticStatus::WARN,
        "High Camera temperature");
    }
  } else {
    stat.add("Left CMOS Temp.", "N/A");
    stat.add("Right CMOS Temp.", "N/A");
  }

  if (!mSvoMode && !mSimMode && sl_tools::isZEDX(mCamRealModel)) {
    stat.addf("Camera Temp.", "%.1f °C", mTempImu);

    if (mTempImu > 70.f) {
      stat.summary(
        diagnostic_msgs::msg::DiagnosticStatus::WARN,
        "High Camera temperature");
    }
  }

  if (mRecording) {
    if (!mRecStatus.status) {
      // if (mGrabActive)
      {
        stat.add("SVO Recording", "ERROR");
        stat.summary(
          diagnostic_msgs::msg::DiagnosticStatus::WARN,
          "Error adding frames to SVO file while recording. "
          "Check "
          "free disk space");
      }
    } else {
      stat.add("SVO Recording", mRecStatus.is_paused ? "PAUSED" : "ACTIVE");
      stat.addf(
        "SVO compression time", "%g msec",
        mRecStatus.average_compression_time);
      stat.addf(
        "SVO compression ratio", "%.1f%%",
        mRecStatus.average_compression_ratio);
    }
  } else {
    stat.add("SVO Recording", "NOT ACTIVE");
  }

  if (mStreamingServerRunning) {
    stat.add("Streaming Server", "ACTIVE");

    sl::StreamingParameters params;
    params = mZed->getStreamingParameters();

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

void ZedCamera::callback_gnssPubTimerTimeout()
{
  if (!mGnssMsgReceived) {
    return;
  }

  mGnssMsgReceived = false;

  RCLCPP_WARN(
    get_logger(),
    "* GNSS subscriber timeout. No GNSS data available.");

  mGnssPubCheckTimer.reset();
}

void ZedCamera::processSvoGnssData()
{
  if (!mGnssReplay) {
    mGnssFixValid = false;
    return;
  }
  uint64_t current_ts = mLastZedPose.timestamp.getNanoseconds();
  if (current_ts == mGnssReplayLastTs) {
    return;
  }
  mGnssReplayLastTs = current_ts;

  // DEBUG_STREAM_GNSS("Retrieving GNSS data from SVO. TS: " << current_ts
  //                                                         << " nsec");

  sl::GNSSData gnssData;
  auto err = mGnssReplay->grab(gnssData, current_ts);
  if (err != sl::FUSION_ERROR_CODE::SUCCESS) {
    //DEBUG_STREAM_GNSS("Error grabbing GNSS data from SVO: " << sl::toString(err));
    return;
  }

  mGnssMsgReceived = true;

  // ----> GNSS Fix stats
  double elapsed_sec = mGnssFixFreqTimer.toc();
  mGnssFix_sec->addValue(elapsed_sec);
  mGnssFixFreqTimer.tic();
  // <---- GNSS Fix stats

  double latitude;
  double longitude;
  double altitude;

  gnssData.getCoordinates(latitude, longitude, altitude, false);
  mGnssTimestamp = rclcpp::Time(gnssData.ts.getNanoseconds(), RCL_ROS_TIME);

  DEBUG_STREAM_GNSS(
    "Latest GNSS data from SVO - ["
      << mGnssTimestamp.nanoseconds() << " nsec] " << latitude
      << "°," << longitude << "° / " << altitude << " m");

  std::stringstream ss;
  for (size_t i = 0; i < gnssData.position_covariance.size(); i++) {
    ss << gnssData.position_covariance[i];
    if (i != gnssData.position_covariance.size() - 1) {ss << ", ";}
  }
  DEBUG_STREAM_GNSS("Covariance- [" << ss.str() << "]");
  DEBUG_STREAM_GNSS("GNSS Status: " << sl::toString(gnssData.gnss_status));

  if (gnssData.gnss_status == sl::GNSS_STATUS::UNKNOWN) {
    gnssData.gnss_status = sl::GNSS_STATUS::SINGLE;
    DEBUG_STREAM_GNSS(" * Forced to: " << sl::toString(gnssData.gnss_status));
  }

  DEBUG_STREAM_GNSS("GNSS Mode: " << sl::toString(gnssData.gnss_mode));

  mGnssFixValid = true;   // Used to keep track of signal loss

  if (mZed->isOpened() && mZed->isPositionalTrackingEnabled()) {
    auto ingest_error = mFusion.ingestGNSSData(gnssData);
    if (ingest_error == sl::FUSION_ERROR_CODE::SUCCESS) {
      DEBUG_STREAM_GNSS(
        "Datum ingested - ["
          << mGnssTimestamp.nanoseconds() << " nsec] " << latitude
          << "°," << longitude << "° / " << altitude << " m");
    } else {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "Ingest error occurred when ingesting GNSSData: "
          << sl::toString(ingest_error));
    }
    mGnssFixNew = true;
  }
}

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
void ZedCamera::callback_motionPrior(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  auto cam_lock = lockCameraForCallback();
  if (!cam_lock.owns_lock()) {
    return;
  }

  // The positional tracking can be restarting in the grab thread or in the
  // module services group: skip this sample instead of blocking the default
  // callback group
  std::unique_lock<std::mutex> restart_lock(mPtRestartMutex, std::try_to_lock);
  if (!restart_lock.owns_lock()) {
    return;
  }
  // The ZED SDK accepts samples only while the positional tracking runs
  if (!mZed || !mPosTrackingStarted) {
    mMotionPriorHasPrev = false;
    return;
  }

  rclcpp::Clock steady_clock(RCL_STEADY_TIME);

  // ----> Mounting of the source on the camera, read once from TF
  if (!mMotionPriorTfOk) {
    if (msg->child_frame_id.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), steady_clock, 5000,
        "Motion prior ignored: the 'child_frame_id' of the odometry messages is empty, so "
        "the mounting of the source on the camera is unknown.");
      return;
    }
    try {
      geometry_msgs::msg::TransformStamped cam_to_src = mTfBuffer->lookupTransform(
        mLeftCamFrameId, msg->child_frame_id, tf2::TimePointZero);
      const auto & tr = cam_to_src.transform.translation;
      const auto & q = cam_to_src.transform.rotation;
      mMotionPriorSensorTransf.setTranslation(sl::Translation(tr.x, tr.y, tr.z));
      mMotionPriorSensorTransf.setOrientation(sl::Orientation(sl::float4(q.x, q.y, q.z, q.w)));
      mMotionPriorTfOk = true;
      RCLCPP_INFO_STREAM(
        get_logger(), "Motion prior: source '" << msg->child_frame_id << "' mounted at ["
                                               << tr.x << ", " << tr.y << ", " << tr.z
                                               << "] from '" << mLeftCamFrameId << "'");
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_STREAM_THROTTLE(
        get_logger(), steady_clock, 5000,
        "Motion prior ignored while the transform from '"
          << mLeftCamFrameId << "' to '" << msg->child_frame_id
          << "' is not available: " << ex.what());
      return;
    }
  }
  // <---- Mounting of the source on the camera, read once from TF

  tf2::Transform pose;
  tf2::fromMsg(msg->pose.pose, pose);
  const rclcpp::Time stamp(msg->header.stamp, get_clock()->get_clock_type());

  // Start (or restart) the chain of samples: the first message, a stamp going
  // backwards or a gap longer than 1 second only open a new interval
  if (!mMotionPriorHasPrev || stamp <= mMotionPriorPrevStamp ||
    (stamp - mMotionPriorPrevStamp).seconds() > 1.0)
  {
    if (mMotionPriorHasPrev) {
      DEBUG_STREAM_PT("Motion prior: chain of samples restarted");
    }
    mMotionPriorPrevPose = pose;
    mMotionPriorPrevStamp = stamp;
    mMotionPriorHasPrev = true;
    return;
  }

  // Motion of the source over the interval, in the frame it started from
  const tf2::Transform delta = mMotionPriorPrevPose.inverse() * pose;
  const double dt = (stamp - mMotionPriorPrevStamp).seconds();

  sl::RelativePoseData prior;
  prior.start_timestamp = sl_tools::rosTime2Sl(mMotionPriorPrevStamp);
  prior.end_timestamp = sl_tools::rosTime2Sl(stamp);
  const tf2::Vector3 & t = delta.getOrigin();
  const tf2::Quaternion q = delta.getRotation();
  prior.motion.setTranslation(sl::Translation(t.x(), t.y(), t.z()));
  prior.motion.setOrientation(sl::Orientation(sl::float4(q.x(), q.y(), q.z(), q.w())));
  prior.measured_axes = mMotionPriorAxes;
  prior.sensor_transform = mMotionPriorSensorTransf;
  prior.rejection_threshold = static_cast<float>(mMotionPriorRejThresh);

  // ----> Uncertainty of the step
  // The pose covariance of an odometry message grows with the travelled
  // distance: use the twist covariance (same axes, in the source frame) over the
  // interval, or the configured fallback proportional to the motion
  // Only the measured axes are filled: the ZED SDK warns about an uncertainty
  // given for the other ones
  auto measured = [this](int i) {
      return (mMotionPriorAxes & static_cast<sl::POSE_AXIS>(1u << i)) != sl::POSE_AXIS::NONE;
    };
  const auto & tw_cov = msg->twist.covariance;
  bool twist_cov_set = false;
  for (int i = 0; i < 6; i++) {
    if (measured(i) && tw_cov[i * 6 + i] > 0.0) {
      twist_cov_set = true;
    }
  }
  if (twist_cov_set) {
    for (int r = 0; r < 6; r++) {
      for (int c = 0; c < 6; c++) {
        if (measured(r) && measured(c)) {
          prior.covariance[r * 6 + c] = static_cast<float>(tw_cov[r * 6 + c] * dt * dt);
        }
      }
    }
  } else {
    // Minimum uncertainty per step (1 mm, 1 mrad): a still source would
    // otherwise claim a precision below the visual noise, and the ZED SDK
    // switches the motion prior off for the session after repeated rejections
    const double trans_std = std::max(mMotionPriorTransStdPerM * t.length(), 0.001);
    const double rot_std = std::max(
      mMotionPriorRotStdPerRad * static_cast<double>(q.getAngle()), 0.001);
    for (int i = 0; i < 6; i++) {
      if (measured(i)) {
        const double std_dev = (i < 3) ? trans_std : rot_std;
        prior.covariance[i * 6 + i] = static_cast<float>(std_dev * std_dev);
      }
    }
  }
  // <---- Uncertainty of the step

  mMotionPriorPrevPose = pose;
  mMotionPriorPrevStamp = stamp;

  sl::ERROR_CODE err = mZed->ingestMotionPrior(prior);
  if (err == sl::ERROR_CODE::INVALID_TIMESTAMP) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), steady_clock, 5000,
      "Motion prior discarded: the odometry samples arrive more than 2 seconds after the "
      "images. Check that the odometry and the camera use the same synchronized clock.");
  } else if (err != sl::ERROR_CODE::SUCCESS) {
    RCLCPP_WARN_STREAM_THROTTLE(
      get_logger(), steady_clock, 5000,
      "Motion prior discarded (" << sl::toString(err).c_str()
                                 << "): " << sl::toVerbose(err).c_str());
  }
}

#endif
void ZedCamera::callback_gnssFix(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
{
  auto cam_lock = lockCameraForCallback();
  if (!cam_lock.owns_lock()) {
    return;
  }

  sl::GNSSData gnssData;

  // ----> GNSS Fix stats
  double elapsed_sec = mGnssFixFreqTimer.toc();
  mGnssFix_sec->addValue(elapsed_sec);
  mGnssFixFreqTimer.tic();
  // <---- GNSS Fix stats

  if (!mGnssPubCheckTimer) {
    std::chrono::milliseconds gnssTimeout_msec(static_cast<int>(2000.0));
    mGnssPubCheckTimer = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(
        gnssTimeout_msec),
      std::bind(&ZedCamera::callback_gnssPubTimerTimeout, this));
  } else {
    mGnssPubCheckTimer->reset();
  }

  mGnssMsgReceived = true;

  RCLCPP_INFO_ONCE(get_logger(), "=== GNSS subscriber ===");
  RCLCPP_INFO_ONCE(
    get_logger(),
    " * First message received. GNSS Sender active.");

  mGnssServiceStr = "";
  mGnssService = msg->status.service;
  if (mGnssService & sensor_msgs::msg::NavSatStatus::SERVICE_GPS) {
    mGnssServiceStr += "GPS ";
  }
  if (mGnssService & sensor_msgs::msg::NavSatStatus::SERVICE_GLONASS) {
    mGnssServiceStr += "GLONASS ";
  }
  if (mGnssService & sensor_msgs::msg::NavSatStatus::SERVICE_COMPASS) {
    mGnssServiceStr += "COMPASS ";
  }
  if (mGnssService & sensor_msgs::msg::NavSatStatus::SERVICE_GALILEO) {
    mGnssServiceStr += "GALILEO";
  }

  RCLCPP_INFO_STREAM_ONCE(
    get_logger(),
    " * Service: " << mGnssServiceStr.c_str());

  if (msg->status.status == sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX) {
    DEBUG_GNSS("callback_gnssFix: fix not valid");
    if (mGnssFixValid) {
      RCLCPP_INFO(get_logger(), "GNSS: signal lost.");
    }
    mGnssFixValid = false;

    return;
  }

  switch (msg->status.status) {
    case ::sensor_msgs::msg::NavSatStatus::STATUS_SBAS_FIX:
      gnssData.gnss_status = sl::GNSS_STATUS::RTK_FIX;
      break;
    case ::sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX:
      gnssData.gnss_status = sl::GNSS_STATUS::RTK_FLOAT;
      break;
    case ::sensor_msgs::msg::NavSatStatus::STATUS_FIX:
    default:
      gnssData.gnss_status = sl::GNSS_STATUS::SINGLE;
      break;
  }

  // ----> Check timestamp
  // Note: this is the ROS timestamp, not the GNSS timestamp that is available
  // in a
  //       "sensor_msgs/TimeReference message", e.g. `/time_reference`
  uint64_t ts_gnss_part_sec =
    static_cast<uint64_t>(msg->header.stamp.sec) * 1000000000;
  uint64_t ts_gnss_part_nsec =
    static_cast<uint64_t>(msg->header.stamp.nanosec);
  uint64_t ts_gnss_nsec = ts_gnss_part_sec + ts_gnss_part_nsec;

  DEBUG_STREAM_GNSS(
    "GNSS Ts: " << ts_gnss_part_sec / 1000000000 << " sec + "
                << ts_gnss_part_nsec << " nsec = "
                << ts_gnss_nsec << " nsec fused");

  if (ts_gnss_nsec <= mLastTs_gnss_nsec) {
    DEBUG_GNSS(
      "callback_gnssFix: data not valid (timestamp did not increment)");
    return;
  }

  DEBUG_STREAM_GNSS(
    "GNSS dT: " << ts_gnss_nsec - mLastTs_gnss_nsec
                << " nsec");
  mLastTs_gnss_nsec = ts_gnss_nsec;
  // <---- Check timestamp

  mGnssTimestamp = rclcpp::Time(ts_gnss_nsec, RCL_ROS_TIME);
  DEBUG_STREAM_GNSS("Stored Ts: " << mGnssTimestamp.nanoseconds());

  double altit = msg->altitude;
  if (mGnssZeroAltitude) {
    altit = 0.0;
  }
  double latit = msg->latitude;
  double longit = msg->longitude;

  // std::lock_guard<std::mutex> lock(mGnssDataMutex);
  gnssData.ts.setNanoseconds(ts_gnss_nsec);
  gnssData.setCoordinates(latit, longit, altit, false);

  if (msg->position_covariance_type !=
    sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN)
  {
    gnssData.latitude_std = msg->position_covariance[0];
    gnssData.longitude_std = msg->position_covariance[1 * 3 + 1];
    gnssData.altitude_std = msg->position_covariance[2 * 3 + 2];
    if (mGnssZeroAltitude) {
      gnssData.altitude_std = 1e-9;
    }
    std::array<double, 9> position_covariance{};
    position_covariance[0] = gnssData.latitude_std * mGnssHcovMul;    // X
    position_covariance[1 * 3 + 1] =
      gnssData.longitude_std * mGnssHcovMul;      // Y
    position_covariance[2 * 3 + 2] =
      gnssData.altitude_std * mGnssVcovMul;      // Z
    gnssData.position_covariance = position_covariance;
  }

  if (!mGnssFixValid) {
    DEBUG_GNSS("GNSS: valid fix received.");
    DEBUG_STREAM_GNSS(
      " * First valid datum - Lat: "
        << std::fixed << std::setprecision(9) << latit
        << "° - Long: " << longit << "° - Alt: " << altit
        << " m");
  }

  mGnssFixValid = true;    // Used to keep track of signal loss

  // The positional tracking and the fusion can be restarting in the grab
  // thread or in the module services group: skip this fix instead of blocking
  // the default callback group
  std::unique_lock<std::mutex> restart_lock(mPtRestartMutex, std::try_to_lock);
  if (restart_lock.owns_lock() && mZed->isOpened() &&
    mZed->isPositionalTrackingEnabled())
  {
    auto ingest_error = mFusion.ingestGNSSData(gnssData);
    if (ingest_error == sl::FUSION_ERROR_CODE::SUCCESS) {
      DEBUG_STREAM_GNSS(
        "Datum ingested - ["
          << mGnssTimestamp.nanoseconds() << " nsec] " << latit
          << "°," << longit << "° / " << altit << " m");
    } else {
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "Ingest error occurred when ingesting GNSSData: "
          << sl::toString(ingest_error));
    }
    mGnssFixNew = true;
  }
}

void ZedCamera::callback_clickedPoint(
  const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  auto cam_lock = lockCameraForCallback();
  if (!cam_lock.owns_lock()) {
    return;
  }

  // ----> Check for result subscribers
  size_t markerSubCount = 0;
  size_t planeSubCount = 0;
  try {
    if (mPubMarker) {markerSubCount = mPubMarker->get_subscription_count();}
    if (mPubPlane) {planeSubCount = mPubPlane->get_subscription_count();}
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_MAP(
      "callback_clickedPoint: Exception while counting point plane "
      "subscribers");
    return;
  }

  if ((markerSubCount + planeSubCount) == 0) {
    return;
  }
  // <---- Check for result subscribers

  rclcpp::Time ts = get_clock()->now();

  float X = msg->point.x;
  float Y = msg->point.y;
  float Z = msg->point.z;

  RCLCPP_INFO_STREAM(
    get_logger(), "Clicked 3D point [X FW, Y LF, Z UP]: ["
      << X << "," << Y << "," << Z << "]");

  // ----> Transform the point from `map` frame to `left_camera_frame_optical`
  double camX, camY, camZ;
  try {
    // Save the transformation
    geometry_msgs::msg::TransformStamped m2o =
      mTfBuffer->lookupTransform(
      mLeftCamOptFrameId, msg->header.frame_id,
      TIMEZERO_SYS, rclcpp::Duration(1, 0));

    RCLCPP_INFO(
      get_logger(),
      "'%s' -> '%s': {%.3f,%.3f,%.3f} {%.3f,%.3f,%.3f,%.3f}",
      msg->header.frame_id.c_str(), mLeftCamOptFrameId.c_str(),
      m2o.transform.translation.x, m2o.transform.translation.y,
      m2o.transform.translation.z, m2o.transform.rotation.x,
      m2o.transform.rotation.y, m2o.transform.rotation.z,
      m2o.transform.rotation.w);

    // Get the TF2 transformation
    geometry_msgs::msg::PointStamped ptCam;

    tf2::doTransform(*(msg.get()), ptCam, m2o);

    camX = ptCam.point.x;
    camY = ptCam.point.y;
    camZ = ptCam.point.z;

    RCLCPP_INFO(
      get_logger(),
      "Point in camera coordinates [Z FW, X RG, Y DW]: {%.3f,%.3f,%.3f}",
      camX, camY, camZ);
  } catch (tf2::TransformException & ex) {
    rclcpp::Clock steady_clock(RCL_STEADY_TIME);
    RCLCPP_WARN_THROTTLE(
      get_logger(), steady_clock, 1000.0,
      "Transform error: %s", ex.what());
    RCLCPP_WARN_THROTTLE(
      get_logger(), steady_clock, 1000.0,
      "The tf from '%s' to '%s' is not available.",
      msg->header.frame_id.c_str(),
      mLeftCamOptFrameId.c_str());

    return;
  }
  // <---- Transform the point from `map` frame to `left_camera_frame_optical`

  // ----> Project the point into 2D image coordinates
  sl::CalibrationParameters zedParam;
  zedParam = mZed->getCameraInformation(mMatResol)
    .camera_configuration.calibration_parameters;                 // ok

  float f_x = zedParam.left_cam.fx;
  float f_y = zedParam.left_cam.fy;
  float c_x = zedParam.left_cam.cx;
  float c_y = zedParam.left_cam.cy;

  float out_scale_factor = static_cast<float>(mMatResol.width) / mCamWidth;

  float u = ((camX / camZ) * f_x + c_x) / out_scale_factor;
  float v = ((camY / camZ) * f_y + c_y) / out_scale_factor;
  DEBUG_STREAM_MAP(
    "Clicked point image coordinates: ["
      << u << "," << v
      << "] - out_scale_factor: " << out_scale_factor);
  // <---- Project the point into 2D image coordinates

  // ----> Extract plane from clicked point
  sl::Plane plane;
  sl::PlaneDetectionParameters params;
  params.max_distance_threshold = mPdMaxDistanceThreshold;
  params.normal_similarity_threshold = mPdNormalSimilarityThreshold;
  sl::ERROR_CODE err = mZed->findPlaneAtHit(sl::uint2(u, v), plane, params);
  if (err != sl::ERROR_CODE::SUCCESS) {
    RCLCPP_WARN(
      get_logger(),
      "Error extracting plane at point [%.3f,%.3f,%.3f]: %s", X, Y,
      Z, sl::toString(err).c_str());
    return;
  }

  sl::float3 center = plane.getCenter();
  sl::float2 dims = plane.getExtents();

  if (dims[0] == 0 || dims[1] == 0) {
    RCLCPP_INFO(
      get_logger(), "Plane not found at point [%.3f,%.3f,%.3f]", X,
      Y, Z);
    return;
  }

  DEBUG_MAP(
    "Found plane at point [%.3f,%.3f,%.3f] -> Center: [%.3f,%.3f,%.3f], "
    "Dims: %.3fx%.3f",
    X, Y, Z, center.x, center.y, center.z, dims[0], dims[1]);
  // <---- Extract plane from clicked point

  if (markerSubCount > 0) {
    // ----> Publish a blue sphere in the clicked point
    auto pt_marker = std::make_unique<visualization_msgs::msg::Marker>();
    // Set the frame ID and timestamp.  See the TF tutorials for information
    // on these.
    static int hit_pt_id =
      0;      // This ID must be unique in the same process. Thus it is good to
              // keep it as a static variable
    pt_marker->header.stamp = mUsePubTimestamps ? get_clock()->now() : ts;
    // Set the marker action.  Options are ADD and DELETE
    pt_marker->action = visualization_msgs::msg::Marker::ADD;
    pt_marker->lifetime = rclcpp::Duration(0, 0);

    // Set the namespace and id for this marker.  This serves to create a
    // unique ID Any marker sent with the same namespace and id will overwrite
    // the old one
    pt_marker->ns = "plane_hit_points";
    pt_marker->id = hit_pt_id++;
    pt_marker->header.frame_id = mMapFrameId;

    // Set the marker type.
    pt_marker->type = visualization_msgs::msg::Marker::SPHERE;

    // Set the pose of the marker.
    // This is a full 6DOF pose relative to the frame/time specified in the
    // header
    pt_marker->pose.position.x = X;
    pt_marker->pose.position.y = Y;
    pt_marker->pose.position.z = Z;
    pt_marker->pose.orientation.x = 0.0;
    pt_marker->pose.orientation.y = 0.0;
    pt_marker->pose.orientation.z = 0.0;
    pt_marker->pose.orientation.w = 1.0;

    // Set the scale of the marker -- 1x1x1 here means 1m on a side
    pt_marker->scale.x = 0.025;
    pt_marker->scale.y = 0.025;
    pt_marker->scale.z = 0.025;

    // Set the color -- be sure to set alpha to something non-zero!
    pt_marker->color.r = 0.2f;
    pt_marker->color.g = 0.1f;
    pt_marker->color.b = 0.75f;
    pt_marker->color.a = 0.8;

    // Publish the marker
    DEBUG_STREAM_MAP("Publishing PT MARKER message");
    try {
      if (mPubMarker) {mPubMarker->publish(std::move(pt_marker));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
    // ----> Publish a blue sphere in the clicked point

    // ----> Publish the plane as green mesh
    auto plane_marker = std::make_unique<visualization_msgs::msg::Marker>();
    // Set the frame ID and timestamp.  See the TF tutorials for information
    // on these.
    static int plane_mesh_id =
      0;      // This ID must be unique in the same process. Thus it is good to
              // keep it as a static variable
    plane_marker->header.stamp = mUsePubTimestamps ? get_clock()->now() : ts;
    // Set the marker action.  Options are ADD and DELETE
    plane_marker->action = visualization_msgs::msg::Marker::ADD;
    plane_marker->lifetime = rclcpp::Duration(0, 0);

    // Set the namespace and id for this marker.  This serves to create a
    // unique ID Any marker sent with the same namespace and id will overwrite
    // the old one
    plane_marker->ns = "plane_meshes";
    plane_marker->id = plane_mesh_id++;
    plane_marker->header.frame_id = mLeftCamFrameId;

    // Set the marker type.
    plane_marker->type = visualization_msgs::msg::Marker::TRIANGLE_LIST;

    // Set the pose of the marker.  This isplane_marker
    plane_marker->pose.orientation.w = 1.0;

    // Set the color -- be sure to set alpha to something non-zero!
    plane_marker->color.r = 0.10f;
    plane_marker->color.g = 0.75f;
    plane_marker->color.b = 0.20f;
    plane_marker->color.a = 0.75;

    // Set the scale of the marker -- 1x1x1 here means 1m on a side
    plane_marker->scale.x = 1.0;
    plane_marker->scale.y = 1.0;
    plane_marker->scale.z = 1.0;

    sl::Mesh mesh = plane.extractMesh();
    size_t triangCount = mesh.getNumberOfTriangles();
    size_t ptCount = triangCount * 3;
    plane_marker->points.resize(ptCount);
    plane_marker->colors.resize(ptCount);

    size_t ptIdx = 0;
    for (size_t t = 0; t < triangCount; t++) {
      for (int p = 0; p < 3; p++) {
        uint vIdx = mesh.triangles[t][p];
        plane_marker->points[ptIdx].x = mesh.vertices[vIdx][0];
        plane_marker->points[ptIdx].y = mesh.vertices[vIdx][1];
        plane_marker->points[ptIdx].z = mesh.vertices[vIdx][2];

        // Set the color -- be sure to set alpha to something non-zero!
        plane_marker->colors[ptIdx].r = 0.10f;
        plane_marker->colors[ptIdx].g = 0.75f;
        plane_marker->colors[ptIdx].b = 0.20f;
        plane_marker->colors[ptIdx].a = 0.75;

        ptIdx++;
      }
    }

    // Publish the marker
    DEBUG_STREAM_MAP("Publishing PLANE MARKER message");
    try {
      if (mPubMarker) {mPubMarker->publish(std::move(plane_marker));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
    // <---- Publish the plane as green mesh
  }

  if (planeSubCount > 0) {
    // ----> Publish the plane as custom message

    auto planeMsg = std::make_unique<zed_msgs::msg::PlaneStamped>();
    planeMsg->header.stamp = mUsePubTimestamps ? get_clock()->now() : ts;
    planeMsg->header.frame_id = mLeftCamFrameId;

    // Plane equation
    sl::float4 sl_coeff = plane.getPlaneEquation();
    planeMsg->coefficients.coef[0] = static_cast<double>(sl_coeff[0]);
    planeMsg->coefficients.coef[1] = static_cast<double>(sl_coeff[1]);
    planeMsg->coefficients.coef[2] = static_cast<double>(sl_coeff[2]);
    planeMsg->coefficients.coef[3] = static_cast<double>(sl_coeff[3]);

    // Plane Normal
    sl::float3 sl_normal = plane.getNormal();
    planeMsg->normal.x = sl_normal[0];
    planeMsg->normal.y = sl_normal[1];
    planeMsg->normal.z = sl_normal[2];

    // Plane Center
    sl::float3 sl_center = plane.getCenter();
    planeMsg->center.x = sl_center[0];
    planeMsg->center.y = sl_center[1];
    planeMsg->center.z = sl_center[2];

    // Plane extents
    auto sl_extents = plane.getExtents();  // sl::float3 before ZED SDK 5.1
    planeMsg->extents[0] = sl_extents[0];
    planeMsg->extents[1] = sl_extents[1];

    // Plane pose
    sl::Pose sl_pose = plane.getPose();
    sl::Orientation sl_rot = sl_pose.getOrientation();
    sl::Translation sl_tr = sl_pose.getTranslation();

    planeMsg->pose.rotation.x = sl_rot.ox;
    planeMsg->pose.rotation.y = sl_rot.oy;
    planeMsg->pose.rotation.z = sl_rot.oz;
    planeMsg->pose.rotation.w = sl_rot.ow;

    planeMsg->pose.translation.x = sl_tr.x;
    planeMsg->pose.translation.y = sl_tr.y;
    planeMsg->pose.translation.z = sl_tr.z;

    // Plane Bounds
    std::vector<sl::float3> sl_bounds = plane.getBounds();
    planeMsg->bounds.points.resize(sl_bounds.size());
    memcpy(
      planeMsg->bounds.points.data(), sl_bounds.data(),
      3 * sl_bounds.size() * sizeof(float));

    // Plane mesh
    sl::Mesh sl_mesh = plane.extractMesh();
    size_t triangCount = sl_mesh.triangles.size();
    size_t ptsCount = sl_mesh.vertices.size();
    planeMsg->mesh.triangles.resize(triangCount);
    planeMsg->mesh.vertices.resize(ptsCount);

    // memcpy not allowed because data types are different
    for (size_t i = 0; i < triangCount; i++) {
      planeMsg->mesh.triangles[i].vertex_indices[0] = sl_mesh.triangles[i][0];
      planeMsg->mesh.triangles[i].vertex_indices[1] = sl_mesh.triangles[i][1];
      planeMsg->mesh.triangles[i].vertex_indices[2] = sl_mesh.triangles[i][2];
    }

    // memcpy not allowed because data types are different
    for (size_t i = 0; i < ptsCount; i++) {
      planeMsg->mesh.vertices[i].x = sl_mesh.vertices[i][0];
      planeMsg->mesh.vertices[i].y = sl_mesh.vertices[i][1];
      planeMsg->mesh.vertices[i].z = sl_mesh.vertices[i][2];
    }

    DEBUG_STREAM_MAP("Publishing PLANE message");
    try {
      if (mPubPlane) {mPubPlane->publish(std::move(planeMsg));}
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM("Message publishing generic exception: ");
    }
    // <---- Publish the plane as custom message
  }
}

void ZedCamera::callback_setRoi(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<zed_msgs::srv::SetROI_Request> req,
  std::shared_ptr<zed_msgs::srv::SetROI_Response> res)
{
  (void)request_header;

  auto cam_lock = lockCameraForCallback();
  if (!cam_lock.owns_lock()) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  RCLCPP_INFO(get_logger(), "** Set ROI service called **");

  if (mDepthDisabled) {
    std::string err_msg =
      "Error while setting ZED SDK region of interest: depth processing is "
      "disabled!";

    RCLCPP_WARN_STREAM(get_logger(), " * " << err_msg);

    res->message = err_msg;
    res->success = false;
    return;
  }

  RCLCPP_INFO_STREAM(get_logger(), " * ROI string: " << req->roi.c_str());

  if (req->roi == "") {
    std::string err_msg =
      "Error while setting ZED SDK region of interest: a vector of "
      "normalized points describing a "
      "polygon is required. e.g. "
      "'[[0.5,0.25],[0.75,0.5],[0.5,0.75],[0.25,0.5]]'";

    RCLCPP_WARN_STREAM(get_logger(), " * " << err_msg);

    res->message = err_msg;
    res->success = false;
    return;
  }

  std::string error;
  std::vector<std::vector<float>> parsed_poly =
    sl_tools::parseStringMultiVector_float(req->roi, error);

  if (error != "") {
    std::string err_msg = "Error while setting ZED SDK region of interest: ";
    err_msg += error;

    RCLCPP_WARN_STREAM(get_logger(), " * " << err_msg);

    res->message = err_msg;
    res->success = false;
    return;
  }

  // ----> Set Region of Interest
  // Create mask
  RCLCPP_INFO(get_logger(), " * Setting ROI");
  std::vector<sl::float2> sl_poly;
  parseRoiPoly(parsed_poly, sl_poly);

  sl::Resolution resol(mCamWidth, mCamHeight);
  sl::Mat roi_mask(resol, sl::MAT_TYPE::U8_C1, sl::MEM::CPU);
  if (!sl_tools::generateROI(sl_poly, roi_mask)) {
    std::string err_msg =
      "Error generating the region of interest image mask. ";
    err_msg += error;

    RCLCPP_WARN_STREAM(get_logger(), "  * " << err_msg);

    res->message = err_msg;
    res->success = false;
    return;
  } else {
    sl::ERROR_CODE err = mZed->setRegionOfInterest(roi_mask);
    if (err != sl::ERROR_CODE::SUCCESS) {
      std::string err_msg =
        "Error while setting ZED SDK region of interest: ";
      err_msg += sl::toString(err).c_str();

      RCLCPP_WARN_STREAM(get_logger(), "  * " << err_msg);

      mManualRoiEnabled = false;


      if (_nitrosDisabled) {
        if (mPubRoiMask.getTopic().empty()) {
#ifdef FOUND_HUMBLE
          mPubRoiMask = image_transport::create_publisher(
            this, mRoiMaskTopic,
            mQos.get_rmw_qos_profile());
#else
          mPubRoiMask = image_transport::create_publisher(
            this, mRoiMaskTopic,
            mQos.get_rmw_qos_profile(), mPubOpt);
#endif
          RCLCPP_INFO_STREAM(
            get_logger(), " * Advertised on topic: "
              << mPubRoiMask.getTopic());
        }
      } else {
#ifdef FOUND_ISAAC_ROS_NITROS
        if (!mNitrosPubRoiMask) {
          mNitrosPubRoiMask = std::make_shared<
            nvidia::isaac_ros::nitros::ManagedNitrosPublisher<
              nvidia::isaac_ros::nitros::NitrosImage>>(
            this, mRoiMaskTopic,
            nvidia::isaac_ros::nitros::nitros_image_bgra8_t::
            supported_type_name,
            nvidia::isaac_ros::nitros::NitrosDiagnosticsConfig(), mQos);
          RCLCPP_INFO_STREAM(
            get_logger(),
            " * Advertised on topic: " << mRoiMaskTopic);
          RCLCPP_INFO_STREAM(
            get_logger(), " * Advertised on topic: "
              << mRoiMaskTopic + "/nitros");
        }
#endif
      }

      res->message = err_msg;
      res->success = false;
      return;
    } else {
      RCLCPP_INFO(get_logger(), "  * Region of Interest correctly set.");

      mManualRoiEnabled = true;
      mManualRoiMask.clone(roi_mask);
      mManualRoiModules = {sl::MODULE::ALL};

      res->message = "Region of Interest correctly set.";
      res->success = true;
      return;
    }
  }
  // <---- Set Region of Interest
}

void ZedCamera::callback_resetRoi(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
  std::shared_ptr<std_srvs::srv::Trigger_Response> res)
{
  auto cam_lock = lockCameraForCallback();
  if (!cam_lock.owns_lock()) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  RCLCPP_INFO(get_logger(), "** Reset ROI service called **");

  if (mDepthDisabled) {
    std::string err_msg =
      "Error while resetting ZED SDK region of interest: depth processing "
      "is "
      "disabled!";

    RCLCPP_WARN_STREAM(get_logger(), " * " << err_msg);

    res->message = err_msg;
    res->success = false;
    return;
  }

  sl::Mat empty_roi;
  sl::ERROR_CODE err = mZed->setRegionOfInterest(empty_roi);

  if (err != sl::ERROR_CODE::SUCCESS) {
    std::string err_msg =
      " * Error while resetting ZED SDK region of interest: ";
    err_msg += sl::toString(err);

    RCLCPP_WARN_STREAM(
      get_logger(),
      " * Error while resetting ZED SDK region of interest: " << err_msg);

    mManualRoiEnabled = false;

    res->message = err_msg;
    res->success = false;
  } else {
    RCLCPP_INFO(get_logger(), " * Region of Interest correctly reset.");

    mManualRoiEnabled = false;

    res->message = "Region of Interest correctly reset.";
    res->success = true;
    return;
  }
}

void ZedCamera::callback_reboot(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
  std::shared_ptr<std_srvs::srv::Trigger_Response> res)
{
  (void)request_header;
  (void)req;

  RCLCPP_INFO(get_logger(), "** Reboot camera service called **");

  // Every callback of the node that uses the camera (timers, services,
  // subscribers, parameters, diagnostic) belongs to the default mutually
  // exclusive callback group, like this one: none of them runs before this
  // callback returns. The services that enable a module have their own
  // callback group and lock `mRebootMutex` too. The data threads are stopped
  // and started again here.
  std::lock_guard<std::mutex> lock(mRebootMutex);

  if (mNodeDeinitialized || mZed == nullptr) {
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }

  try {
    rebootCamera(res);
  } catch (const std::exception & e) {
    // The camera and the data threads are in an unknown state: stop the node
    // instead of leaving it running without data
    mCamReboot.stop("failed");
    res->success = false;
    const std::string reason = std::string("The camera reboot failed (") + e.what() + ")";
    res->message = reason + ": the node is stopped.";
    stopOnFatalError(reason);
  }
}

void ZedCamera::rebootCamera(std::shared_ptr<std_srvs::srv::Trigger_Response> res)
{
  if (mGnssFusionEnabled) {
    res->message = "The camera cannot be rebooted while the GNSS fusion is enabled.";
    res->success = false;
    RCLCPP_WARN_STREAM(get_logger(), res->message);
    return;
  }

  // GMSL cameras are rebooted by restarting the GMSL capture, USB cameras by
  // their sensors module: only the ZED 2 and the ZED 2i have one that can do it
  const bool gmsl =
    mZed->getCameraInformation().input_type == sl::INPUT_TYPE::GMSL;
  if (!gmsl && mCamRealModel != sl::MODEL::ZED2 &&
    mCamRealModel != sl::MODEL::ZED2i)
  {
    res->message = std::string("The ") + sl::toString(mCamRealModel).c_str() +
      " cannot be rebooted: only the GMSL cameras, the ZED 2 and the ZED 2i can.";
    res->success = false;
    RCLCPP_WARN_STREAM(get_logger(), res->message);
    return;
  }

  RCLCPP_WARN(
    get_logger(),
    "Rebooting the camera: no data is published until it is reopened.");
  if (gmsl) {
    RCLCPP_WARN(
      get_logger(),
      "The other GMSL cameras of this device can stop for a few seconds.");
  }
  const auto reboot_start = std::chrono::steady_clock::now();
  mCamReboot.start();
  mDiagUpdater.force_update();

  // ----> Stop the data threads
  mThreadStop = true;
  for (std::thread * th : {&mSensThread, &mVdThread, &mPcThread, &mGrabThread}) {
    try {
      if (th->joinable()) {
        th->join();
      }
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM("Thread joining exception: " << e.what());
    }
  }
  if (mPathTimer) {mPathTimer->cancel();}
  if (mFusedPcTimer) {mFusedPcTimer->cancel();}
  if (mTempPubTimer) {mTempPubTimer->cancel();}
  // <---- Stop the data threads

  // ----> Close the camera
  std::string rec_msg;
  {
    std::lock_guard<std::mutex> rec_lock(mRecMutex);
    if (mRecording) {
      stopSvoRecording();
      rec_msg = " The SVO recording has been stopped.";
      RCLCPP_WARN(get_logger(), "SVO recording stopped by the camera reboot.");
    }
  }

  // The streaming server is started again with the camera
  const bool streaming = mStreamingServerRunning;
  if (streaming) {
    mZed->disableStreaming();
    mStreamingServerRunning = false;
  }

  // The positional tracking restarts from the last valid pose
  if (mPosTrackingStarted && mPosTrackingReady) {
    mRebootMap2BaseTransf = mMap2BaseTransf;
    mRebootOdom2BaseTransf = mOdom2BaseTransf;
    mRebootPoseRestore = true;
  }

  closeCamera();  // Saves the area memory if required

  // Closing the camera disabled the modules: the grab thread starts them again
  // if they are enabled
  mPosTrackingStarted = false;
  mSpatialMappingRunning = false;
  mObjDetRunning = false;
  mBodyTrkRunning = false;
  // <---- Close the camera

  sl::ERROR_CODE reboot_err = gmsl ?
    sl::Camera::reboot(sl::INPUT_TYPE::GMSL) :
    sl::Camera::reboot(mCamSerialNumber, true);
  if (reboot_err != sl::ERROR_CODE::SUCCESS) {
    RCLCPP_WARN_STREAM(
      get_logger(), "The camera could not be rebooted ("
        << sl::toString(reboot_err).c_str() << "): reopening it.");
  }

  // ----> Reopen the camera
  mZed = std::make_shared<sl::Camera>();
  if (!reopenCamera()) {
    res->success = false;
    if (mNodeDeinitialized) {
      mCamReboot.stop("interrupted by the node shutdown");
      res->message = "The node is shutting down.";
      return;
    }
    mCamReboot.stop("the camera did not come back");
    res->message = "The camera did not come back after the reboot: the node is stopped.";
    stopOnFatalError("The camera did not come back after the reboot");
    return;
  }
  if (mNodeDeinitialized) {
    // Ctrl+C during the reopening: `deInitNode` closes the camera
    mCamReboot.stop("interrupted by the node shutdown");
    res->message = "The node is shutting down.";
    res->success = false;
    return;
  }
  // A disconnection in progress before the reboot is over: its timeout must
  // not apply to the reopened camera
  mCamDisconn.stop();
  mUptimer.tic();

  // The self-calibration can refine the calibration at each opening
  mLeftCamInfoMsg = std::make_shared<sensor_msgs::msg::CameraInfo>();
  mLeftCamInfoRawMsg = std::make_shared<sensor_msgs::msg::CameraInfo>();
  mRightCamInfoMsg = std::make_shared<sensor_msgs::msg::CameraInfo>();
  mRightCamInfoRawMsg = std::make_shared<sensor_msgs::msg::CameraInfo>();
  fillCamInfo(
    mZed, mLeftCamInfoMsg, mRightCamInfoMsg, mLeftCamOptFrameId,
    mRightCamOptFrameId);
  fillCamInfo(
    mZed, mLeftCamInfoRawMsg, mRightCamInfoRawMsg, mLeftCamOptFrameId,
    mRightCamOptFrameId, true);

  restoreRegionOfInterest();

  // The reboot restored the default video settings: apply all of them again
  {
    std::lock_guard<std::mutex> dyn_lock(mDynParMutex);
    mCamSettingsDirty = true;
    mVideoSettingsRetryCount = 0;
    // The automatic modes are switched off below: switch them on again
    mTriggerAutoExpGain = mCamAutoExpGain;
    mTriggerAutoWB = mCamAutoWB && !sl_tools::isZEDXHDR(mCamUserModel);
  }
  // Disable AEC_AGC and Auto Whitebalance to trigger it if user set it to
  // automatic, as at start-up
  mZed->setCameraSettings(sl::VIDEO_SETTINGS::AEC_AGC, 0);
  // The white balance is fixed on the ZED X HDR cameras: the ZED SDK warns if it is set
  if (!sl_tools::isZEDXHDR(mCamRealModel)) {
    mZed->setCameraSettings(sl::VIDEO_SETTINGS::WHITEBALANCE_AUTO, 0);
  }
  {
    std::lock_guard<std::mutex> pt_lock(mPtMutex);
    mZed->grab();
  }

  if (streaming) {
    startStreamingServer();
  }

  initCudaBufferTransport();

  mThreadStop = false;
  mGrabStatus = sl::ERROR_CODE::LAST;
  initThreads();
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
  mCamReboot.stop(result.str());
  mDiagUpdater.force_update();

  msg << rec_msg;
  res->message = msg.str();
  res->success = (reboot_err == sl::ERROR_CODE::SUCCESS);
  RCLCPP_INFO_STREAM(get_logger(), res->message);
}

bool ZedCamera::reopenCamera()
{
  // Open the same camera again, also if it was selected by ID: the IDs can
  // change when the cameras restart. A virtual stereo camera keeps its input.
  if (mCamRealModel != sl::MODEL::VIRTUAL_ZED_X) {
    mInitParams.input.setFromSerialNumber(mCamSerialNumber);
  }

  // The camera is waited for as after a disconnection
  const int timeout_sec = mCamTimeoutSec * mMaxReconnectTemp;
  const auto start = std::chrono::steady_clock::now();

  while (!mNodeDeinitialized) {
    // Wait for the camera to be listed again before opening it, so that the
    // ZED SDK does not log an error for each attempt while it restarts
    if (mCamRealModel != sl::MODEL::VIRTUAL_ZED_X) {
      const auto devices = sl::Camera::getDeviceList();
      const bool listed = std::any_of(
        devices.begin(), devices.end(), [this](const sl::DeviceProperties & dev) {
          return dev.serial_number == static_cast<unsigned int>(mCamSerialNumber) &&
          dev.camera_state == sl::CAMERA_STATE::AVAILABLE;
        });
      mConnStatus = listed ? mZed->open(mInitParams) : sl::ERROR_CODE::CAMERA_NOT_DETECTED;
    } else {
      mConnStatus = mZed->open(mInitParams);
    }

    // Negative codes are warnings: the camera is open, with a fallback
    if (mConnStatus <= sl::ERROR_CODE::SUCCESS && mZed->isOpened()) {
      mConnStatus = sl::ERROR_CODE::SUCCESS;
      return true;
    }
    if (mConnStatus < sl::ERROR_CODE::SUCCESS) {
      // The settings that opened the camera before the reboot do not work anymore
      RCLCPP_ERROR_STREAM(
        get_logger(),
        "The camera could not be opened again (" << sl::toString(mConnStatus).c_str()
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
          "'general.camera_max_reconnect'): " << sl::toString(mConnStatus).c_str());
      return false;
    }

    mDiagUpdater.force_update();
    DEBUG_STREAM_COMM(
      "Camera not available yet after the reboot: " << sl::toString(mConnStatus).c_str());
    rclcpp::sleep_for(1s);
  }

  return false;
}

bool ZedCamera::isCameraListed() const
{
  const auto devices = sl::Camera::getDeviceList();
  if (mCamSerialNumber <= 0) {
    return !devices.empty();
  }
  return std::any_of(
    devices.begin(), devices.end(), [this](const sl::DeviceProperties & dev) {
      return dev.serial_number == static_cast<unsigned int>(mCamSerialNumber);
    });
}

void ZedCamera::restoreRegionOfInterest()
{
  if (mDepthDisabled) {
    return;
  }

  if (mAutoRoiEnabled) {
    sl::RegionOfInterestParameters roi_param;
    roi_param.depth_far_threshold_meters = mRoiDepthFarThresh;
    roi_param.image_height_ratio_cutoff = mRoiImgHeightRationCutOff;
    roi_param.auto_apply_module = mRoiModules;

    sl::ERROR_CODE err = mZed->startRegionOfInterestAutoDetection(roi_param);
    if (err != sl::ERROR_CODE::SUCCESS) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "The automatic Region of Interest could not be started again after the reboot: "
          << sl::toString(err).c_str());
    }
  }

  if (mManualRoiEnabled) {
    sl::ERROR_CODE err = mZed->setRegionOfInterest(mManualRoiMask, mManualRoiModules);
    if (err != sl::ERROR_CODE::SUCCESS) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "The Region of Interest could not be set again after the reboot: "
          << sl::toString(err).c_str());
      mManualRoiEnabled = false;
    }
  }
}

void ZedCamera::callback_toLL(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<robot_localization::srv::ToLL_Request> req,
  std::shared_ptr<robot_localization::srv::ToLL_Response> res)
{
  RCLCPP_INFO(get_logger(), "** Map to Lat/Long service called **");

  if (!mGnssFusionEnabled) {
    RCLCPP_WARN(get_logger(), " * GNSS fusion is not enabled");
    return;
  }

  if (mFusedPosTrackingStatus.gnss_fusion_status != sl::GNSS_FUSION_STATUS::OK) {
    RCLCPP_WARN(get_logger(), " * GNSS fusion is not yet ready");
    return;
  }

  sl::Translation map_pt;
  map_pt.x = req->map_point.x;
  map_pt.y = req->map_point.y;
  map_pt.z = req->map_point.z;

  sl::GeoPose geo_pose;
  sl::Pose map_pose;
  map_pose.pose_data.setIdentity();
  map_pose.pose_data.setTranslation(map_pt);
  {
    // The fusion can be restarting in the grab thread or in the module
    // services group
    std::lock_guard<std::mutex> restart_lock(mPtRestartMutex);
    mFusion.Camera2Geo(map_pose, geo_pose);
  }

  res->ll_point.altitude = geo_pose.latlng_coordinates.getAltitude();
  res->ll_point.latitude = geo_pose.latlng_coordinates.getLatitude(false);
  res->ll_point.longitude = geo_pose.latlng_coordinates.getLongitude(false);

  RCLCPP_INFO(
    get_logger(),
    "* Converted the MAP point (%.2fm,%.2fm,%.2fm)to GeoPoint "
    "%.6f°,%.6f° / %.2f m",
    req->map_point.x, req->map_point.y, req->map_point.z,
    geo_pose.latlng_coordinates.getLatitude(false),
    geo_pose.latlng_coordinates.getLongitude(false),
    geo_pose.latlng_coordinates.getAltitude());
}

void ZedCamera::callback_fromLL(
  const std::shared_ptr<rmw_request_id_t> request_header,
  const std::shared_ptr<robot_localization::srv::FromLL_Request> req,
  std::shared_ptr<robot_localization::srv::FromLL_Response> res)
{
  RCLCPP_INFO(get_logger(), "** Lat/Long to Map service called **");

  if (!mGnssFusionEnabled) {
    RCLCPP_WARN(get_logger(), " * GNSS fusion is not enabled");
    return;
  }

  if (mFusedPosTrackingStatus.gnss_fusion_status !=
    sl::GNSS_FUSION_STATUS::OK)
  {
    RCLCPP_WARN(get_logger(), " * GNSS fusion is not ready");
    return;
  }

  sl::LatLng ll_pt;
  ll_pt.setCoordinates(
    req->ll_point.latitude, req->ll_point.longitude,
    req->ll_point.altitude, false);

  sl::Pose sl_pt_cam;
  {
    // The fusion can be restarting in the grab thread or in the module
    // services group
    std::lock_guard<std::mutex> restart_lock(mPtRestartMutex);
    mFusion.Geo2Camera(ll_pt, sl_pt_cam);
  }

  // the point is already in the MAP Frame as it is converted from a GeoPoint
  res->map_point.x = sl_pt_cam.getTranslation().x;
  res->map_point.y = sl_pt_cam.getTranslation().y;
  res->map_point.z = sl_pt_cam.getTranslation().z;

  RCLCPP_INFO(
    get_logger(),
    "* Converted the GeoPoint %.6f°,%.6f° / %.2f m to MAP point "
    "(%.2fm,%.2fm,%.2fm)",
    ll_pt.getLatitude(false), ll_pt.getLongitude(false),
    ll_pt.getAltitude(), res->map_point.x, res->map_point.y,
    res->map_point.z);
}

void ZedCamera::callback_clock(
  const rosgraph_msgs::msg::Clock::SharedPtr msg)
{
  DEBUG_SIM("=== CLOCK CALLBACK ===");
  rclcpp::Time msg_time(msg->clock, RCL_ROS_TIME);

  try {
    if (msg_time != mLastClock) {
      mClockAvailable = true;
      DEBUG_SIM("Received an updated '/clock' message.");
    } else {
      mClockAvailable = false;
      DEBUG_SIM("Received a NOT updated '/clock' message.");
    }
    mLastClock = msg_time;
  } catch (...) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      "Error comparing clock messages: "
        << static_cast<int>(msg_time.get_clock_type())
        << " vs "
        << static_cast<int>(mLastClock.get_clock_type()));

    mClockAvailable = false;
  }
}

void ZedCamera::processRtRoi(rclcpp::Time ts)
{
  if (!mAutoRoiEnabled && !mManualRoiEnabled) {
    mAutoRoiStatus = sl::REGION_OF_INTEREST_AUTO_DETECTION_STATE::NOT_ENABLED;
    return;
  }

  if (mAutoRoiEnabled) {
    auto prevStatus = mAutoRoiStatus;
    mAutoRoiStatus = mZed->getRegionOfInterestAutoDetectionStatus();
    DEBUG_STREAM_ROI("Automatic ROI Status:" << sl::toString(mAutoRoiStatus));
    if (prevStatus ==
      sl::REGION_OF_INTEREST_AUTO_DETECTION_STATE::RUNNING &&
      mAutoRoiStatus ==
      sl::REGION_OF_INTEREST_AUTO_DETECTION_STATE::READY)
    {
      RCLCPP_INFO(
        get_logger(),
        "Region of interest auto detection is done!");
    }
  }

  if (mAutoRoiStatus == sl::REGION_OF_INTEREST_AUTO_DETECTION_STATE::READY ||
    mManualRoiEnabled)
  {
    uint8_t subCount = 0;

    try {
      if (_nitrosDisabled) {
        subCount = mPubRoiMask.getNumSubscribers();
      } else {
#ifdef FOUND_ISAAC_ROS_NITROS
        subCount = count_subscribers(mRoiMaskTopic);
#endif
      }
    } catch (...) {
      rcutils_reset_error();
      DEBUG_STREAM_COMM("processRtRoi: Exception while counting subscribers");
      return;
    }

    if (subCount > 0) {
      DEBUG_ROI("Retrieve ROI Mask");
      sl::Mat roi_mask;
      mZed->getRegionOfInterest(roi_mask);

      DEBUG_ROI("Publish ROI Mask");

      if (_nitrosDisabled) {
        publishImageWithInfo(
          roi_mask, mPubIpcRoiMask, mPubRoiMask, mPubRoiMaskCamInfo, mPubRoiMaskCamInfoTrans,
          mLeftCamInfoMsg, mLeftCamOptFrameId, ts);
      } else {
#ifdef FOUND_ISAAC_ROS_NITROS
        publishImageWithInfo(
          roi_mask, mNitrosPubRoiMask, mPubRoiMaskCamInfo, mPubRoiMaskCamInfoTrans, mLeftCamInfoMsg,
          mLeftCamOptFrameId, ts);
#endif
      }
    }
  }
}

bool ZedCamera::startStreamingServer()
{
  DEBUG_STR("Starting streaming server");

  if (mZed->isStreamingEnabled()) {
    mZed->disableStreaming();
    RCLCPP_WARN(get_logger(), "A streaming server was already running and has been stopped");
  }

  sl::StreamingParameters params;
  params.adaptative_bitrate = mStreamingServerAdaptiveBitrate;
  params.bitrate = mStreamingServerBitrate;
  params.chunk_size = mStreamingServerChunckSize;
  params.codec = mStreamingServerCodec;
  params.gop_size = mStreamingServerGopSize;
  params.port = mStreamingServerPort;
  params.target_framerate = mStreamingServerTargetFramerate;

  sl::ERROR_CODE res;
  res = mZed->enableStreaming(params);
  if (res != sl::ERROR_CODE::SUCCESS) {
    RCLCPP_ERROR_STREAM(
      get_logger(), "Error starting the Streaming server: " << sl::toString(
        res) << " - " << sl::toVerbose(res));
    mStreamingServerRunning = false;
  } else {
    mStreamingServerRunning = true;
    RCLCPP_INFO(get_logger(), "Streaming server started");
  }
  return mStreamingServerRunning;
}

void ZedCamera::stopStreamingServer()
{
  if (mZed->isStreamingEnabled()) {
    mZed->disableStreaming();
    RCLCPP_INFO(get_logger(), "Streaming server stopped");
  } else {
    RCLCPP_WARN(get_logger(), "A streaming server was not enabled.");
  }

  mStreamingServerRunning = false;
  mStreamingServerRequired = false;
}

void ZedCamera::readHealthStatus()
{
  // The health checks are only computed by the ZED SDK when
  // 'general.enable_image_validity_check' is enabled: leave the flags cleared
  // otherwise, so nothing is reported as a camera issue.
  if (mImageValidityCheck <= 0) {
    return;
  }

  sl::HealthStatus status = mZed->getHealthStatus();
  mHealthLowImageQuality.store(status.low_image_quality);
  mHealthLowLighting.store(status.low_lighting);
  mHealthLowDepthReliability.store(status.low_depth_reliability);
  mHealthLowMotionSensReliability.store(status.low_motion_sensors_reliability);
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
  mHealthDuplicatedImage.store(status.duplicated_image);
#endif
}

void ZedCamera::publishHealthStatus()
{
  if (!mPubHealthStatus) {
    return;
  }

  if (mImageValidityCheck <= 0 || !mPublishStatus) {
    return;
  }

  size_t sub_count = 0;
  try {
    sub_count = mPubHealthStatus->get_subscription_count();
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_COMM("publishHealthStatus: Exception while counting subscribers");
    return;
  }

  if (sub_count == 0) {
    return;
  }

  // Values cached by readHealthStatus(), called by the grab thread just before
  // this method.
  auto msg = std::make_unique<zed_msgs::msg::HealthStatusStamped>();
  msg->header.stamp = mUsePubTimestamps ?
    get_clock()->now() :
    mFrameTimestamp;
  msg->header.frame_id = mBaseFrameId;
  msg->serial_number = mCamSerialNumber;
  msg->camera_name = mCameraName;
  msg->low_image_quality = mHealthLowImageQuality.load();
  msg->low_lighting = mHealthLowLighting.load();
  msg->low_depth_reliability = mHealthLowDepthReliability.load();
  msg->low_motion_sensors_reliability =
    mHealthLowMotionSensReliability.load();
#if defined(ZED_MSGS_ILLUMINANCE_AVAIL) && \
  (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  // Refreshed just above; -1 means unread or unsupported by this camera model.
  msg->scene_illuminance = mSceneIlluminance.load();
#endif
#if defined(ZED_MSGS_DUPLICATED_IMAGE_AVAIL) && \
  (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
  // Raised when the content of a frame is identical to one already received even
  // though its timestamp is new: a repeating or stalled stream.
  msg->duplicated_image = mHealthDuplicatedImage.load();
#endif

  mPubHealthStatus->publish(std::move(msg));
}

bool ZedCamera::publishSvoStatus(uint64_t frame_ts)
{
  if (!mSvoMode) {
    return false;
  }

  if (!mPubSvoStatus) {
    return false;
  }

  size_t subCount = 0;
  try {
    subCount = mPubSvoStatus->get_subscription_count();
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_COMM("publishSvoStatus: Exception while counting subscribers");
    return false;
  }

  if (subCount > 0) {
    auto msg = std::make_unique<zed_msgs::msg::SvoStatus>();

    // ----> Fill the status message
    msg->file_name = mSvoFilepath;
    msg->frame_id = mZed->getSVOPosition();
    msg->total_frames = mZed->getSVONumberOfFrames();
    msg->frame_ts = frame_ts;

    if (mSvoPause) {
      msg->status = zed_msgs::msg::SvoStatus::STATUS_PAUSED;
    } else if (mGrabStatus == sl::ERROR_CODE::END_OF_SVOFILE_REACHED) {
      msg->frame_id = msg->total_frames - 1;
      msg->status = zed_msgs::msg::SvoStatus::STATUS_END;
    } else {
      msg->status = zed_msgs::msg::SvoStatus::STATUS_PLAYING;
    }

    msg->loop_active = mSvoLoop;
    msg->loop_count = mSvoLoopCount;
    msg->real_time_mode = mSvoRealtime;
    // <---- Fill the status message

    // Publish the message
    if (mPubSvoStatus) {mPubSvoStatus->publish(std::move(msg));}
    return true;
  }
  return false;
}

void ZedCamera::callback_pubHeartbeat()
{
  if (!mPubHeartbeatStatus) {
    return;
  }

  if (!mPublishStatus) {
    return;
  }

  if (mThreadStop) {
    return;
  }

  // ----> Count the subscribers
  size_t sub_count = 0;
  try {
    sub_count = mPubHeartbeatStatus->get_subscription_count();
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
  msg->beat_count = ++mHeartbeatCount;
  msg->camera_sn = mCamSerialNumber;
  msg->full_name = this->get_fully_qualified_name();
  msg->node_name = this->get_name();
  msg->node_ns = this->get_namespace();
  msg->simul_mode = mSimMode;
  msg->svo_mode = mSvoMode;
  // <---- Fill the message

  // Publish the heartbeat
  if (mPubHeartbeatStatus) {mPubHeartbeatStatus->publish(std::move(msg));}
}

sl::Timestamp ZedCamera::getFrameSdkTimestamp()
{
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
  if (mTsReference == sl::TIME_REFERENCE::IMAGE_CENTER_OF_EXPOSURE) {
    sl::Timestamp ts =
      mZed->getTimestamp(sl::TIME_REFERENCE::IMAGE_CENTER_OF_EXPOSURE);
    if (ts.data_ns != 0) {
      return ts;
    }
    // The input carries no per-frame exposure (USB and HDR camera models): the SDK
    // returns 0. Fall back for the rest of the session instead of publishing
    // zeroed timestamps.
    mTsReference = sl::TIME_REFERENCE::IMAGE;
    RCLCPP_WARN(
      get_logger(),
      "'general.timestamp_reference' is set to 'IMAGE_CENTER_OF_EXPOSURE', but this "
      "input does not provide a per-frame exposure. Falling back to 'IMAGE'.");
  }
#endif
  return mZed->getTimestamp(sl::TIME_REFERENCE::IMAGE);
}

void ZedCamera::publishClock(const sl::Timestamp & ts)
{
  DEBUG_COMM("Publishing clock");

  if (!mPubClock) {
    return;
  }

  size_t subCount = 0;
  try {
    subCount = mPubClock->get_subscription_count();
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

  if (mPubClock) {mPubClock->publish(std::move(msg));}
}

}  // namespace stereolabs

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable
// when its library is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(stereolabs::ZedCamera)
