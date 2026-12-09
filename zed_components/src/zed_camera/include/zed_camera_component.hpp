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

#ifndef ZED_CAMERA_COMPONENT_HPP_
#define ZED_CAMERA_COMPONENT_HPP_

#include <atomic>
#include <chrono>
#include <sl/Camera.hpp>
#include <sl/Fusion.hpp>
#include <unordered_set>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include "sl_version.hpp"
#include "sl_tools.hpp"
#include "sl_cuda_buffer.hpp"
#include "sl_types.hpp"
#include "visibility_control.hpp"

namespace stereolabs
{

// Categorizes image topics for transport plugin filtering.
// IMAGE: visual data from sl::VIEW (8-bit: BGRA8, BGR8, MONO8)
// MEASURE: metric data from sl::MEASURE (float: 32FC1, or 16UC1 in OpenNI mode)
#ifndef STEREOLABS_IMAGE_TOPIC_TYPE_DEFINED
#define STEREOLABS_IMAGE_TOPIC_TYPE_DEFINED
enum class ImageTopicType { IMAGE, MEASURE };
#endif

class ZedCamera : public rclcpp::Node
{
public:
  ZED_COMPONENTS_PUBLIC
  explicit ZedCamera(const rclcpp::NodeOptions & options);

  virtual ~ZedCamera();

protected:
  // ----> Initialization functions
  void initNode();
  void initNodeImpl();
  void deInitNode();
  void stopOnFatalError(const std::string & reason);
  void callback_fatalError();

  void initParameters();
  void initServices();
  void initModuleServices();
  void initThreads();

  void getDebugParams();
  void getTopicEnableParams();
  void getSimParams();
  void getGeneralParams();
  void getSvoParams();
  void getVideoParams();
  void getRoiParams();
  void getDepthParams();
  void getPosTrackingParams();
  void getGnssFusionParams();
  void getSensorsParams();
  void getMappingParams();
  void getOdParams();
  void getCustomOdParams();
  void getBodyTrkParams();
  void getStreamingServerParams();
  void getAdvancedParams();

  void setTFCoordFrameNames();
  void initPublishers();
  void initVideoDepthPublishers();

  void initSubscribers();

  void fillCamInfo(
    const std::shared_ptr<sl::Camera> & zed,
    const sensor_msgs::msg::CameraInfo::SharedPtr & leftCamInfoMsg,
    const sensor_msgs::msg::CameraInfo::SharedPtr & rightCamInfoMsg,
    const std::string & leftFrameId, const std::string & rightFrameId,
    bool rawParam = false);

  bool startCamera();
  bool startPosTracking();
  void clearPaths();
  bool startPosTrackingLocked();  // caller must hold mPtMutex
  bool saveAreaMemoryFile(const std::string & filePath);
  bool start3dMapping();
  void stop3dMapping();
  bool startObjDetect();
  void stopObjDetect();
  bool startBodyTracking();
  void stopBodyTracking();
  bool startSvoRecording(std::string & errMsg);
  void stopSvoRecording();
  bool startStreamingServer();
  void stopStreamingServer();
  void closeCamera();
  // Executor callbacks that use the camera hold this lock: `deInitNode`, which
  // runs outside the executor on Ctrl+C, waits for them before closing the
  // camera. The lock is not owned when the node is shutting down: the callback
  // must return without using the camera.
  std::unique_lock<std::mutex> lockCameraForCallback();
  void rebootCamera(std::shared_ptr<std_srvs::srv::Trigger_Response> res);
  bool reopenCamera();
  bool isCameraListed() const;
  void restoreRegionOfInterest();
  // <---- Initialization functions

  // ----> Dynamic Parameters Handlers
  // Video/Depth
  bool handleVideoDepthDynamicParams(
    const rclcpp::Parameter & param,
    rcl_interfaces::msg::SetParametersResult & result);
  bool handleGmsl2Params(
    const rclcpp::Parameter & param,
    rcl_interfaces::msg::SetParametersResult & result);
  bool handleUsb3Params(
    const rclcpp::Parameter & param,
    rcl_interfaces::msg::SetParametersResult & result);
  bool handleCommonVideoParams(
    const rclcpp::Parameter & param,
    rcl_interfaces::msg::SetParametersResult & result);
  bool handleDepthParams(
    const rclcpp::Parameter & param,
    rcl_interfaces::msg::SetParametersResult & result);
  // Object Detection
  bool handleOdDynamicParams(
    const rclcpp::Parameter & param,
    rcl_interfaces::msg::SetParametersResult & result);
  bool handleCustomOdDynamicParams(
    const rclcpp::Parameter & param,
    rcl_interfaces::msg::SetParametersResult & result);
  // Body Tracking
  bool handleBodyTrkDynamicParams(
    const rclcpp::Parameter & param,
    rcl_interfaces::msg::SetParametersResult & result);
  // <---- Dynamic Parameters Handlers

  // ----> Callbacks
  void callback_pubFusedPc();
  void callback_pubPaths();
  void callback_pubTemp();
  void callback_pubHeartbeat();
  void callback_gnssPubTimerTimeout();
  rcl_interfaces::msg::SetParametersResult callback_dynamicParamChange(
    std::vector<rclcpp::Parameter> parameters);
  void callback_updateDiagnostic(
    diagnostic_updater::DiagnosticStatusWrapper & stat);

  void callback_enableDepth(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::SetBool_Request> req,
    std::shared_ptr<std_srvs::srv::SetBool_Response> res);
  void callback_resetOdometry(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
    std::shared_ptr<std_srvs::srv::Trigger_Response> res);
  void callback_resetPosTracking(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
    std::shared_ptr<std_srvs::srv::Trigger_Response> res);
  void callback_setPose(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<zed_msgs::srv::SetPose_Request> req,
    std::shared_ptr<zed_msgs::srv::SetPose_Response> res);
  void callback_saveAreaMemory(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<zed_msgs::srv::SaveAreaMemory_Request> req,
    std::shared_ptr<zed_msgs::srv::SaveAreaMemory_Response> res);
  void callback_enableObjDet(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::SetBool_Request> req,
    std::shared_ptr<std_srvs::srv::SetBool_Response> res);
  void callback_enableBodyTrk(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::SetBool_Request> req,
    std::shared_ptr<std_srvs::srv::SetBool_Response> res);
  void callback_enableMapping(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::SetBool_Request> req,
    std::shared_ptr<std_srvs::srv::SetBool_Response> res);
  void callback_enableStreaming(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::SetBool_Request> req,
    std::shared_ptr<std_srvs::srv::SetBool_Response> res);
  void callback_startSvoRec(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<zed_msgs::srv::StartSvoRec_Request> req,
    std::shared_ptr<zed_msgs::srv::StartSvoRec_Response> res);
  void callback_stopSvoRec(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
    std::shared_ptr<std_srvs::srv::Trigger_Response> res);
  void callback_pauseSvoRec(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::SetBool_Request> req,
    std::shared_ptr<std_srvs::srv::SetBool_Response> res);
  void callback_pauseSvoInput(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
    std::shared_ptr<std_srvs::srv::Trigger_Response> res);
  void callback_setSvoFrame(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<zed_msgs::srv::SetSvoFrame_Request> req,
    std::shared_ptr<zed_msgs::srv::SetSvoFrame_Response> res);
  void callback_clickedPoint(
    const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void callback_gnssFix(const sensor_msgs::msg::NavSatFix::SharedPtr msg);
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
  void callback_motionPrior(const nav_msgs::msg::Odometry::SharedPtr msg);
  void getMotionPriorParams();
  void publishMotionPriorLinks();
#endif
  void callback_clock(const rosgraph_msgs::msg::Clock::SharedPtr msg);
  void callback_setRoi(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<zed_msgs::srv::SetROI_Request> req,
    std::shared_ptr<zed_msgs::srv::SetROI_Response> res);
  void callback_resetRoi(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
    std::shared_ptr<std_srvs::srv::Trigger_Response> res);
  void callback_reboot(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
    std::shared_ptr<std_srvs::srv::Trigger_Response> res);
  void callback_toLL(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<robot_localization::srv::ToLL_Request> req,
    std::shared_ptr<robot_localization::srv::ToLL_Response> res);
  void callback_fromLL(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<robot_localization::srv::FromLL_Request> req,
    std::shared_ptr<robot_localization::srv::FromLL_Response> res);
  // <---- Callbacks

  // ----> Thread functions
  // Main thread
  void threadFunc_zedGrab();

  // Video/Depth thread
  void threadFunc_videoDepthElab();
  void setupVideoDepthThread();
  bool waitForVideoDepthData(std::unique_lock<std::mutex> & lock);
  void handleVideoDepthPublishing();
  // Point Cloud thread
  void threadFunc_pointcloudElab();
  void setupPointCloudThread();
  bool waitForPointCloudData(std::unique_lock<std::mutex> & lock);
  void handlePointCloudPublishing();
  // Sensors thread
  void threadFunc_pubSensorsData();
  // <---- Thread functions

  // ----> Publishing functions

  void publishImageWithInfo(
    const sl::Mat & img,
    const image_transport::Publisher & pubImg,
    const camInfoPub & infoPub,
    const camInfoPub & infoPubTrans,
    camInfoMsgPtr & camInfoMsg,
    const std::string & imgFrameId,
    const rclcpp::Time & t);

  // IPC-aware overload: publishes zero-copy via TypeAdapter rclcpp::Publisher
  // and compressed via image_transport when compression subscribers exist
  void publishImageWithInfo(
    const sl::Mat & img,
    const adaptedImagePub & ipcPubImg,
    const image_transport::Publisher & itPubImg,
    const camInfoPub & infoPub,
    const camInfoPub & infoPubTrans,
    camInfoMsgPtr & camInfoMsg,
    const std::string & imgFrameId,
    const rclcpp::Time & t);

#ifdef FOUND_ISAAC_ROS_NITROS
  void publishImageWithInfo(
    const sl::Mat & img,
    const nitrosImgPub & nitrosPubImg,
    const camInfoPub & infoPub,
    const camInfoPub & infoPubTrans,
    camInfoMsgPtr & camInfoMsg,
    const std::string & imgFrameId,
    const rclcpp::Time & t);
#endif
  void publishCameraInfo(
    const camInfoPub & infoPub,
    camInfoMsgPtr & camInfoMsg, const rclcpp::Time & t);

  // `rosidl::Buffer` CUDA transport for the data retrieved on GPU
  void initCudaBufferTransport();
  void resetCudaBufferTransport();
  bool publishCudaImage(
    const sl::Mat & img, const adaptedImagePub & pubImg,
    const std::string & imgFrameId, const rclcpp::Time & stamp);
  void publishGpuImage(
    const sl::Mat & img, const adaptedImagePub & ipcPubImg,
    const image_transport::Publisher & itPubImg,
    const std::string & imgFrameId, const rclcpp::Time & stamp);
  void publishGpuStereoImages(
    const sl::Mat & left, const sl::Mat & right,
    const adaptedImagePub & ipcPubImg, const image_transport::Publisher & itPubImg,
    const rclcpp::Time & t);
  bool downloadGpuMat(const sl::Mat & gpu, sl::Mat & cpu);
  void publishGpuPointCloud(const rclcpp::Time & stamp);
  void publishCpuPointCloud(const rclcpp::Time & stamp);

  void publishDepthMapWithInfo(const sl::Mat & depth, const rclcpp::Time & t);
  void publishDisparityMap(const sl::Mat & disparity, const rclcpp::Time & t);

  void processVideoDepth();
  bool updateVideoDepthSubscribers(bool force = false);
  bool areVideoDepthSubscribed();
  void snapshotVideoDepthSubscribers();
  void retrieveVideoDepth(bool gpu);
  bool retrieveLeftImage(bool gpu);
  bool retrieveLeftRawImage(bool gpu);
  bool retrieveRightImage(bool gpu);
  bool retrieveRightRawImage(bool gpu);
  bool retrieveLeftGrayImage(bool gpu);
  bool retrieveLeftRawGrayImage(bool gpu);
  bool retrieveRightGrayImage(bool gpu);
  bool retrieveRightRawGrayImage(bool gpu);
  bool retrieveDepthMap(bool gpu);
  bool retrieveDepthImage(bool gpu);
  bool retrieveConfidence(bool gpu);
  bool retrieveDisparityMap();
  bool retrieveDepthInfo();

  void publishVideoDepth(rclcpp::Time & out_pub_ts);
  void publishLeftAndRgbImages(const rclcpp::Time & t);
  void publishLeftRawAndRgbRawImages(const rclcpp::Time & t);
  void publishLeftGrayAndRgbGrayImages(const rclcpp::Time & t);
  void publishLeftRawGrayAndRgbRawGrayImages(const rclcpp::Time & t);
  void publishRightImages(const rclcpp::Time & t);
  void publishRightRawImages(const rclcpp::Time & t);
  void publishRightGrayImages(const rclcpp::Time & t);
  void publishRightRawGrayImages(const rclcpp::Time & t);
  void publishStereoImages(const rclcpp::Time & t);
  void publishStereoRawImages(const rclcpp::Time & t);
  void publishDepthImage(const rclcpp::Time & t);
  void publishDepthColorImage(const rclcpp::Time & t);
  void publishConfidenceMap(const rclcpp::Time & t);
  void publishDisparity(const rclcpp::Time & t);
  void publishDepthInfo(const rclcpp::Time & t);
  void publishCameraInfos(); // Used to publish camera infos when no video/depth is subscribed

  void checkRgbDepthSync();
  bool checkGrabAndUpdateTimestamp(rclcpp::Time & out_pub_ts);

  void processPointCloud();
  bool isPointCloudSubscribed();
  // Configures the reusable point cloud message (fields/size) for the given
  // resolution. Returns true if the buffer was (re)allocated this call.
  bool prepareCloudMsg(size_t width, size_t height);
  void publishPointCloud();
  void publishImuFrameAndTopic();
  bool areSensorsDataNeeded() const;

  void publishOdom(
    tf2::Transform & odom2baseTransf, sl::Pose & slPose, const tf2::Vector3 & linear_velocity,
    const tf2::Vector3 & angular_velocity,
    rclcpp::Time t);
  void publishPose();
  void publishPoseLandmarks();
  void publishGnssPose();
  void publishPoseStatus();
  void publishGnssPoseStatus();
  void publishGeoPoseStatus();
  void publishTFs(rclcpp::Time t);
  void publishCameraTFs(rclcpp::Time t);
  void publishOdomTF(rclcpp::Time t);
  void publishPoseTF(rclcpp::Time t);
  bool publishSensorsData(rclcpp::Time force_ts = TIMEZERO_ROS);
  // True (and logged once) if `err` means that the input cannot provide the
  // sensors data for the whole session
  bool isSensorsDataUnavailable(sl::ERROR_CODE err);
  void publishImuMessages(
    const sl::SensorsData & sens_data, const rclcpp::Time & ts_imu,
    size_t imu_SubCount, size_t imu_RawSubCount);
  void publishBaroMessage(
    const sl::SensorsData & sens_data, const rclcpp::Time & ts_baro,
    size_t pressSubCount);
  void publishMagMessage(
    const sl::SensorsData & sens_data, const rclcpp::Time & ts_mag,
    size_t imu_MagSubCount);
  void publishHealthStatus();
  /*! \brief Read the camera health status and cache it, so that both the
   * health status topic and the diagnostic updater use the same values
   * without querying the SDK from two different threads.
   */
  void readHealthStatus();
  bool publishSvoStatus(uint64_t frame_ts);

  void publishClock(const sl::Timestamp & ts);
  /*! \brief Get the SDK timestamp of the last grabbed frame, using the
   * reference selected by the `general.timestamp_reference` parameter.
   * Falls back to `TIME_REFERENCE::IMAGE` for the rest of the session if the
   * input does not provide a per-frame exposure (the SDK then returns 0).
   */
  sl::Timestamp getFrameSdkTimestamp();
  // <---- Publishing functions

  // ----> Utility functions
  bool isDepthRequired();
  // Synchronized publishing selects the frames only when it publishes fewer
  // frames than it grabs
  bool isSyncPubGated() const
  {
    return mSyncPubToTs && mVdPubRate > 0.0 && mVdPubRate < mCamGrabFrameRate;
  }
  bool updatePosTrackingSubscribers(bool force = false);
  bool isPosTrackingRequired();

  void applyVideoSettings();
  // A manual exposure, gain or white balance value switches the automatic mode
  // off: the parameter of the automatic mode is updated from the grab thread,
  // as it cannot be changed from the parameter callback
  void switchAutoExpGainOff();
  void switchAutoWBOff();
  void syncAutoModeParams();
  // Robustly enforce a single integer video setting on the camera.
  // Writes `value` when the current value cannot be read (read error) or
  // differs from `value`. Returns false if the write failed, so the caller
  // can keep the settings "dirty" and retry on a later cycle.
  bool applyVideoSetting(sl::VIDEO_SETTINGS setting, int value);
  // Reports a failed video setting. Returns true if retrying cannot help (the
  // setting or its value is refused by the camera or the input): it is then
  // reported once per apply cycle and not retried.
  bool checkVideoSettingError(sl::VIDEO_SETTINGS setting, sl::ERROR_CODE err);
  void applyAutoExposureGainSettings();
  void applyExposureGainSettings();
  void applyWhiteBalanceSettings();
  void applyBrightnessContrastHueSettings();
  void applySaturationSharpnessGammaSettings();
  void applyZEDXSettings();
  void applyZEDXExposureSettings();
  void applyZEDXAutoExposureTimeRange();
  // After the camera is open: the exposure time parameters are fitted to the
  // range of the camera in its video mode
  void fitExposureTimeToCamera();
  void applyZEDXExposureCompensation();
  void applyZEDXAnalogDigitalGain();
  void applyZEDXAutoAnalogGainRange();
  void applyZEDXAutoDigitalGainRange();
  void applyZEDXDenoising();
  void applyZEDXAEAntibanding();
  void readSceneIlluminance();

  void applyDepthSettings();

  void processOdometry();
  // True when the last pose can be used: the visual-inertial odometry tracked the
  // frame, or the pose followed the motion prior because the images could not be used
  bool isTrackedPoseValid() const;
  void processPose();
  void processGeoPose();
  void processSvoGnssData();

  void processDetectedObjects(rclcpp::Time t);
  void processBodies(rclcpp::Time t);

  void processRtRoi(rclcpp::Time t);

  bool setPose(float xt, float yt, float zt, float rr, float pr, float yr);
  void initTransforms();
  const std::string & poseFrameId() const;
  void selectPoseFrame(bool keepOdometry);
  void updateStaticTransforms();
  bool getSens2BaseTransform();
  bool getSens2CameraTransform();
  bool getCamera2BaseTransform();
  bool getGnss2BaseTransform();

  void startFusedPcTimer(double fusedPcRate);
  void startPathPubTimer(double pathTimerRate);
  void startTempPubTimer();
  void startHeartbeatTimer();

  // Region of Interest
  std::string getParam(
    std::string paramName,
    std::vector<std::vector<float>> & outVal);
  std::string parseRoiPoly(
    const std::vector<std::vector<float>> & in_poly,
    std::vector<sl::float2> & out_poly);
  // <---- Utility functions

private:
  // ZED SDK
  std::shared_ptr<sl::Camera> mZed;
  sl::InitParameters mInitParams;
  sl::RuntimeParameters mRunParams;

  // ----> Fusion module
  std::shared_ptr<sl::FusionConfiguration> mFusionConfig;
  sl::Fusion mFusion;
  sl::InitFusionParameters mFusionInitParams;
  sl::CameraIdentifier mCamUuid;
  // <---- Fusion module

  uint64_t mFrameCount = 0;
  uint32_t mSvoLoopCount = 0;

  // ----> Topics
  std::string mTopicRoot = "~/";

  // Image Topics
  std::string mLeftTopic;
  std::string mLeftRawTopic;
  std::string mRightTopic;
  std::string mRightRawTopic;
  std::string mRgbTopic;
  std::string mRgbRawTopic;
  std::string mStereoTopic;
  std::string mStereoRawTopic;
  std::string mLeftGrayTopic;
  std::string mLeftRawGrayTopic;
  std::string mRightGrayTopic;
  std::string mRightRawGrayTopic;
  std::string mRgbGrayTopic;
  std::string mRgbRawGrayTopic;

  // Depth Topics
  std::string mDisparityTopic; // Obbsolete
  std::string mDispMapTopic;
  std::string mDispImgTopic;
  std::string mDepthTopic;
  std::string mDepthImageTopic;
  std::string mDepthInfoTopic;
  std::string mConfMapTopic;
  std::string mPointcloudTopic;

  // Localization Topics
  std::string mOdomTopic;
  std::string mPoseTopic;
  std::string mPoseStatusTopic;
  std::string mPoseCovTopic;
  std::string mGnssPoseTopic;
  std::string mGnssPoseStatusTopic;
  std::string mGeoPoseTopic;
  std::string mGeoPoseStatusTopic;
  std::string mFusedFixTopic;
  std::string mOriginFixTopic;
  std::string mPointcloudFusedTopic;
  std::string mPointcloud3DLandmarksTopic;
  std::string mObjectDetTopic;
  std::string mBodyTrkTopic;
  std::string mOdomPathTopic;
  std::string mPosePathTopic;
  std::string mClickedPtTopic;  // Clicked point
  std::string mRoiMaskTopic;
  // <---- Topics

  // ----> Parameter variables
  // Debug
  bool _debugCommon = false;
  bool _debugDynParams = false;
  bool _debugGrab = false;
  bool _debugSim = false;
  bool _debugVideoDepth = false;
  bool _debugCamCtrl = false;
  bool _debugPointCloud = false;
  bool _debugTf = false;
  bool _debugPosTracking = false;
  bool _debugGnss = false;
  bool _debugSensors = false;
  bool _debugMapping = false;
  bool _debugObjectDet = false;
  bool _debugBodyTrk = false;
  bool _debugAdvanced = false;
  bool _debugRoi = false;
  bool _debugStreaming = false;
  bool _debugNitros = false;
  // If available, force disable NITROS usage for debugging and testing
  // purposes; otherwise, this is always true.
  bool _nitrosDisabled = true;

  // `rosidl::Buffer` backend used to publish the images, depth maps and point
  // clouds: 'cuda' (CUDA zero-copy, if available) or 'cpu'
  std::string mBufferBackend = "cuda";
  // True if the data are retrieved on GPU and published with CUDA-backed
  // `rosidl::Buffer` messages
  bool mCudaBufferActive = false;
#ifdef FOUND_CUDA_BUFFER
  std::unique_ptr<sl_tools::CudaBufferTransport> mCudaBuffer;
#endif

  // Topic Enablers
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
  bool m24bitMode = false;
#endif
  bool mPublishSensImu = true;
  bool mPublishSensImuRaw = false;
  bool mPublishSensMag = false;
  bool mPublishSensBaro = false;
  bool mPublishSensTemp = false;
  bool mPublishSensImuTransf = false;
  bool mPublishImgLeftRight = false;
  bool mPublishImgRaw = false;
  bool mPublishImgGray = false;
  bool mPublishImgRgb = true;
  bool mPublishImgStereo = false;
  bool mPublishImgRoiMask = false;
  bool mPublishOdomPose = true;
  bool mPublishPoseCov = false;
  bool mPublishPath = false;
  bool mPublishDetPlane = false;
  bool mPublishDepthMap = true;
  bool mPublishDepthImage = false;
  bool mPublishDepthInfo = false;
  bool mPublishPointcloud = true;
  bool mPublishConfidence = false;
  bool mPublishDisparity = false;
  bool mPublishStatus = true;
  bool mPublishSvoClock = false;

  // General
  int mCamSerialNumber = 0;
  int mCamId = -1;
  std::vector<int> mCamVirtualSerialNumbers;
  std::vector<int> mCamVirtualCameraIds;
  bool mSimMode = false;     // Expecting simulation data?
  bool mUseSimTime = false;  // Use sim time?
  std::string mSimAddr =
    "127.0.0.1";    // The local address of the machine running the simulator
  int mSimPort = 30000;  // The port to be used to connect to the simulator

  bool mStreamMode = false;     // Expecting local streaming data?
  std::string mStreamAddr = "";  // The local address of the streaming server
  int mStreamPort = 30000;  // The port to be used to connect to a local streaming server

  sl::MODEL mCamUserModel = sl::MODEL::ZED2i;  // Default camera model
  sl::MODEL mCamRealModel;                     // Camera model requested to SDK
  unsigned int mCamFwVersion;                  // Camera FW version
  unsigned int mSensFwVersion;                 // Sensors FW version
  std::string mCameraName = "zed";             // Default camera name
  int mCamGrabFrameRate = 15;
  double mGrabComputeCappingFps = 0.0;
  bool mAsyncImageRetrieval = false;
  int mImageValidityCheck = 1;
  std::string mSvoFilepath = "";
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  std::string mSvoDecryptionKey = "";
  std::string mSvoRecEncryptionKey = "";
#endif
  bool mSvoLoop = false;
  bool mSvoRealtime = false;
  int mSvoFrameStart = 0;
  double mSvoRate = 1.0;
  double mSvoExpectedPeriod = 0.0;
  bool mUseSvoTimestamp = false;
  bool mUsePubTimestamps = false;
  bool mUseSdkMonotonicClock = false;  // true when a monotonic clock is selected
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  // Clock source used for every SDK timestamp. Process-wide setting.
  sl::TIMESTAMP_CLOCK mSdkTimestampClock = sl::TIMESTAMP_CLOCK::SYSTEM_CLOCK;
  // Maximum backward host-clock step followed per sample, in ms, in
  // SYSTEM_CLOCK mode. 4.0 is the ZED SDK default; negative disables clamping.
  double mMaxSysClockStepMs = 4.0;
#endif
  // Time reference used for the frame timestamps of the published data
  sl::TIME_REFERENCE mTsReference = sl::TIME_REFERENCE::IMAGE;
  bool mGrabOnce = false;
  bool mGrabImuOnce = false;
  int mVerbose = 1;
  std::string mVerboseLogFile = "";
  int mGpuId = -1;
  std::string mOpencvCalibFile;
  sl::RESOLUTION mCamResol = sl::RESOLUTION::AUTO;    // Default resolution: AUTOMATIC
  PubRes mPubResolution = PubRes::NATIVE;             // Use native grab resolution by default
  double mCustomDownscaleFactor = 1.0;                // Used to rescale data with user factor
  bool mOpenniDepthMode =
    false;    // 16 bit UC data in mm else 32F in m,
              // for more info -> http://www.ros.org/reps/rep-0118.html
  double mCamMinDepth = 0.01;
  double mCamMaxDepth = 15.0;
  sl::DEPTH_MODE mDepthMode = sl::DEPTH_MODE::NEURAL;
  std::string mDepthModelOverride;  // Optional model file override for depth mode
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
  sl::DEPTH_PRECISION mDepthPrecision = sl::DEPTH_PRECISION::FP16;
  bool mAllowDepthCudaGraph = false;
#endif
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
  sl::DEPTH_COMPUTE_DEVICE mDepthComputeDevice = sl::DEPTH_COMPUTE_DEVICE::AUTO;  // Requested
  sl::DEPTH_COMPUTE_DEVICE mDepthComputeDeviceInUse = sl::DEPTH_COMPUTE_DEVICE::AUTO;  // After open
#endif
  PcRes mPcResolution = PcRes::COMPACT;
  bool mVoxelPointCloud = false;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  sl::VoxelMeasureParameters mVoxelParams;
#endif
  std::atomic<bool> mDepthDisabled = false;  // Indicates if depth calculation is not required (DEPTH_MODE::NONE)
  int mDepthStabilization = 0;

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
  // ----> Motion prior (`pos_tracking.motion_prior.*`)
  bool mMotionPriorEnabled = false;
  std::string mMotionPriorTopic = "/odometry/wheel";
  sl::POSE_AXIS mMotionPriorAxes = sl::POSE_AXIS::TX | sl::POSE_AXIS::TY | sl::POSE_AXIS::RZ;
  double mMotionPriorRejThresh = 3.0;
  double mMotionPriorTransStdPerM = 0.02;  // Fallback when the twist covariance is not set
  double mMotionPriorRotStdPerRad = 0.02;
  bool mMotionPriorHasPrev = false;  // A previous sample starts the next interval
  tf2::Transform mMotionPriorPrevPose;
  rclcpp::Time mMotionPriorPrevStamp;
  bool mMotionPriorTfOk = false;  // Mounting of the source, read once from TF
  sl::Transform mMotionPriorSensorTransf;
  // <---- Motion prior
#endif
  int mCamTimeoutSec = 5;
  int mMaxReconnectTemp = 5;
  // On a fatal error (camera that cannot be opened or that is lost for good),
  // stop the whole process instead of this node only: set by the launch file
  // when the node runs alone in the container it creates
  bool mExitOnFailure = false;
  // A disconnected camera is waited for `mCamTimeoutSec` x `mMaxReconnectTemp`
  // seconds, then the node is shut down
  sl_tools::CameraDisconnection mCamDisconn;
  sl_tools::CameraReboot mCamReboot;  // `~/reboot_camera` service calls
  bool mCameraSelfCalib = true;
  bool mCameraFlip = false;


  bool mSensCameraSync = false;
  double mSensPubRate = 200.;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
  // Requested IMU configuration (ZED X family)
  sl::IMU_SAMPLING_RATE mImuSamplingRate = sl::IMU_SAMPLING_RATE::DEFAULT;
  sl::ACCELEROMETER_RANGE mImuAccelRange = sl::ACCELEROMETER_RANGE::DEFAULT;
  sl::GYROSCOPE_RANGE mImuGyroRange = sl::GYROSCOPE_RANGE::DEFAULT;
#endif
  double mImuOdr = 0.0;          // Hardware IMU output data rate [Hz] (0 = unknown)
  double mImuDecimAccum = 0.0;   // Fractional accumulator for IMU rate decimation

  std::vector<std::vector<float>> mRoyPolyParam;  // Manual ROI polygon
  bool mAutoRoiEnabled = false;
  bool mManualRoiEnabled = false;
  // Manual ROI in use, applied again when the camera is reopened after a reboot
  sl::Mat mManualRoiMask;
  std::unordered_set<sl::MODULE> mManualRoiModules;
  float mRoiDepthFarThresh = 2.5f;
  float mRoiImgHeightRationCutOff = 0.5f;
  std::unordered_set<sl::MODULE> mRoiModules;

  bool mPosTrackingEnabled = false;
  bool mPublishTF = false;
  bool mPublishMapTF = false;
  bool mPublishImuTF = false;
  bool mPoseSmoothing = false;
  bool mAreaMemory = true;
  std::string mAreaMemoryFilePath = "";
  bool mLocalizationOnly = false;
  sl::POSITIONAL_TRACKING_MODE mPosTrkMode =
    sl::POSITIONAL_TRACKING_MODE::GEN_1;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
  sl::COMPUTE_PREFERENCE mPosTrkComputePref = sl::COMPUTE_PREFERENCE::AUTO;
#endif
  bool mSaveAreaMemoryOnClosing = true;
  bool mImuFusion = true;
  bool mFloorAlignment = false;
  bool mTwoDMode = false;
  float mFixedZValue = 0.0;
  std::vector<double> mInitialBasePose = std::vector<double>(6, 0.0);
  bool mResetOdomWhenLoopClosure = true;
  bool mResetPoseWithSvoLoop = true;
  bool mPublish3DLandmarks = false;
  uint8_t mPublishLandmarkSkipFrame = 15;
  double mPathPubRate = 2.0;
  double mTfOffset = 0.0;
  float mPosTrackDepthMinRange = 0.0f;
  bool mSetAsStatic = false;
  bool mSetGravityAsOrigin = false;
  int mPathMaxCount = -1;

  bool mGnssFusionEnabled = false;
  std::string mGnssTopic = "/gps/fix";
  bool mGnssEnableReinitialization = true;
  bool mGnssEnableRollingCalibration = true;
  bool mGnssEnableTranslationUncertaintyTarget = false;
  double mGnssVioReinitThreshold = 5.0;
  double mGnssTargetTranslationUncertainty = 0.1;
  double mGnssTargetYawUncertainty = 0.1;
  double mGnssHcovMul = 1.0;
  double mGnssVcovMul = 1.0;
  bool mGnssZeroAltitude = false;
  bool mPublishUtmTf = true;
  bool mUtmAsParent = true;

  bool mMappingEnabled = false;
  float mMappingRes = 0.05f;
  float mMappingRangeMax = 10.0f;

  bool mObjDetEnabled = false;
  bool mObjDetTracking = true;
  double mObjDetPredTimeout = 0.5;
  bool mObjDetReducedPrecision = false;
  double mObjDetMaxRange = 15.0;
  std::vector<sl::OBJECT_CLASS> mObjDetFilter;
  std::map<sl::OBJECT_CLASS, float> mObjDetClassConfMap;
  bool mObjDetPeopleEnable = true;
  double mObjDetPeopleConf = 50.0;
  bool mObjDetVehiclesEnable = true;
  double mObjDetVehiclesConf = 50.0;
  bool mObjDetBagsEnable = true;
  double mObjDetBagsConf = 50.0;
  bool mObjDetAnimalsEnable = true;
  double mObjDetAnimalsConf = 50.0;
  bool mObjDetElectronicsEnable = true;
  double mObjDetElectronicsConf = 50.0;
  bool mObjDetFruitsEnable = true;
  double mObjDetFruitsConf = 50.0;
  bool mObjDetSportEnable = true;
  double mObjDetSportConf = 50.0;
  bool mObjDetRtParamsDirty = true;  // Force initial setRuntimeParameters call
  sl::OBJECT_DETECTION_MODEL mObjDetModel =
    sl::OBJECT_DETECTION_MODEL::MULTI_CLASS_BOX_FAST;
  sl::OBJECT_FILTERING_MODE mObjFilterMode = sl::OBJECT_FILTERING_MODE::NMS3D;
  std::string mYoloOnnxPath = "";
  int mYoloOnnxSize = 512;
  int mCustomClassCount = 1;
  std::unordered_map<int, sl::CustomObjectDetectionProperties> mCustomOdProperties;
  std::unordered_map<int, std::string> mCustomLabels;
  std::unordered_map<std::string, int> mCustomClassIdMap;

  bool mBodyTrkEnabled = false;
  sl::BODY_TRACKING_MODEL mBodyTrkModel =
    sl::BODY_TRACKING_MODEL::HUMAN_BODY_FAST;
  sl::BODY_FORMAT mBodyTrkFmt = sl::BODY_FORMAT::BODY_34;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
  sl::BODY_TRACKING_MODEL_GEN mBodyTrkModelGen =
    sl::BODY_TRACKING_MODEL_GEN::GEN_2;
#endif
  bool mBodyTrkReducedPrecision = false;
  double mBodyTrkMaxRange = 15.0f;
  sl::BODY_KEYPOINTS_SELECTION mBodyTrkKpSelection =
    sl::BODY_KEYPOINTS_SELECTION::FULL;
  bool mBodyTrkFitting = true;
  bool mBodyTrkEnableTracking = true;
  double mBodyTrkPredTimeout = 0.5;
  double mBodyTrkConfThresh = 50.0;
  int mBodyTrkMinKp = 10;
  bool mBodyTrkRtParamsDirty = true;  // Force initial setRuntimeParameters call

  double mPdMaxDistanceThreshold = 0.15;
  double mPdNormalSimilarityThreshold = 15.0;

  bool mChangeThreadSched = false;
  std::string mThreadSchedPolicy;
  int mThreadPrioGrab = 50;
  int mThreadPrioSens = 70;
  int mThreadPrioPointCloud = 60;

  std::atomic<bool> mStreamingServerRequired;
  sl::STREAMING_CODEC mStreamingServerCodec = sl::STREAMING_CODEC::H264;
  int mStreamingServerPort = 30000;
  int mStreamingServerBitrate = 12500;
  int mStreamingServerGopSize = -1;
  bool mStreamingServerAdaptiveBitrate = false;
  int mStreamingServerChunckSize = 16084;
  int mStreamingServerTargetFramerate = 0;
  // <---- Parameter variables

  // ----> Dynamic params
  OnSetParametersCallbackHandle::SharedPtr mParamChangeCallbackHandle;

  double mVdPubRate = 15.0;
  // `general.pub_frame_rate` <= 0 means "publish at the grab rate": the real
  // grab rate is known only after the input is open, so the request is stored
  // here and re-applied in `processCameraInformation()`.
  bool mVdPubRateAuto = false;
  // `general.sync_pub_to_timestamp`: decimate publishing on the image
  // timestamp instead of the free-running throttles (SDK grab compute cap and
  // publish-thread sleeps), so multiple GMSL-synced cameras select the same
  // grabbed frame and publish in phase. mLastPubBucket is the last emitted
  // floor(ts / pub_period) bucket (shared by video/depth and point cloud).
  bool mSyncPubToTs = false;
  int64_t mLastPubBucket = -1;
  int64_t mLastGrabTsNs = 0;          // previous grab timestamp (predictive depth gating)
  bool mForceDepthNextFrame = false;  // force depth after startup / a deferred window
  int mCamBrightness = 4;
  int mCamContrast = 4;
  int mCamHue = 0;
  int mCamSaturation = 4;
  int mCamSharpness = 4;
  int mCamGamma = 8;
  bool mCamAutoExpGain = true;
  int mCamGain = 80;
  int mCamExposure = 80;
  bool mCamAutoWB = true;
  int mCamWBTemp = 42;
  int mDepthConf = 95;
  int mDepthTextConf = 100;
  double mPcPubRate = 10.0;
  double mFusedPcPubRate = 1.0;
  bool mRemoveSatAreas = true;

  int mGmslExpTime = 16000;
  int mGmslAutoExpTimeRangeMin = -1;  // -1: the camera limit
  int mGmslAutoExpTimeRangeMax = -1;
  // Exposure time range of the camera in its video mode (us), -1 if not known
  // (SVO, stream, simulation, USB camera)
  int mCamExpTimeLimitMin = -1;
  int mCamExpTimeLimitMax = -1;
  int mGmslExposureComp = 50;
  int mGmslAnalogGain = 1255;
  int mGmslAnalogGainRangeMin = 1000;
  int mGmslAnalogGainRangeMax = 16000;
  int mGmslDigitalGain = 1;
  int mGmslAutoDigitalGainRangeMin = 1;
  int mGmslAutoDigitalGainRangeMax = 256;
  int mGmslDenoising = 50;
  int mGmslAEAntibanding = 1;  // 0=OFF, 1=AUTO, 2=50Hz, 3=60Hz
  // Read-only, populated from SDK getCameraSettings by the grab thread and read
  // by the diagnostic updater thread
  std::atomic<int> mSceneIlluminance{-1};
  // Camera health status, populated from the SDK by the grab thread and read by
  // the diagnostic updater thread. All false when the health checks are disabled
  // with 'general.enable_image_validity_check'.
  std::atomic<bool> mHealthLowImageQuality{false};
  std::atomic<bool> mHealthLowLighting{false};
  std::atomic<bool> mHealthLowDepthReliability{false};
  std::atomic<bool> mHealthLowMotionSensReliability{false};
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
  std::atomic<bool> mHealthDuplicatedImage{false};
#endif
  // <---- Dynamic params

  // ----> QoS
  // https://github.com/ros2/ros2/wiki/About-Quality-of-Service-Settings
  rclcpp::QoS mQos;
  rclcpp::PublisherOptions mPubOpt;
  rclcpp::SubscriptionOptions mSubOpt;
  // <---- QoS

  // ----> Frame IDs
  bool mStaticTfPublished = false;
  bool mStaticImuTfPublished = false;
  // The constant transforms are published once on `/tf_static`. Only ROS 2
  // Foxy with intra-process communication cannot: they go on `/tf` with each sample
  bool mStaticTfAvailable = true;

  std::string mBaseFrameId = "";
  std::string mCenterFrameId = "";

  std::string mRightCamFrameId = "";
  std::string mRightCamOptFrameId = "";
  std::string mLeftCamFrameId = "";
  std::string mLeftCamOptFrameId = "";

  std::string mImuFrameId = "";
  std::string mBaroFrameId = "";
  std::string mMagFrameId = "";
  std::string mTempLeftFrameId = "";
  std::string mTempRightFrameId = "";

  std::string mDepthFrameId = "";
  std::string mDepthOptFrameId = "";

  std::string mPointCloudFrameId = "";

  std::string mUtmFrameId = "utm";
  std::string mMapFrameId = "map";
  std::string mOdomFrameId = "odom";
  std::string mGnssFrameId = "";
  std::string mGnssOriginFrameId = "gnss_ref_pose";
  // <---- Frame IDs

  // ----> Stereolabs Mat Info
  int mCamWidth;   // Camera frame width
  int mCamHeight;  // Camera frame height
  sl::Resolution mMatResol;
  sl::Resolution mPcResol;
  // <---- Stereolabs Mat Info

  // Camera IMU transform
  sl::Transform mSlCamImuTransf;

  // ----> initialization Transform listener
  std::unique_ptr<tf2_ros::Buffer> mTfBuffer;
  std::unique_ptr<tf2_ros::TransformListener> mTfListener;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> mStaticTfBroadcaster;
  std::unique_ptr<tf2_ros::TransformBroadcaster> mTfBroadcaster;
  // <---- initialization Transform listener

  // ----> TF Transforms
  tf2::Transform
    mMap2OdomTransf;    // Coordinates of the odometry frame in map frame
  tf2::Transform mOdom2BaseTransf;  // Coordinates of the base in odometry frame
  tf2::Transform mMap2BaseTransf;   // Coordinates of the base in map frame
  // Last valid poses before a camera reboot: the positional tracking restarts from them
  bool mRebootPoseRestore = false;
  tf2::Transform mRebootOdom2BaseTransf;
  tf2::Transform mRebootMap2BaseTransf;
  tf2::Transform
    mSensor2BaseTransf;    // Coordinates of the base frame in sensor frame
  tf2::Vector3 linear_base; // Linear twist in the camera base link frame
  tf2::Vector3 angular_base; // Angular twist in the camera base link frame
  tf2::Transform
    mSensor2CameraTransf;    // Coordinates of the camera frame in sensor frame
  tf2::Transform
    mCamera2BaseTransf;    // Coordinates of the base frame in camera frame
  tf2::Transform mMap2UtmTransf;  // Coordinates of the UTM frame in map frame
  tf2::Transform
    mGnss2BaseTransf;    // Coordinates of the base in GNSS sensor frame
  // <---- TF Transforms

  // ----> TF Transforms Flags
  bool mSensor2BaseTransfValid = false;
  bool mSensor2BaseTransfFirstErr = true;
  bool mSensor2CameraTransfValid = false;
  bool mSensor2CameraTransfFirstErr = true;
  bool mCamera2BaseTransfValid = false;
  bool mCamera2BaseFirstErr = true;
  // The wait for the static transforms expired once: do not wait again
  bool mStaticTfWaitExpired = false;
  // Frame the pose, the odometry and the TF are referred to: the base frame,
  // or the camera center (the left camera frame until that one is known) while
  // the static transform to the base frame is missing
  enum class PoseFrame {BASE, CENTER, SENSOR};
  PoseFrame mPoseFrame = PoseFrame::BASE;
  tf2::Transform mSensor2PoseTransf = tf2::Transform::getIdentity();
  std::chrono::steady_clock::time_point mLastStaticTfCheck;
  bool mGnss2BaseTransfValid = false;
  bool mGnss2BaseTransfFirstErr = true;
  bool mMap2UtmTransfValid = false;


  // <---- TF Transforms Flags

  // ----> Messages (ONLY THOSE NOT CHANGING WHILE NODE RUNS)
  // Camera infos
  camInfoMsgPtr mLeftCamInfoMsg;
  camInfoMsgPtr mRightCamInfoMsg;
  camInfoMsgPtr mLeftCamInfoRawMsg;
  camInfoMsgPtr mRightCamInfoRawMsg;
  // <---- Messages

  // ----> Publishers
  clockPub mPubClock;

  // Image publishers with camera info
  image_transport::Publisher mPubRgb;
  image_transport::Publisher mPubRawRgb;
  image_transport::Publisher mPubLeft;
  image_transport::Publisher mPubRawLeft;
  image_transport::Publisher mPubRight;
  image_transport::Publisher mPubRawRight;
  image_transport::Publisher mPubRgbGray;
  image_transport::Publisher mPubRawRgbGray;
  image_transport::Publisher mPubLeftGray;
  image_transport::Publisher mPubRawLeftGray;
  image_transport::Publisher mPubRightGray;
  image_transport::Publisher mPubRawRightGray;
  image_transport::Publisher mPubRoiMask;
  image_transport::Publisher mPubDepth;
  image_transport::Publisher mPubDepthImage;
  image_transport::Publisher mPubConfMap;

  // IPC-aware image publishers (zero-copy capable via TypeAdapter)
  // Intra-process subscribers receive StampedSlMat directly (no serialization),
  // inter-process subscribers get auto-converted sensor_msgs::msg::Image
  adaptedImagePub mPubIpcRgb;
  adaptedImagePub mPubIpcRawRgb;
  adaptedImagePub mPubIpcLeft;
  adaptedImagePub mPubIpcRawLeft;
  adaptedImagePub mPubIpcRight;
  adaptedImagePub mPubIpcRawRight;
  adaptedImagePub mPubIpcRgbGray;
  adaptedImagePub mPubIpcRawRgbGray;
  adaptedImagePub mPubIpcLeftGray;
  adaptedImagePub mPubIpcRawLeftGray;
  adaptedImagePub mPubIpcRightGray;
  adaptedImagePub mPubIpcRawRightGray;
  adaptedImagePub mPubIpcRoiMask;
  adaptedImagePub mPubIpcDepth;
  adaptedImagePub mPubIpcDepthImage;
  adaptedImagePub mPubIpcConfMap;
  adaptedImagePub mPubIpcStereo;
  adaptedImagePub mPubIpcRawStereo;

#ifdef FOUND_ISAAC_ROS_NITROS
  // Nitros image publishers with camera info
  nitrosImgPub mNitrosPubRgb;
  nitrosImgPub mNitrosPubRawRgb;
  nitrosImgPub mNitrosPubLeft;
  nitrosImgPub mNitrosPubRawLeft;
  nitrosImgPub mNitrosPubRight;
  nitrosImgPub mNitrosPubRawRight;
  nitrosImgPub mNitrosPubRgbGray;
  nitrosImgPub mNitrosPubRawRgbGray;
  nitrosImgPub mNitrosPubLeftGray;
  nitrosImgPub mNitrosPubRawLeftGray;
  nitrosImgPub mNitrosPubRightGray;
  nitrosImgPub mNitrosPubRawRightGray;
  nitrosImgPub mNitrosPubRoiMask;
  nitrosImgPub mNitrosPubDepth;
  nitrosImgPub mNitrosPubDepthImage;
  nitrosImgPub mNitrosPubConfMap;
  nitrosImgPub mNitrosPubDispImg;
#endif

  // Image publishers without camera info (no NITROS)
  image_transport::Publisher mPubStereo;
  image_transport::Publisher mPubRawStereo;

  // Camera Info publishers
  camInfoPub mPubRgbCamInfo;
  camInfoPub mPubRawRgbCamInfo;
  camInfoPub mPubLeftCamInfo;
  camInfoPub mPubRawLeftCamInfo;
  camInfoPub mPubRightCamInfo;
  camInfoPub mPubRawRightCamInfo;
  camInfoPub mPubRgbGrayCamInfo;
  camInfoPub mPubRawRgbGrayCamInfo;
  camInfoPub mPubLeftGrayCamInfo;
  camInfoPub mPubRawLeftGrayCamInfo;
  camInfoPub mPubRightGrayCamInfo;
  camInfoPub mPubRawRightGrayCamInfo;
  camInfoPub mPubRoiMaskCamInfo;
  camInfoPub mPubDepthCamInfo;
  camInfoPub mPubDepthImageCamInfo;
  camInfoPub mPubConfMapCamInfo;
  camInfoPub mPubDispImgCamInfo;
  camInfoPub mPubRgbCamInfoTrans;
  camInfoPub mPubRawRgbCamInfoTrans;
  camInfoPub mPubLeftCamInfoTrans;
  camInfoPub mPubRawLeftCamInfoTrans;
  camInfoPub mPubRightCamInfoTrans;
  camInfoPub mPubRawRightCamInfoTrans;
  camInfoPub mPubRgbGrayCamInfoTrans;
  camInfoPub mPubRawRgbGrayCamInfoTrans;
  camInfoPub mPubLeftGrayCamInfoTrans;
  camInfoPub mPubRawLeftGrayCamInfoTrans;
  camInfoPub mPubRightGrayCamInfoTrans;
  camInfoPub mPubRawRightGrayCamInfoTrans;
  camInfoPub mPubRoiMaskCamInfoTrans;
  camInfoPub mPubDepthCamInfoTrans;
  camInfoPub mPubDepthImageCamInfoTrans;
  camInfoPub mPubConfMapCamInfoTrans;
  camInfoPub mPubDispImgCamInfoTrans;

#ifdef FOUND_POINT_CLOUD_TRANSPORT
  point_cloud_transport::Publisher mPubCloud;
  point_cloud_transport::Publisher mPubFusedCloud;
  point_cloud_transport::Publisher mPub3DLandmarks;
#else
  pointcloudPub mPubCloud;
  pointcloudPub mPubFusedCloud;
  pointcloudPub mPub3DLandmarks;
#endif

  svoStatusPub mPubSvoStatus;
  healthStatusPub mPubHealthStatus;
  heartbeatStatusPub mPubHeartbeatStatus;

  disparityPub mPubDisparity; // Obsolete
  disparityPub mPubDispMap; // Disparity Map
  image_transport::Publisher mPubDispImg; // Disparity Image
  adaptedImagePub mPubIpcDispImg; // Disparity Image for IPC


  posePub mPubPose;
  poseStatusPub mPubPoseStatus;
  poseCovPub mPubPoseCov;
  odomPub mPubOdom;
  odomPub mPubGnssPose;
  int mFrameSkipCountLandmarks = 0;
  gnssFusionStatusPub mPubGnssPoseStatus;
  pathPub mPubOdomPath;
  pathPub mPubPosePath;
  imuPub mPubImu;
  imuPub mPubImuRaw;
  tempPub mPubImuTemp;
  magPub mPubImuMag;
  pressPub mPubPressure;
  tempPub mPubTempL;
  tempPub mPubTempR;
  transfPub mPubCamImuTransf;
  objPub mPubObjDet;
  objPub mPubBodyTrk;
  depthInfoPub mPubDepthInfo;
  planePub mPubPlane;
  markerPub mPubMarker;

  geoPosePub mPubGeoPose;
  gnssFusionStatusPub mPubGeoPoseStatus;
  gnssFixPub mPubFusedFix;
  gnssFixPub mPubOriginFix;
  // <---- Publishers

  // <---- Publisher variables
  sl::Timestamp mSdkGrabTS = 0;
  size_t mRgbSubCount = 0;
  size_t mRgbRawSubCount = 0;
  size_t mRgbGraySubCount = 0;
  size_t mRgbGrayRawSubCount = 0;
  size_t mLeftSubCount = 0;
  size_t mLeftRawSubCount = 0;
  size_t mLeftGraySubCount = 0;
  size_t mLeftGrayRawSubCount = 0;
  size_t mRightSubCount = 0;
  size_t mRightRawSubCount = 0;
  size_t mRightGraySubCount = 0;
  size_t mRightGrayRawSubCount = 0;
  size_t mStereoSubCount = 0;
  size_t mStereoRawSubCount = 0;
  size_t mDepthSubCount = 0;
  size_t mDepthImageSubCount = 0;
  size_t mConfMapSubCount = 0;
  size_t mDisparitySubCount = 0; // Obsolete
  size_t mDispMapSubCount = 0;
  size_t mDispImgSubCount = 0;
  size_t mDepthInfoSubCount = 0;
  size_t mPcSubCount = 0;
  // Subscriber counts of the frame being retrieved and published, copied under
  // `mVdMutex` before the retrieve. The grab thread refreshes the counts above
  // while the previous frame is published: using them could publish data that
  // was not retrieved for this frame (empty or old data with a new timestamp).
  struct VideoDepthSubCounts
  {
    size_t rgb = 0;
    size_t rgbRaw = 0;
    size_t rgbGray = 0;
    size_t rgbGrayRaw = 0;
    size_t left = 0;
    size_t leftRaw = 0;
    size_t leftGray = 0;
    size_t leftGrayRaw = 0;
    size_t right = 0;
    size_t rightRaw = 0;
    size_t rightGray = 0;
    size_t rightGrayRaw = 0;
    size_t stereo = 0;
    size_t stereoRaw = 0;
    size_t depth = 0;
    size_t depthImage = 0;
    size_t confMap = 0;
    size_t disparity = 0;
    size_t dispMap = 0;
    size_t dispImg = 0;
    size_t depthInfo = 0;
  };
  VideoDepthSubCounts mVdFrameSubs;
  // True if the last grab computed the depth. The depth is enabled before the
  // grab from the subscriber counts of that time: a node that subscribes
  // during the grab must not receive the depth of an older frame.
  bool mGrabDepthComputed = false;
  std::chrono::steady_clock::time_point mLastVideoDepthSubCountQuery;
  bool mVideoDepthSubCountInit = false;
  size_t mPosTrackingSubCount = 0;
  std::chrono::steady_clock::time_point mLastPosTrackingSubCountQuery;
  bool mPosTrackingSubCountInit = false;

  sl::Mat mMatLeft, mMatLeftRaw;
  sl::Mat mMatRight, mMatRightRaw;
  sl::Mat mMatLeftGray, mMatLeftRawGray;
  sl::Mat mMatRightGray, mMatRightRawGray;
  sl::Mat mMatDepth, mMatDepthImage, mMatDispMap, mMatDispImg, mMatConf;

  float mMinDepth = 0.0f;
  float mMaxDepth = 0.0f;
  // <---- Publisher variables

  // ----> Point cloud variables
  sl::Mat mMatCloud;
  sl::FusedPointCloud mFusedPC;
  sensor_msgs::msg::PointCloud2 mPcMsg;  // Reused across frames to avoid per-frame allocation
  // <---- Point cloud variables

  // ----> Subscribers
  clickedPtSub mClickedPtSub;
  gnssFixSub mGnssFixSub;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr mMotionPriorSub;
  markerPub mPubMotionPriorLinks;
  int mFrameSkipCountMpLinks = 0;
#endif
  clockSub mClockSub;
  // <---- Subscribers

  // ----> Threads and Timers
  sl::ERROR_CODE mGrabStatus;
  sl::ERROR_CODE mConnStatus;
  sl::FUSION_ERROR_CODE mFusionStatus = sl::FUSION_ERROR_CODE::MODULE_NOT_ENABLED;
  std::thread mGrabThread;        // Main grab thread
  std::thread mVdThread;          // Video and Depth data processing thread
  std::thread mPcThread;          // Point Cloud publish thread
  std::thread mSensThread;        // Sensors data publish thread
  std::atomic<bool> mThreadStop;
  std::atomic<bool> mNodeDeinitialized;
#ifndef FOUND_FOXY
  rclcpp::PreShutdownCallbackHandle mPreShutdownHandle;  // Removed in the destructor
#endif
  rclcpp::TimerBase::SharedPtr mInitTimer;
  // ----> Fatal error: the node stops, the process keeps running
  std::mutex mFatalErrMutex;
  std::atomic<bool> mFatalError{false};
  std::atomic<bool> mFatalErrorHandled{false};
  std::string mFatalErrReason;
  rclcpp::TimerBase::SharedPtr mFatalErrTimer;  // Stops the node from its executor
  // <---- Fatal error
  rclcpp::TimerBase::SharedPtr mPathTimer;
  rclcpp::TimerBase::SharedPtr mFusedPcTimer;
  rclcpp::TimerBase::SharedPtr
    mTempPubTimer;    // Timer to retrieve and publish CMOS temperatures
  rclcpp::TimerBase::SharedPtr mGnssPubCheckTimer;
  rclcpp::TimerBase::SharedPtr mHeartbeatTimer;
  // <---- Threads and Timers

  // ----> Thread Sync
  std::mutex mGrabMutex;
  std::mutex mRecMutex;
  std::mutex mDynParMutex;
  std::mutex mMappingMutex;
  std::mutex mFusedPcMutex;  // Fused point cloud extraction against Spatial Mapping stop
  std::mutex mObjDetMutex;
  std::mutex mBodyTrkMutex;
  std::mutex mPcMutex;
  std::mutex mCloseCameraMutex;
  std::mutex mRebootMutex;  // Camera reboot against node shutdown
  std::mutex mCamUseMutex;  // Executor callbacks using the camera against node shutdown
  std::mutex mPtMutex;
  // Held during a positional tracking restart: the callbacks that feed the
  // tracking or the fusion skip or wait for it
  std::mutex mPtRestartMutex;
  std::mutex mPathMutex;  // mOdomPath, mPosePath and the poses below
  // Poses added to the paths by the path timer: copied by the grab thread after each positional
  // tracking update, the tracking writing them under mPtMutex
  tf2::Transform mPathOdom2BaseTransf;
  tf2::Transform mPathMap2BaseTransf;
  tf2::Transform mPathMap2UtmTransf;
  rclcpp::Time mPathPoseStamp;
  bool mPathPosesValid = false;  // false until the first update after the paths are cleared
  std::condition_variable mPcDataReadyCondVar;
  std::atomic_bool mPcDataReady;
  std::mutex mVdMutex;
  std::condition_variable mVdDataReadyCondVar;
  std::atomic_bool mVdDataReady;
  // <---- Thread Sync

  // ----> Status Flags
  bool mDebugMode = false;  // Debug mode active?
  bool mSvoMode = false;
  std::atomic<bool> mSvoPause{false};
  int mSvoFrameId = 0;
  int mSvoFrameCount = 0;
  bool mPosTrackingStarted = false;
  int mPosTrkStartErrCount = 0;  // Consecutive positional tracking start failures
  std::atomic_bool mPoseLocked = false;
  std::atomic<uint64_t> mPoseLockCount{0};
  bool mVdPublishing = false;  // Indicates if video and depth data are
                               // subscribed and then published
  bool mPcPublishing =
    false;    // Indicates if point cloud data are subscribed and then published
  bool mTriggerAutoExpGain = true;  // Triggered on start
  bool mTriggerAutoWB = true;       // Triggered on start
  // The automatic mode was switched off by a manual value: its parameter must be updated
  std::atomic<bool> mAutoExpGainParamStale{false};
  std::atomic<bool> mAutoWBParamStale{false};
  // An automatic exposure range limit was set to -1: its parameter must show the camera limit
  std::atomic<bool> mAutoExpRangeParamStale{false};
  bool mCamSettingsDirty = true;    // Force initial apply on start
  bool mVideoSettingsApplyOk = true;  // Set false when a video setting could
                                      // not be applied, so that the apply is
                                      // retried instead of being lost
  int mVideoSettingsRetryCount = 0;   // Bounded retries of a failing apply
  static const int mVideoSettingsMaxRetries = 20;  // ~ first seconds of stream
  std::unordered_set<sl::VIDEO_SETTINGS> mVideoSettingsRejected;  // Reported once per apply cycle
  bool mRecording = false;
  int mSvoRecErrCount = 0;  // Consecutive SVO frame recording errors
  sl::RecordingStatus mRecStatus = sl::RecordingStatus();
  bool mPosTrackingReady = false;

  sl::FusedPositionalTrackingStatus mFusedPosTrackingStatus;
  sl::PositionalTrackingStatus mPosTrackingStatus;
  sl::POSITIONAL_TRACKING_STATE mPosTrackingState =
    sl::POSITIONAL_TRACKING_STATE::OFF;

  sl::REGION_OF_INTEREST_AUTO_DETECTION_STATE mAutoRoiStatus =
    sl::REGION_OF_INTEREST_AUTO_DETECTION_STATE::NOT_ENABLED;

  bool mAreaFileExists = false;
  std::atomic<bool> mResetOdomFromSrv{false};
  std::atomic<bool> mSpatialMappingRunning{false};
  std::atomic<bool> mObjDetRunning{false};
  std::atomic<bool> mBodyTrkRunning{false};
  bool mRgbSubscribed = false;
  bool mGnssMsgReceived = false;  // Indicates if a NavSatFix topic has been
                                  // received, also with invalid position fix
  bool mGnssFixValid = false;     // Used to keep track of signal loss
  bool mGnssFixNew = false;       // Used to keep track of signal loss
  std::string mGnssServiceStr = "";
  uint16_t mGnssService;
  std::atomic<bool> mClockAvailable;  // Indicates if the "/clock" topic is
  // published when `use_sim_time` is true

  std::atomic<bool> mStreamingServerRunning;

  bool mUsingCustomOd = false;
  uint64_t mHeartbeatCount = 0;
  // <---- Status Flags

  // ----> Positional Tracking
  sl::Pose mLastZedPose;
  // Confidence of the last pose [0,100], cached by the grab thread and read by
  // the diagnostic updater thread. -1 while no pose has been retrieved yet.
  std::atomic<int> mPoseConfidence{-1};
  sl::Transform mInitialPoseSl;
  std::vector<geometry_msgs::msg::PoseStamped> mOdomPath;
  std::vector<geometry_msgs::msg::PoseStamped> mPosePath;
  sl::GeoPose mLastGeoPose;
  sl::ECEF mLastEcefPose;
  sl::UTM mLastUtmPose;
  sl::LatLng mLastLatLongPose;
  double mLastHeading;
  tf2::Quaternion mLastHeadingQuat;
  sl::LatLng mInitLatLongPose;
  bool mGnssInitGood = false;
  // Last GNSS fusion status logged, to log it on change only
  sl::GNSS_FUSION_STATUS mGnssStatusLogged = sl::GNSS_FUSION_STATUS::LAST;
  sl::float3 mGnssAntennaPose;
  // <---- Positional Tracking

  // ----> Diagnostic
  sl_tools::StopWatch mUptimer;
  bool mUsingIPC = false;
  float mTempImu = NOT_VALID_TEMP;
  float mTempLeft = NOT_VALID_TEMP;
  float mTempRight = NOT_VALID_TEMP;
  std::unique_ptr<sl_tools::WinAvg> mElabPeriodMean_sec;
  std::unique_ptr<sl_tools::WinAvg> mGrabPeriodMean_sec;
  std::unique_ptr<sl_tools::WinAvg> mVideoDepthPeriodMean_sec;
  std::unique_ptr<sl_tools::WinAvg> mVideoDepthElabMean_sec;
  std::unique_ptr<sl_tools::WinAvg> mPcPeriodMean_sec;
  std::unique_ptr<sl_tools::WinAvg> mPcProcMean_sec;
  std::unique_ptr<sl_tools::WinAvg> mImuPeriodMean_sec;
  std::unique_ptr<sl_tools::WinAvg> mBaroPeriodMean_sec;
  std::unique_ptr<sl_tools::WinAvg> mMagPeriodMean_sec;
  std::unique_ptr<sl_tools::WinAvg> mObjDetPeriodMean_sec;
  std::unique_ptr<sl_tools::WinAvg> mObjDetElabMean_sec;
  std::unique_ptr<sl_tools::WinAvg> mBodyTrkPeriodMean_sec;
  std::unique_ptr<sl_tools::WinAvg> mBodyTrkElabMean_sec;
  std::unique_ptr<sl_tools::WinAvg> mPubFusedCloudPeriodMean_sec;
  std::unique_ptr<sl_tools::WinAvg> mPubOdomTF_sec;
  std::unique_ptr<sl_tools::WinAvg> mPubPoseTF_sec;
  std::unique_ptr<sl_tools::WinAvg> mPubImuTF_sec;
  std::unique_ptr<sl_tools::WinAvg> mGnssFix_sec;
  bool mImuPublishing = false;
  bool mMagPublishing = false;
  bool mBaroPublishing = false;
  bool mObjDetSubscribed = false;
  bool mBodyTrkSubscribed = false;

  diagnostic_updater::Updater mDiagUpdater;  // Diagnostic Updater

  sl_tools::StopWatch mImuTfFreqTimer;
  sl_tools::StopWatch mGrabFreqTimer;
  sl_tools::StopWatch mImuFreqTimer;
  sl_tools::StopWatch mBaroFreqTimer;
  sl_tools::StopWatch mMagFreqTimer;
  sl_tools::StopWatch mOdomFreqTimer;
  sl_tools::StopWatch mPoseFreqTimer;
  sl_tools::StopWatch mPcPubFreqTimer;
  sl_tools::StopWatch mVdPubFreqTimer;
  // Last camera infos published by the grab thread without video/depth subscribers
  std::chrono::steady_clock::time_point mCamInfoLastPub;
  sl_tools::StopWatch mOdFreqTimer;
  sl_tools::StopWatch mBtFreqTimer;
  sl_tools::StopWatch mPcFreqTimer;
  sl_tools::StopWatch mGnssFixFreqTimer;

  int mSysOverloadCount = 0;
  // <---- Diagnostic

  // ----> Timestamps
  sl::Timestamp mLastTs_grab = 0;  // Used to calculate stable publish frequency
  rclcpp::Time mFrameTimestamp;
  rclcpp::Time mGnssTimestamp;
  rclcpp::Time mLastTs_imu;       // Timestamp of the last PUBLISHED IMU sample
  rclcpp::Time mLastSeenTs_imu;   // Timestamp of the last IMU sample READ from the SDK
  double mImuSamplePeriod = 0.0;  // Measured interval between IMU samples [sec] (0 = not yet known)

  // Sensors subscriber counts, refreshed every SENS_SUB_COUNT_REFRESH_SEC
  // instead of on every poll of the (multi-kHz) sensors thread
  size_t mImuSubCountCache = 0;
  size_t mImuRawSubCountCache = 0;
  size_t mImuMagSubCountCache = 0;
  size_t mPressSubCountCache = 0;
  std::chrono::steady_clock::time_point mSensSubCountLastCheck;
  bool mSensSubCountInit = false;
  std::atomic<bool> mSensDataUnavailable{false};  // The input has no sensors data to publish
  bool mSensDataReceived = false;  // At least one sensors sample was read from the input
  rclcpp::Time mLastTs_baro;
  rclcpp::Time mLastTs_mag;
  rclcpp::Time mLastTs_odom;
  rclcpp::Time mLastTs_pose;
  rclcpp::Time mLastTs_pc;
  rclcpp::Time mPrevTs_pc;
  uint64_t mLastTs_gnss_nsec = 0;
  rclcpp::Time mLastClock;
  // <---- Timestamps

  // ----> SVO Recording parameters
  unsigned int mSvoRecBitrate = 0;
  sl::SVO_COMPRESSION_MODE mSvoRecCompression = sl::SVO_COMPRESSION_MODE::H265;
  unsigned int mSvoRecFramerate = 0;
  bool mSvoRecTranscode = false;
  std::string mSvoRecFilename;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  sl::SVO_ENCODING_PRESET mSvoRecEncodingPreset = sl::SVO_ENCODING_PRESET::DEFAULT;
#endif
  // <---- SVO Recording parameters

  // ----> Services
  enableDepthPtr mEnableDepthSrv;
  resetOdomSrvPtr mResetOdomSrv;
  resetPosTrkSrvPtr mResetPosTrkSrv;
  setPoseSrvPtr mSetPoseSrv;
  saveAreaMemorySrvPtr mSaveAreaMemorySrv;
  enableObjDetPtr mEnableObjDetSrv;
  enableBodyTrkPtr mEnableBodyTrkSrv;
  enableMappingPtr mEnableMappingSrv;
  // The services that enable or disable a module can take seconds: they have
  // their own callback group, so that the parameter services and the other
  // callbacks of the node keep answering meanwhile
  rclcpp::CallbackGroup::SharedPtr mModuleSrvCbGroup;
  startSvoRecSrvPtr mStartSvoRecSrv;
  stopSvoRecSrvPtr mStopSvoRecSrv;
  pauseSvoRecSrvPtr mPauseSvoRecSrv;
  pauseSvoSrvPtr mPauseSvoSrv;
  setSvoFramePtr mSetSvoFrameSrv;
  setRoiSrvPtr mSetRoiSrv;
  resetRoiSrvPtr mResetRoiSrv;
  toLLSrvPtr mToLlSrv;
  fromLLSrvPtr mFromLlSrv;
  enableStreamingPtr mEnableStreamingSrv;
  rebootSrvPtr mRebootSrv;

  sl_tools::StopWatch mSetSvoFrameCheckTimer;
  // <---- Services

  // ----> Services names
  const std::string mSrvEnableDepthName = "enable_depth";
  const std::string mSrvResetOdomName = "reset_odometry";
  const std::string mSrvResetPoseName = "reset_pos_tracking";
  const std::string mSrvSetPoseName = "set_pose";
  const std::string mSrvSaveAreaMemoryName = "save_area_memory";
  const std::string mSrvEnableObjDetName = "enable_obj_det";
  const std::string mSrvEnableBodyTrkName = "enable_body_trk";
  const std::string mSrvEnableMappingName = "enable_mapping";
  const std::string mSrvEnableStreamingName = "enable_streaming";
  const std::string mSrvStartSvoRecName = "start_svo_rec";
  const std::string mSrvStopSvoRecName = "stop_svo_rec";
  const std::string mSrvPauseSvoRecName = "pause_svo_rec";
  const std::string mSrvToggleSvoPauseName = "toggle_svo_pause";
  const std::string mSrvSetSvoFrameName = "set_svo_frame";
  const std::string mSrvSetRoiName = "set_roi";
  const std::string mSrvResetRoiName = "reset_roi";
  const std::string mSrvToLlName = "toLL";  // Convert from `map` to `Lat Long`
  const std::string mSrvFromLlName = "fromLL";  // Convert from `Lat Long` to `map`
  const std::string mSrvRebootName = "reboot_camera";
  // <---- Services names

  // ----> SVO v2
  std::unique_ptr<sl_tools::GNSSReplay> mGnssReplay;
  uint64_t mGnssReplayLastTs = 0;  // Timestamp of the last pose used for GNSS replay
  // <---- SVO v2
};

}  // namespace stereolabs

#endif  // ZED_CAMERA_COMPONENT_HPP_
