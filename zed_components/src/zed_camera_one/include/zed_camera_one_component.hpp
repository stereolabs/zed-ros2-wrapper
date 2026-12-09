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

#ifndef ZED_CAMERA_ONE_COMPONENT_HPP_
#define ZED_CAMERA_ONE_COMPONENT_HPP_

#define ENABLE_STREAM_INPUT 1

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <sl/CameraOne.hpp>

#include "sl_version.hpp"
#include "sl_tools.hpp"
#include "sl_types.hpp"
#include "sl_cuda_buffer.hpp"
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

class ZedCameraOne : public rclcpp::Node
{
public:
  ZED_COMPONENTS_PUBLIC
  explicit ZedCameraOne(const rclcpp::NodeOptions & options);

  virtual ~ZedCameraOne();

protected:
  // ----> Initialization functions
  void initNode();
  void initNodeImpl();
  void deInitNode();
  void stopOnFatalError(const std::string & reason);
  void callback_fatalError();

  void initParameters();
  void initServices();
  void initTFCoordFrameNames();
  void initPublishers();
  void initSubscribers();
  void initVideoPublishers();
  void initSensorPublishers();
  void initializeTimestamp();
  void initializeDiagnosticStatistics();
  void initThreadsAndTimers();

  void getSensorsParams();
  void getDebugParams();
  void getVideoParams();
  void getGeneralParams();
  void getTopicEnableParams();
  void getSvoParams();
  void getSimParams();
  void getStreamParams();
  void getCameraModelParams();
  void getCameraInfoParams();
  void getResolutionParams();
  void getOpencvCalibrationParam();

  void getStreamingServerParams();
  void getAdvancedParams();

  bool startCamera();
  void closeCamera();
  // Executor callbacks that use the camera hold this lock: `deInitNode`, which
  // runs outside the executor on Ctrl+C, waits for them before closing the
  // camera. The lock is not owned when the node is shutting down: the callback
  // must return without using the camera.
  std::unique_lock<std::mutex> lockCameraForCallback();
  void rebootCamera(std::shared_ptr<std_srvs::srv::Trigger_Response> res);
  bool reopenCamera();
  void createZedObject();
  void logSdkVersion();
  void setupTf2();
  void configureZedInput();
  void setZedInitParams();
  bool openZedCamera();
  void processCameraInformation();
  void setupCameraInfoMessages();

  void startTempPubTimer();
  void startHeartbeatTimer();
  bool startStreamingServer();
  void stopStreamingServer();
  bool startSvoRecording(std::string & errMsg);
  void stopSvoRecording();
  // <---- Initialization functions

  // ----> Utility functions
  void fillCamInfo(
    sensor_msgs::msg::CameraInfo::SharedPtr camInfoMsg,
    const std::string & frameId, bool rawParam = false);

  void applyDynamicSettings();
  // Apply a changed video setting (or range). A setting refused for good by the
  // camera or the input is reported once and not retried until it changes again.
  void setVideoSetting(sl::VIDEO_SETTINGS setting, int value, const std::string & settingName);
  bool setVideoSettingRange(
    sl::VIDEO_SETTINGS setting, int value_min, int value_max,
    const std::string & settingName_min, const std::string & settingName_max);
  // False if the live camera does not have this setting (e.g. no white balance
  // on the ZED X One HDR): the node then does not send it
  bool isVideoSettingAvailable(sl::VIDEO_SETTINGS setting);
  void applySaturationSharpnessGamma();
  void applyWhiteBalance();
  void applyExposure();
  // Parameters updated by the grab thread to the values it applied
  void setParametersFromGrab(const std::vector<rclcpp::Parameter> & params);
  // After the camera is open: the exposure time parameters are fitted to the
  // range of the camera in its video mode
  void fitExposureTimeToCamera();
  // Switching an automatic mode on again after a manual value, which set its
  // range to that single value, brings back the range used before
  void restoreAutoRange(
    const std::string & autoName, int rangeMin, int rangeMax,
    int restoreMin, int restoreMax,
    const std::string & nameMin, const std::string & nameMax);
  void applyAnalogGain();
  void applyDigitalGain();
  void applyExposureCompensationAndDenoising();

  bool areImageTopicsSubscribed();
  bool areSensorsTopicsSubscribed();
  void retrieveImages(bool gpu);
  void publishImages();
  void publishColorImage(const rclcpp::Time & timeStamp);
  void publishColorRawImage(const rclcpp::Time & timeStamp);
  void publishGrayImage(const rclcpp::Time & timeStamp);
  void publishGrayRawImage(const rclcpp::Time & timeStamp);
  void publishCameraInfos();  // Used to publish camera infos when no video/depth is subscribed

  void publishImageWithInfo(
    const sl::Mat & img,
    const image_transport::Publisher & pubImg,
    const camInfoPub & infoPub,
    const camInfoPub & infoPubTrans,
    camInfoMsgPtr & camInfoMsg,
    const std::string & imgFrameId,
    const rclcpp::Time & t);

  // IPC-aware overload: publishes zero-copy via rclcpp::Publisher and
  // compressed via image_transport when subscribers exist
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

  // `rosidl::Buffer` CUDA transport for the images retrieved on GPU
  void initCudaBufferTransport();
  void resetCudaBufferTransport();
  void publishGpuImage(
    const sl::Mat & img, const adaptedImagePub & ipcPubImg,
    const image_transport::Publisher & itPubImg,
    const std::string & imgFrameId, const rclcpp::Time & stamp);

  bool publishSensorsData();
  void publishImuFrameAndTopic();
  bool publishSvoStatus(uint64_t frame_ts);

  void updateImuFreqDiagnostics(double dT);
  void publishImuMsg(const rclcpp::Time & ts_imu, const sl::SensorsData & sens_data);
  void publishImuRawMsg(const rclcpp::Time & ts_imu, const sl::SensorsData & sens_data);

  void publishClock(const sl::Timestamp & ts);
  /*! \brief Get the SDK timestamp of the last grabbed frame, using the
   * reference selected by the `general.timestamp_reference` parameter.
   * Falls back to `TIME_REFERENCE::IMAGE` for the rest of the session if the
   * input does not provide a per-frame exposure (the SDK then returns 0).
   */
  sl::Timestamp getFrameSdkTimestamp();

  void updateCaptureDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);
  void updateInputModeDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);
  void updateImageDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);
  void updateSvoDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);
  void updateTfImuDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);
  void updateImuDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);
  void updateTemperatureDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);
  void updateSvoRecordingDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);
  void updateStreamingServerDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);

  // Applies `advanced.thread_sched_policy` to the calling thread
  void setupThreadPolicy(const std::string & thread_name, int priority);
  void initializeGrabThreadStatus();
  bool checkGrabThreadInterruption();
  void handleDynamicSettings();
  void updateGrabFrequency();
  bool performCameraGrab();
  void updateFrameTimestamp();
  void publishSvoClock();
  void handleStreamingServer();
  void handleSvoRecordingStatus();
  // Retrieves the images of the frame just grabbed and hands them over to the
  // publishing thread
  void handleImageRetrievalAndPublishing();
  // Paces an SVO not played in real time at `general.grab_frame_rate`
  void paceSvoPlayback(double elapsed_sec);
  // True if the frame just grabbed must be published, following
  // `general.pub_frame_rate` and `general.sync_pub_to_timestamp`
  bool isFrameToPublish();

  void setupSensorThreadScheduling();
  bool handleSensorThreadInterruption();
  bool waitForCameraOpen();
  bool waitForSensorSubscribers();
  bool handleSensorPublishing();

  bool handleDynamicVideoParam(
    const rclcpp::Parameter & param, const std::string & param_name,
    int & count_ok, rcl_interfaces::msg::SetParametersResult & result);
  bool handleSaturationSharpnessGamma(
    const rclcpp::Parameter & param,
    const std::string & param_name, int & count_ok);
  bool handleWhiteBalance(
    const rclcpp::Parameter & param, const std::string & param_name,
    int & count_ok);
  bool handleExposure(
    const rclcpp::Parameter & param, const std::string & param_name,
    int & count_ok);
  bool handleAnalogGain(
    const rclcpp::Parameter & param, const std::string & param_name,
    int & count_ok);
  bool handleDigitalGain(
    const rclcpp::Parameter & param, const std::string & param_name,
    int & count_ok);
  // <---- Utility functions

  // ----> Callbacks functions
  rcl_interfaces::msg::SetParametersResult callback_dynamicParamChange(
    std::vector<rclcpp::Parameter> parameters);
  void callback_updateDiagnostic(
    diagnostic_updater::DiagnosticStatusWrapper & stat);
  void callback_pubTemp();
  void callback_pubHeartbeat();
  void callback_clock(const rosgraph_msgs::msg::Clock::SharedPtr msg);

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
  void callback_reboot(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<std_srvs::srv::Trigger_Request> req,
    std::shared_ptr<std_srvs::srv::Trigger_Response> res);

  // <---- Callbacks functions

  // ----> Thread functions
  void threadFunc_zedGrab();
  void threadFunc_pubVideo();
  void threadFunc_pubSensorsData();
  // <---- Threads functions

private:
  // ----> ZED SDK
  std::shared_ptr<sl::CameraOne> _zed;
  sl::InitParametersOne _initParams;
  // <---- ZED SDK

  // ----> Threads and Timers
  std::thread _grabThread;        // Main grab thread
  std::thread _vdThread;          // Image publish thread
  std::thread _sensThread;        // Sensors data publish thread

  // ----> Hand-over of the images from the grab thread to the publish thread
  // The publish thread holds `_vdMutex` while publishing: the grab thread skips
  // the frames that arrive meanwhile instead of waiting, so a slow publishing
  // (compression, many subscribers) never delays the next grab. An SVO not
  // played in real time waits instead, on `_vdDataDoneCondVar`, until the
  // publish thread has taken the previous frame
  std::mutex _vdMutex;
  std::condition_variable _vdDataReadyCondVar;  // grab thread -> publish thread
  std::condition_variable _vdDataDoneCondVar;   // publish thread -> grab thread
  bool _vdDataReady = false;
  // Subscribers and timestamps of the frame being published, set by the grab
  // thread under `_vdMutex`
  struct ImgSubs
  {
    size_t color = 0;
    size_t colorRaw = 0;
    size_t gray = 0;
    size_t grayRaw = 0;
  } _pubSubs;
  sl::Timestamp _pubSdkTs = 0;
  rclcpp::Time _pubFrameTs;
  // <---- Hand-over of the images from the grab thread to the publish thread

  std::atomic<bool> _threadStop;
  std::atomic<bool> _nodeDeinitialized{false};
#ifndef FOUND_FOXY
  rclcpp::PreShutdownCallbackHandle _preShutdownHandle;  // Removed in the destructor
#endif
  rclcpp::TimerBase::SharedPtr _initTimer;
  // ----> Fatal error: the node stops, the process keeps running
  std::mutex _fatalErrMutex;
  std::atomic<bool> _fatalError{false};
  std::atomic<bool> _fatalErrorHandled{false};
  std::string _fatalErrReason;
  rclcpp::TimerBase::SharedPtr _fatalErrTimer;  // Stops the node from its executor
  // <---- Fatal error
  rclcpp::TimerBase::SharedPtr _tempPubTimer;    // Timer to retrieve and publish camera temperature
  rclcpp::TimerBase::SharedPtr _heartbeatTimer;
  // <---- Threads and Timers

  // ----> Thread Sync
  std::mutex _recMutex;
  std::mutex _rebootMutex;  // Camera reboot against node shutdown
  std::mutex _camUseMutex;  // Executor callbacks using the camera against node shutdown
  std::mutex _grabMutex;  // SDK calls that must not overlap grab() (e.g. SVO seek)
  // <---- Thread Sync

  // ----> Debug variables
  bool _debugCommon = false;
  bool _debugDynParams = false;
  bool _debugVideoDepth = false;
  bool _debugSensors = false;
  bool _debugCamCtrl = false;
  bool _debugStreaming = false;
  bool _debugAdvanced = false;
  bool _debugSim = false;
  bool _debugNitros = false;
  bool _debugTf = false;
  // If available, force disable NITROS usage for debugging and testing
  // purposes; otherwise, this is always true.
  bool _nitrosDisabled = false;

  // `rosidl::Buffer` backend used to publish the images: 'cuda' (CUDA
  // zero-copy, if available) or 'cpu'
  std::string _bufferBackend = "cuda";
  // True if the images are retrieved on GPU and published with CUDA-backed
  // `rosidl::Buffer` messages
  bool _cudaBufferActive = false;
#ifdef FOUND_CUDA_BUFFER
  std::unique_ptr<sl_tools::CudaBufferTransport> _cudaBuffer;
#endif
  // <---- Debug variables

  // ----> QoS
  // https://github.com/ros2/ros2/wiki/About-Quality-of-Service-Settings
  rclcpp::QoS _qos;
  rclcpp::PublisherOptions _pubOpt;
  rclcpp::SubscriptionOptions _subOpt;
  // <---- QoS

  // ----> Topics
  std::string _topicRoot = "~/";
  std::string _imgColorTopic;
  std::string _imgColorRawTopic;
  std::string _imgGrayTopic;
  std::string _imgRawGrayTopic;

  std::string _sensImuTopic;
  std::string _sensImuRawTopic;
  std::string _sensTempTopic;
  // <---- Topics

  // ----> Publishers
  // Image publishers
  image_transport::Publisher _pubColorImg;
  image_transport::Publisher _pubColorRawImg;
  image_transport::Publisher _pubGrayImg;
  image_transport::Publisher _pubGrayRawImg;

  // IPC-aware raw image publishers (zero-copy capable)
  // Type-adapted publishers: intra-process subscribers receive StampedSlMat
  // directly (no serialization), inter-process subscribers get auto-converted Image
  adaptedImagePub _pubIpcColorImg;
  adaptedImagePub _pubIpcColorRawImg;
  adaptedImagePub _pubIpcGrayImg;
  adaptedImagePub _pubIpcGrayRawImg;

#ifdef FOUND_ISAAC_ROS_NITROS
  // Nitros image publishers with camera info
  nitrosImgPub _nitrosPubColorImg;
  nitrosImgPub _nitrosPubColorRawImg;
  nitrosImgPub _nitrosPubGrayImg;
  nitrosImgPub _nitrosPubGrayRawImg;
#endif

  // Camera Info publishers
  camInfoPub _pubColorImgInfo;
  camInfoPub _pubColorRawImgInfo;
  camInfoPub _pubGrayImgInfo;
  camInfoPub _pubGrayRawImgInfo;
  camInfoPub _pubColorImgInfoTrans; // `camera_info` topic for the transported image (compressed, theora, nitros, etc)
  camInfoPub _pubColorRawImgInfoTrans; // `camera_info` topic for the transported image (compressed, theora, nitros, etc)
  camInfoPub _pubGrayImgInfoTrans; // `camera_info` topic for the transported image (compressed, theora, nitros, etc)
  camInfoPub _pubGrayRawImgInfoTrans; // `camera_info` topic for the transported image (compressed, theora, nitros, etc)

  // Sensor publishers
  imuPub _pubImu;
  imuPub _pubImuRaw;
  tempPub _pubTemp;

  // Camera-IMU Transform publisher
  transfPub _pubCamImuTransf;

  // SVO Clock publisher
  clockPub _pubClock;

  // SVO Status publisher
  svoStatusPub _pubSvoStatus;

  // Heartbeat Status publisher
  heartbeatStatusPub _pubHeartbeatStatus;
  // <---- Publishers

  // ----> Subscribers
  // Simulation clock subscriber, used when `use_sim_time` is true
  clockSub _clockSub;
  // <---- Subscribers

  // ----> Publisher variables
  bool _usingIPC = false;
  sl::Timestamp _lastTs_grab = 0;  // Used to calculate stable publish frequency
  sl::Timestamp _sdkGrabTS = 0;
  std::atomic<size_t> _colorSubCount;
  std::atomic<size_t> _colorRawSubCount;
  std::atomic<size_t> _graySubCount = 0;
  std::atomic<size_t> _grayRawSubCount = 0;

  std::atomic<size_t> _imuSubCount;
  std::atomic<size_t> _imuRawSubCount;

  sl::Mat _matColor, _matColorRaw;
  sl::Mat _matGray, _matGrayRaw;
  // <---- Publisher variables

  // ----> Parameters
  std::string _cameraName = "zed_one";  // Name of the camera
  int _camGrabFrameRate = 30; // Grab frame rate
  // `general.pub_frame_rate` [DYNAMIC]: 0 = grab rate. Read by the grab thread
  std::atomic<double> _pubFrameRate{0.0};
  // `general.sync_pub_to_timestamp`: select the frames to publish on their image
  // timestamp, so GMSL cameras capturing at the same instant publish the same
  // captures. _lastPubBucket is the last published floor(ts / pub_period)
  bool _syncPubToTs = false;
  int64_t _lastPubBucket = -1;
  double _pubDecimAccum = 1.0;  // Frame decimation: the first frame is published
  sl::RESOLUTION _camResol = sl::RESOLUTION::HD1080; // Default resolution: RESOLUTION_HD1080
  PubRes _pubResolution = PubRes::NATIVE; // Use native grab resolution by default
  double _customDownscaleFactor = 1.0;  // Used to rescale data with user factor
  bool _enableHDR = false; // Enable HDR if supported?
  std::string _opencvCalibFile; // Custom OpenCV calibration file
  int _sdkVerbose = 0; // SDK verbose level
  std::string _sdkVerboseLogFile = ""; // SDK Verbose Log file
  int _gpuId = -1; // GPU ID
  bool _usePubTimestamps = false; // Use publishing timestamp instead of grab timestamp
  bool _useSdkMonotonicClock = false;  // true when a monotonic clock is selected
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  // Clock source used for every SDK timestamp. Process-wide setting.
  sl::TIMESTAMP_CLOCK _sdkTimestampClock = sl::TIMESTAMP_CLOCK::SYSTEM_CLOCK;
  // Maximum backward host-clock step followed per sample, in ms, in
  // SYSTEM_CLOCK mode. 4.0 is the ZED SDK default; negative disables clamping.
  double _maxSysClockStepMs = 4.0;
#endif
  // Time reference used for the frame timestamps of the published data
  sl::TIME_REFERENCE _tsReference = sl::TIME_REFERENCE::IMAGE;
  std::atomic<bool> _grabOnce{false};     // Set by the SVO seek service
  std::atomic<bool> _grabImuOnce{false};  // Set by the SVO seek service

  int _camSerialNumber = 0; // Camera serial number
  int _camId = -1; // Camera ID
  int _camTimeoutSec = 5; // Camera timeout [sec]
  int _maxReconnectTemp = 5; // Camera reconnection attempts
  // On a fatal error (camera that cannot be opened or that is lost for good),
  // stop the whole process instead of this node only: set by the launch file
  // when the node runs alone in the container it creates
  bool _exitOnFailure = false;
  // A disconnected camera is waited for `_camTimeoutSec` x `_maxReconnectTemp`
  // seconds, then the node is shut down
  sl_tools::CameraDisconnection _camDisconn;
  sl_tools::CameraReboot _camReboot;  // `~/reboot_camera` service calls
  // Bus the camera is opened from when selecting it by ID. AUTO lets the ZED
  // SDK look on every bus, which is what the serial number path already does.
  sl::BUS_TYPE _camBusType = sl::BUS_TYPE::AUTO;

  sl::MODEL _camUserModel = sl::MODEL::ZED_XONE_GS;  // Default camera model

  //Topic enabler parameters
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
  bool _24bitMode = false;
#endif
  bool _publishImgRgb = true;
  bool _publishImgRaw = false;
  bool _publishImgGray = false;
  bool _publishSensImu = true;
  bool _publishSensImuRaw = false;
  bool _publishSensImuTransf = false;
  bool _publishSensImuTF = false;
  bool _publishSensTemp = false;

  std::string _svoFilepath = "";
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  std::string _svoDecryptionKey = "";
  std::string _svoRecEncryptionKey = "";
#endif
  bool _svoLoop = false;
  bool _svoRealtime = false;
  int _svoFrameStart = 0;
  bool _useSvoTimestamp = false;
  bool _publishSvoClock = false;
  bool _publishStatus = true;

  bool _simMode = false;     // Expecting simulation data?
  bool _useSimTime = false;  // Use sim time?
  std::string _simAddr =
    "127.0.0.1";           // The local address of the machine running the simulator
  int _simPort = 30000;    // The port to be used to connect to the simulator

  std::string _streamAddr = "";      // Address for local streaming input
  int _streamPort = 10000;

  bool _changeThreadSched = false;
  std::string _threadSchedPolicy;
  int _threadPrioGrab;
  int _threadPrioSens;

  std::atomic<bool> _streamingServerRequired;
  sl::STREAMING_CODEC _streamingServerCodec = sl::STREAMING_CODEC::H264;
  int _streamingServerPort = 30000;
  int _streamingServerBitrate = 12500;
  int _streamingServerGopSize = -1;
  bool _streamingServerAdaptiveBitrate = false;
  int _streamingServerChunckSize = 16084;
  int _streamingServerTargetFramerate = 0;

  double _sensPubRate = 200.;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
  // Requested IMU configuration (ZED X family)
  sl::IMU_SAMPLING_RATE _ImuSamplingRate = sl::IMU_SAMPLING_RATE::DEFAULT;
  sl::ACCELEROMETER_RANGE _ImuAccelRange = sl::ACCELEROMETER_RANGE::DEFAULT;
  sl::GYROSCOPE_RANGE _ImuGyroRange = sl::GYROSCOPE_RANGE::DEFAULT;
#endif
  double _imuOdr = 0.0;          // Hardware IMU output data rate [Hz] (0 = unknown)
  double _imuDecimAccum = 0.0;   // Fractional accumulator for IMU rate decimation
  // <---- Parameters

  // ----> Dynamic params
  OnSetParametersCallbackHandle::SharedPtr _paramChangeCallbackHandle;

  int _camSaturation = 4;
  int _camSharpness = 4;
  int _camGamma = 8;
  bool _camAutoWB = true;
  int _camWBTemp = 42;

  bool _camAutoExposure = true;
  int _camExpTime = 16666;
  int _camAutoExpTimeRangeMin = -1;  // -1: the camera limit
  int _camAutoExpTimeRangeMax = -1;
  // Exposure time range of the camera in its video mode (us), -1 if not known
  // (SVO, stream, simulation)
  int _camExpTimeLimitMin = -1;
  int _camExpTimeLimitMax = -1;
  int _camExposureComp = 50;
  bool _camAutoAnalogGain = true;
  int _camAnalogGain = 8000;
  int _camAutoAnalogGainRangeMin = 1000;
  int _camAutoAnalogGainRangeMax = 16000;
  bool _camAutoDigitalGain = true;
  int _camDigitalGain = 128;
  int _camAutoDigitalGainRangeMin = 1;
  int _camAutoDigitalGainRangeMax = 256;
  // The automatic ranges brought back by restoreAutoRange(), the last ones applied
  int _camAutoExpRangeRestoreMin = -1;
  int _camAutoExpRangeRestoreMax = -1;
  int _camAutoAnalogGainRangeRestoreMin = 1000;
  int _camAutoAnalogGainRangeRestoreMax = 16000;
  int _camAutoDigitalGainRangeRestoreMin = 1;
  int _camAutoDigitalGainRangeRestoreMax = 256;
  // False until the first apply: the configured ranges are kept as they are
  bool _camVideoSettingsApplied = false;
  int _camDenoising = 50;
  int _camAEAntibanding = 1;  // 0=OFF, 1=AUTO, 2=50Hz, 3=60Hz
  int _sceneIlluminance = -1;  // Read-only, populated from SDK getCameraSettings
  std::unordered_map<std::string, bool> _camDynParMapChanged;
  // <---- Dynamic params

  // ----> Running status
  bool _debugMode = false;  // Debug mode active?
  bool _svoMode = false;        // Input from SVO?
  std::atomic<bool> _svoPause{false};  // SVO pause status
  int _svoFrameId = 0;          // Current SVO frame ID
  int _svoFrameCount = 0;     // Total number of frames in SVO
  bool _streamMode = false;     // Expecting local streaming data?

  std::atomic<bool> _triggerUpdateDynParams;  // Trigger auto exposure/gain
  // An automatic exposure range limit was set to -1: its parameter must show the camera limit
  std::atomic<bool> _autoExpRangeParamStale{false};

  bool _recording = false;
  sl::RecordingStatus _recStatus = sl::RecordingStatus();

  uint64_t _heartbeatCount = 0;
  // <---- Running status

  // ----> Timestamps
  rclcpp::Time _frameTimestamp;
  rclcpp::Time _lastTs_imu;      // Timestamp of the last PUBLISHED IMU sample
  rclcpp::Time _lastSeenTs_imu;  // Timestamp of the last IMU sample READ from the SDK
  double _imuSamplePeriod = 0.0;  // Measured interval between IMU samples [sec] (0 = not yet known)
  rclcpp::Time _lastClock;  // Last received simulation clock value
  // Indicates if the "/clock" topic is publishing a valid simulation time
  std::atomic<bool> _clockAvailable;
  // <---- Timestamps

  // ----> TF handling
  std::unique_ptr<tf2_ros::TransformBroadcaster> _tfBroadcaster;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> _staticTfBroadcaster;

  // Camera IMU transform
  sl::Transform _slCamImuTransf;
  // <---- TF handling

  // ----> Camera info
  sl::MODEL _camRealModel;                   // Camera model requested to SDK
  unsigned int _camFwVersion;                // Camera FW version
  unsigned int _sensFwVersion;               // Sensors FW version
  // <---- Camera info

  // ----> Stereolabs Mat Info
  int _camWidth;   // Camera frame width
  int _camHeight;  // Camera frame height
  sl::Resolution _matResol;
  // <---- Stereolabs Mat Info

  // ----> Camera infos
  camInfoMsgPtr _camInfoMsg;
  camInfoMsgPtr _camInfoRawMsg;
  // <---- Camera infos

  // ----> Frame IDs
  bool _staticImuTfPublished = false;
  // The constant transforms are published once on `/tf_static`. Only ROS 2
  // Foxy with intra-process communication cannot: they go on `/tf` with each sample
  bool _staticTfAvailable = true;
  std::string _cameraLinkFrameId;
  std::string _cameraCenterFrameId;
  std::string _camImgFrameId;
  std::string _camOptFrameId;
  std::string _imuFrameId;
  // <---- Frame IDs

  // ----> Diagnostic variables
  diagnostic_updater::Updater _diagUpdater;  // Diagnostic Updater

  sl_tools::StopWatch _uptimer;

  sl::ERROR_CODE _connStatus = sl::ERROR_CODE::LAST; // Connection status
  sl::ERROR_CODE _grabStatus = sl::ERROR_CODE::LAST; // Grab status
  float _tempImu = NOT_VALID_TEMP;
  uint64_t _frameCount = 0;
  uint32_t _svoLoopCount = 0;

  std::unique_ptr<sl_tools::WinAvg> _elabPeriodMean_sec;
  std::unique_ptr<sl_tools::WinAvg> _grabPeriodMean_sec;
  std::unique_ptr<sl_tools::WinAvg> _imagePeriodMean_sec;
  std::unique_ptr<sl_tools::WinAvg> _imageElabMean_sec;
  std::unique_ptr<sl_tools::WinAvg> _imuPeriodMean_sec;
  std::unique_ptr<sl_tools::WinAvg> _pubImuTF_sec;
  std::unique_ptr<sl_tools::WinAvg> _pubImu_sec;
  bool _imuPublishing = false;
  // Refreshed every SENS_SUB_COUNT_REFRESH_SEC instead of on every poll of the
  // (multi-kHz) sensors thread
  std::chrono::steady_clock::time_point _sensSubCountLastCheck;
  bool _sensSubCountInit = false;
  bool _videoPublishing = false;
  bool _imageSubscribed = false;

  sl_tools::StopWatch _grabFreqTimer;
  sl_tools::StopWatch _imuFreqTimer;
  sl_tools::StopWatch _imuTfFreqTimer;
  int _sysOverloadCount = 0;

  std::atomic<bool> _streamingServerRunning;
  // <---- Diagnostic variables

  // ----> SVO Recording parameters
  unsigned int _svoRecBitrate = 0;
  sl::SVO_COMPRESSION_MODE _svoRecCompression = sl::SVO_COMPRESSION_MODE::H265;
  unsigned int _svoRecFramerate = 0;
  bool _svoRecTranscode = false;
  std::string _svoRecFilename;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  sl::SVO_ENCODING_PRESET _svoRecEncodingPreset = sl::SVO_ENCODING_PRESET::DEFAULT;
#endif
  // <---- SVO Recording parameters

  // ----> Services
  enableStreamingPtr _srvEnableStreaming;
  startSvoRecSrvPtr _srvStartSvoRec;
  stopSvoRecSrvPtr _srvStopSvoRec;
  pauseSvoRecSrvPtr _srvPauseSvoRec;
  pauseSvoSrvPtr _srvPauseSvo;
  setSvoFramePtr _srvSetSvoFrame;
  rebootSrvPtr _srvReboot;

  sl_tools::StopWatch _setSvoFrameCheckTimer;
  // <---- Services

  // ----> Services names
  const std::string _srvEnableStreamingName = "enable_streaming";
  const std::string _srvStartSvoRecName = "start_svo_rec";
  const std::string _srvStopSvoRecName = "stop_svo_rec";
  const std::string _srvPauseSvoRecName = "pause_svo_rec";
  const std::string _srvToggleSvoPauseName = "toggle_svo_pause";
  const std::string _srvSetSvoFrameName = "set_svo_frame";
  const std::string _srvRebootName = "reboot_camera";
  // <---- Services names
};

}  // namespace stereolabs

#endif  // ZED_CAMERA_ONE_COMPONENT_HPP_
