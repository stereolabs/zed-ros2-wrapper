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
#include "sl_logging.hpp"
#include "sl_tools.hpp"

#include <mutex>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <image_transport/camera_common.hpp>

namespace
{
// Pluginlib's class loader is not thread-safe during the first dlopen of a
// transport library. In component_container_isolated, multiple camera
// components initialize concurrently and race on the compressedDepth factory.
// This mutex serializes image_transport publisher creation across all instances
// of this component type in the same process.
std::mutex g_it_pub_init_mutex;

// Set while the grab thread updates an automatic mode parameter switched off by a manual
// value (ZedCamera::syncAutoModeParams()): the parameter handler, which runs under the
// parameter lock, refuses the update if a newer request changed the mode meanwhile
thread_local bool tMirroringAutoMode = false;

// Name of the node parameter that sets a video setting, to name it in the messages
std::string videoSettingParamName(sl::VIDEO_SETTINGS setting)
{
  switch (setting) {
    case sl::VIDEO_SETTINGS::BRIGHTNESS: return "video.brightness";
    case sl::VIDEO_SETTINGS::CONTRAST: return "video.contrast";
    case sl::VIDEO_SETTINGS::HUE: return "video.hue";
    case sl::VIDEO_SETTINGS::SATURATION: return "video.saturation";
    case sl::VIDEO_SETTINGS::SHARPNESS: return "video.sharpness";
    case sl::VIDEO_SETTINGS::GAMMA: return "video.gamma";
    case sl::VIDEO_SETTINGS::GAIN: return "video.gain";
    case sl::VIDEO_SETTINGS::EXPOSURE: return "video.exposure";
    case sl::VIDEO_SETTINGS::AEC_AGC: return "video.auto_exposure_gain";
    case sl::VIDEO_SETTINGS::WHITEBALANCE_AUTO: return "video.auto_whitebalance";
    case sl::VIDEO_SETTINGS::WHITEBALANCE_TEMPERATURE: return "video.whitebalance_temperature";
    case sl::VIDEO_SETTINGS::EXPOSURE_TIME: return "video.exposure_time";
    case sl::VIDEO_SETTINGS::AUTO_EXPOSURE_TIME_RANGE:
      return "video.auto_exposure_time_range_min/max";
    case sl::VIDEO_SETTINGS::EXPOSURE_COMPENSATION: return "video.exposure_compensation";
    case sl::VIDEO_SETTINGS::ANALOG_GAIN: return "video.analog_gain";
    case sl::VIDEO_SETTINGS::AUTO_ANALOG_GAIN_RANGE: return "video.auto_analog_gain_range_min/max";
    case sl::VIDEO_SETTINGS::DIGITAL_GAIN: return "video.digital_gain";
    case sl::VIDEO_SETTINGS::AUTO_DIGITAL_GAIN_RANGE:
      return "video.auto_digital_gain_range_min/max";
    case sl::VIDEO_SETTINGS::DENOISING: return "video.denoising";
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
    case sl::VIDEO_SETTINGS::AE_ANTIBANDING: return "video.ae_antibanding";
#endif
    default: return sl::toString(setting).c_str();
  }
}
}

namespace stereolabs
{

void ZedCamera::initVideoDepthPublishers()
{
  // ----> Topic name roots and suffixes
  const std::string sens_rgb = "rgb/";
  const std::string sens_left = "left/";
  const std::string sens_right = "right/";
  const std::string sens_stereo = "stereo/";
  const std::string rectified = "rect/";
  const std::string raw = "raw/";
  const std::string color = "color/";
  const std::string gray = "gray/";
  const std::string type_image = "image";

  // Helper to build topic names
  auto make_topic =
    [&](const std::string & sensor, const std::string & color_mode, const std::string & rect_raw,
      const std::string & type) {
      std::string topic = mTopicRoot + sensor + color_mode + rect_raw + type;
      return get_node_topics_interface()->resolve_topic_name(topic);
    };

  // Image topics
  mLeftTopic = make_topic(sens_left, color, rectified, type_image);
  mLeftRawTopic = make_topic(sens_left, color, raw, type_image);
  mRightTopic = make_topic(sens_right, color, rectified, type_image);
  mRightRawTopic = make_topic(sens_right, color, raw, type_image);
  mRgbTopic = make_topic(sens_rgb, color, rectified, type_image);
  mRgbRawTopic = make_topic(sens_rgb, color, raw, type_image);
  mStereoTopic = make_topic(sens_stereo, color, rectified, type_image);
  mStereoRawTopic = make_topic(sens_stereo, color, raw, type_image);
  mLeftGrayTopic = make_topic(sens_left, gray, rectified, type_image);
  mLeftRawGrayTopic = make_topic(sens_left, gray, raw, type_image);
  mRightGrayTopic = make_topic(sens_right, gray, rectified, type_image);
  mRightRawGrayTopic = make_topic(sens_right, gray, raw, type_image);
  mRgbGrayTopic = make_topic(sens_rgb, gray, rectified, type_image);
  mRgbRawGrayTopic = make_topic(sens_rgb, gray, raw, type_image);

  // Depth topics
  mDisparityTopic = mTopicRoot + "disparity/disparity_image"; // Obsolete
  mDispMapTopic = mTopicRoot + "disparity/map";
  mDispImgTopic = mTopicRoot + "disparity/image";
  mDepthTopic = mTopicRoot + "depth/depth_registered";
  mDepthImageTopic = mTopicRoot + "image/depth_image";
  mDepthInfoTopic = mTopicRoot + "depth/depth_info";
  mConfMapTopic = mTopicRoot + "confidence/confidence_map";
  mPointcloudTopic = mTopicRoot + "point_cloud/cloud_registered";
  if (mOpenniDepthMode) {
    RCLCPP_INFO(get_logger(), "OpenNI depth mode activated -> Units: mm, Encoding: MONO16");
  }
  mDisparityTopic = get_node_topics_interface()->resolve_topic_name(mDisparityTopic);
  mDispMapTopic = get_node_topics_interface()->resolve_topic_name(mDispMapTopic);
  mDispImgTopic = get_node_topics_interface()->resolve_topic_name(mDispImgTopic);
  mDepthTopic = get_node_topics_interface()->resolve_topic_name(mDepthTopic);
  mDepthImageTopic = get_node_topics_interface()->resolve_topic_name(mDepthImageTopic);
  mDepthInfoTopic = get_node_topics_interface()->resolve_topic_name(mDepthInfoTopic);
  mConfMapTopic = get_node_topics_interface()->resolve_topic_name(mConfMapTopic);
  mPointcloudTopic = get_node_topics_interface()->resolve_topic_name(mPointcloudTopic);

  // ROI mask topic
  mRoiMaskTopic = mTopicRoot + "roi_mask/image";
  mRoiMaskTopic = get_node_topics_interface()->resolve_topic_name(mRoiMaskTopic);

  // ----> Camera publishers
  auto qos = mQos.get_rmw_qos_profile();

  // Camera publishers
  if (_nitrosDisabled) {

    // Publishers logging: reads back the actual enabled plugins for this topic
    auto log_cam_pub = [&](const auto & pub) {
        RCLCPP_INFO_STREAM(
          get_logger(),
          " * Advertised on topic: " << pub.getTopic());

        // Derive param name the same way image_transport::Publisher does
        auto ns_len = get_effective_namespace().length();
        std::string param_base = pub.getTopic().substr(ns_len);
        std::replace(param_base.begin(), param_base.end(), '/', '.');
        if (!param_base.empty() && param_base.front() == '.') {
          param_base = param_base.substr(1);
        }

        std::vector<std::string> enabled;
        try {
          enabled = get_parameter(
            param_base + ".enable_pub_plugins").get_value<std::vector<std::string>>();
        } catch (...) {
          // Fallback if parameter not found (shouldn't happen)
          try {
            enabled = image_transport::getDeclaredTransports();
          } catch (...) {
          }
        }

        for (const auto & transport : enabled) {
          std::string suffix = transport;
          auto pos = suffix.find('/');
          if (pos != std::string::npos) {
            suffix.erase(0, pos);
          }
          RCLCPP_INFO_STREAM(
            get_logger(), " * Advertised on topic: "
              << pub.getTopic() << suffix
              << " [image_transport]");
        }
      };

    // Lambda to create TypeAdapter IPC publisher (handles raw + zero-copy)
    auto create_ipc_pub = [&](const std::string & topic) -> adaptedImagePub {
        auto pub = create_publisher<SlImageAdapter>(topic, mQos);
        RCLCPP_INFO_STREAM(
          get_logger(),
          " * Advertised on topic: " << pub->get_topic_name() << " [IPC type-adapted zero-copy]");
        return pub;
      };

    // Lambda to configure image_transport plugins for a topic based on its
    // data type. The raw plugin is always excluded (IPC TypeAdapter handles
    // the base topic). Additionally, plugins incompatible with the topic's
    // encoding are filtered out:
    //   IMAGE  (sl::VIEW, 8-bit):    compressed ✓, theora ✓, compressedDepth ✗
    //   MEASURE (sl::MEASURE, float): compressedDepth ✓, compressed ✗, theora ✗
    // Unknown/future plugins (e.g. zstd) are allowed for all types.
    // Uses the enable_pub_plugins parameter supported by image_transport.
    auto set_transport_plugins =
      [&](const std::string & topic, ImageTopicType type = ImageTopicType::IMAGE) {
        std::string resolved = rclcpp::expand_topic_or_service_name(
          topic, get_name(), get_namespace());
        auto ns_len = get_effective_namespace().length();
        std::string param_base = resolved.substr(ns_len);
        std::replace(param_base.begin(), param_base.end(), '/', '.');
        if (param_base.front() == '.') {
          param_base = param_base.substr(1);
        }
        std::vector<std::string> allowed;
        try {
          auto all = image_transport::getDeclaredTransports();
          for (const auto & t : all) {
            // Always exclude raw (IPC TypeAdapter handles base topic)
            if (t.find("/raw") != std::string::npos) {
              continue;
            }
            bool is_compressed_depth = (t.find("/compressedDepth") != std::string::npos);
            bool is_compressed = !is_compressed_depth &&
              (t.find("/compressed") != std::string::npos);
            bool is_theora = (t.find("/theora") != std::string::npos);

            if (is_compressed_depth) {
              if (type == ImageTopicType::MEASURE) {
                allowed.push_back(t);
              }
            } else if (is_compressed || is_theora) {
              if (type == ImageTopicType::IMAGE) {
                allowed.push_back(t);
              }
            } else {
              // Unknown plugin (e.g. zstd): allow for all types
              allowed.push_back(t);
            }
          }
        } catch (...) {
          RCLCPP_WARN(get_logger(), "Failed to get declared transports for plugin filtering");
          return;
        }
        if (allowed.empty()) {
          RCLCPP_WARN(
            get_logger(),
            "No compatible transports found for topic %s, falling back to all plugins",
            topic.c_str());
          return;
        }
        try {
          declare_parameter(param_base + ".enable_pub_plugins", allowed);
        } catch (const rclcpp::exceptions::ParameterAlreadyDeclaredException &) {
          auto val = get_parameter(
            param_base + ".enable_pub_plugins").get_value<std::vector<std::string>>();
          for (const auto & t : val) {
            if (t.find("/raw") != std::string::npos) {
              RCLCPP_WARN(
                get_logger(),
                "Raw transport enabled via parameter override: "
                "this may cause duplicate messages on topic: %s", topic.c_str());
            }
          }
        }
      };

    // Lambda to create both publishers for a topic:
    // 1. TypeAdapter IPC publisher (handles raw + zero-copy)
    // 2. image_transport publisher with type-aware plugin filtering
    auto create_dual_pub = [&](
      const std::string & topic,
      adaptedImagePub & ipcPub,
      image_transport::Publisher & itPub,
      ImageTopicType type = ImageTopicType::IMAGE) {
        ipcPub = create_ipc_pub(topic);
        {
          std::lock_guard<std::mutex> lock(g_it_pub_init_mutex);
          set_transport_plugins(topic, type);
#ifdef FOUND_HUMBLE
          itPub = image_transport::create_publisher(this, topic, qos);
#else
          itPub = image_transport::create_publisher(this, topic, qos, mPubOpt);
#endif
        }
        log_cam_pub(itPub);
      };

    if (mPublishImgRgb) {
      create_dual_pub(mRgbTopic, mPubIpcRgb, mPubRgb);
      if (mPublishImgGray) {
        create_dual_pub(mRgbGrayTopic, mPubIpcRgbGray, mPubRgbGray);
      }
      if (mPublishImgRaw) {
        create_dual_pub(mRgbRawTopic, mPubIpcRawRgb, mPubRawRgb);
      }
      if (mPublishImgRaw && mPublishImgGray) {
        create_dual_pub(mRgbRawGrayTopic, mPubIpcRawRgbGray, mPubRawRgbGray);
      }
    }
    if (mPublishImgLeftRight) {
      create_dual_pub(mLeftTopic, mPubIpcLeft, mPubLeft);
      create_dual_pub(mRightTopic, mPubIpcRight, mPubRight);
      if (mPublishImgGray) {
        create_dual_pub(mLeftGrayTopic, mPubIpcLeftGray, mPubLeftGray);
        create_dual_pub(mRightGrayTopic, mPubIpcRightGray, mPubRightGray);
      }
      if (mPublishImgRaw) {
        create_dual_pub(mLeftRawTopic, mPubIpcRawLeft, mPubRawLeft);
        create_dual_pub(mRightRawTopic, mPubIpcRawRight, mPubRawRight);
      }
      if (mPublishImgRaw && mPublishImgGray) {
        create_dual_pub(mLeftRawGrayTopic, mPubIpcRawLeftGray, mPubRawLeftGray);
        create_dual_pub(mRightRawGrayTopic, mPubIpcRawRightGray, mPubRawRightGray);
      }
    }

    if (!mDepthDisabled) {
      if (mPublishImgRoiMask && (mAutoRoiEnabled || mManualRoiEnabled)) {
        create_dual_pub(mRoiMaskTopic, mPubIpcRoiMask, mPubRoiMask);
      }
      if (mPublishDepthMap) {
        create_dual_pub(mDepthTopic, mPubIpcDepth, mPubDepth, ImageTopicType::MEASURE);
      }
      if (mPublishDepthImage) {
        create_dual_pub(mDepthImageTopic, mPubIpcDepthImage, mPubDepthImage);
      }
      if (mPublishConfidence) {
        create_dual_pub(mConfMapTopic, mPubIpcConfMap, mPubConfMap, ImageTopicType::MEASURE);
      }
    }

    if (mPublishImgStereo) {
      create_dual_pub(mStereoTopic, mPubIpcStereo, mPubStereo);
      if (mPublishImgRaw) {
        create_dual_pub(mStereoRawTopic, mPubIpcRawStereo, mPubRawStereo);
      }
    }

    if (mPublishDisparity) {
      create_dual_pub(mDispImgTopic, mPubIpcDispImg, mPubDispImg);
    }
  } else {
#ifdef FOUND_ISAAC_ROS_NITROS
    // Nitros publishers lambda
    auto make_nitros_img_pub = [&](const std::string & topic) {
        auto ret = std::make_shared<nvidia::isaac_ros::nitros::ManagedNitrosPublisher<
              nvidia::isaac_ros::nitros::NitrosImage>>(
          this, topic, nvidia::isaac_ros::nitros::nitros_image_bgra8_t::supported_type_name,
          nvidia::isaac_ros::nitros::NitrosDiagnosticsConfig(), mQos);
        RCLCPP_INFO_STREAM(get_logger(), " * Advertised on topic: " << topic);
        RCLCPP_INFO_STREAM(get_logger(), " * Advertised on topic: " << topic + "/nitros");
        return ret;
      };

    if (mPublishImgRgb) {
      mNitrosPubRgb = make_nitros_img_pub(mRgbTopic);
      if (mPublishImgGray) {
        mNitrosPubRgbGray = make_nitros_img_pub(mRgbGrayTopic);
      }
      if (mPublishImgRaw) {
        mNitrosPubRawRgb = make_nitros_img_pub(mRgbRawTopic);
      }
      if (mPublishImgGray && mPublishImgRaw) {
        mNitrosPubRawRgbGray = make_nitros_img_pub(mRgbRawGrayTopic);
      }
    }
    if (mPublishImgLeftRight) {
      mNitrosPubLeft = make_nitros_img_pub(mLeftTopic);
      mNitrosPubRight = make_nitros_img_pub(mRightTopic);
      if (mPublishImgGray) {
        mNitrosPubLeftGray = make_nitros_img_pub(mLeftGrayTopic);
        mNitrosPubRightGray = make_nitros_img_pub(mRightGrayTopic);
      }
      if (mPublishImgRaw) {
        mNitrosPubRawLeft = make_nitros_img_pub(mLeftRawTopic);
        mNitrosPubRawRight = make_nitros_img_pub(mRightRawTopic);
      }
      if (mPublishImgGray && mPublishImgRaw) {
        mNitrosPubRawLeftGray = make_nitros_img_pub(mLeftRawGrayTopic);
        mNitrosPubRawRightGray = make_nitros_img_pub(mRightRawGrayTopic);
      }
    }
    if (mPublishImgRoiMask && (mAutoRoiEnabled || mManualRoiEnabled)) {
      mNitrosPubRoiMask = make_nitros_img_pub(mRoiMaskTopic);
    }
    if (mPublishDepthMap) {
      mNitrosPubDepth = std::make_shared<nvidia::isaac_ros::nitros::ManagedNitrosPublisher<
            nvidia::isaac_ros::nitros::NitrosImage>>(
        this, mDepthTopic, nvidia::isaac_ros::nitros::nitros_image_32FC1_t::supported_type_name,
        nvidia::isaac_ros::nitros::NitrosDiagnosticsConfig(), mQos);
      RCLCPP_INFO_STREAM(get_logger(), " * Advertised on topic: " << mDepthTopic);
      RCLCPP_INFO_STREAM(get_logger(), " * Advertised on topic: " << mDepthTopic + "/nitros");
    }
    if (mPublishDepthImage) {
      mNitrosPubDepthImage = make_nitros_img_pub(mDepthImageTopic);
    }
    if (mPublishConfidence) {
      mNitrosPubConfMap = make_nitros_img_pub(mConfMapTopic);
    }
    if (mPublishDisparity) {
      mNitrosPubDispImg = make_nitros_img_pub(mDispImgTopic);
    }
#endif
  }

  // ----> Camera Info publishers
  // Lambda to create and log CameraInfo publishers
  auto make_cam_info_pub = [&](const std::string & topic) {
      std::string info_topic = image_transport::getCameraInfoTopic(topic);
      auto pub = create_publisher<sensor_msgs::msg::CameraInfo>(info_topic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(get_logger(), " * Advertised on topic: " << pub->get_topic_name());
      return pub;
    };

  // Lambda to create and log CameraInfo publishers for image_transport or nitros
  auto make_cam_info_trans_pub = [&](const std::string & topic) {
      std::string info_topic = topic + "/camera_info";
      auto pub = create_publisher<sensor_msgs::msg::CameraInfo>(info_topic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(get_logger(), " * Advertised on topic: " << pub->get_topic_name());
      return pub;
    };

  if (mPublishImgRgb) {
    mPubRgbCamInfo = make_cam_info_pub(mRgbTopic);
    mPubRgbCamInfoTrans = make_cam_info_trans_pub(mRgbTopic);
    if (mPublishImgGray) {
      mPubRgbGrayCamInfo = make_cam_info_pub(mRgbGrayTopic);
      mPubRgbGrayCamInfoTrans = make_cam_info_trans_pub(mRgbGrayTopic);
    }
    if (mPublishImgRaw) {
      mPubRawRgbCamInfo = make_cam_info_pub(mRgbRawTopic);
      mPubRawRgbCamInfoTrans = make_cam_info_trans_pub(mRgbRawTopic);
    }
    if (mPublishImgGray && mPublishImgRaw) {
      mPubRawRgbGrayCamInfo = make_cam_info_pub(mRgbRawGrayTopic);
      mPubRawRgbGrayCamInfoTrans = make_cam_info_trans_pub(mRgbRawGrayTopic);
    }
  }
  if (mPublishImgLeftRight) {
    mPubLeftCamInfo = make_cam_info_pub(mLeftTopic);
    mPubLeftCamInfoTrans = make_cam_info_trans_pub(mLeftTopic);
    mPubRightCamInfo = make_cam_info_pub(mRightTopic);
    mPubRightCamInfoTrans = make_cam_info_trans_pub(mRightTopic);
    if (mPublishImgGray) {
      mPubLeftGrayCamInfo = make_cam_info_pub(mLeftGrayTopic);
      mPubLeftGrayCamInfoTrans = make_cam_info_trans_pub(mLeftGrayTopic);
      mPubRightGrayCamInfo = make_cam_info_pub(mRightGrayTopic);
      mPubRightGrayCamInfoTrans = make_cam_info_trans_pub(mRightGrayTopic);
    }
    if (mPublishImgRaw) {
      mPubRawLeftCamInfo = make_cam_info_pub(mLeftRawTopic);
      mPubRawLeftCamInfoTrans = make_cam_info_trans_pub(mLeftRawTopic);
      mPubRawRightCamInfo = make_cam_info_pub(mRightRawTopic);
      mPubRawRightCamInfoTrans = make_cam_info_trans_pub(mRightRawTopic);
    }
    if (mPublishImgGray && mPublishImgRaw) {
      mPubRawLeftGrayCamInfo = make_cam_info_pub(mLeftRawGrayTopic);
      mPubRawLeftGrayCamInfoTrans = make_cam_info_trans_pub(mLeftRawGrayTopic);
      mPubRawRightGrayCamInfo = make_cam_info_pub(mRightRawGrayTopic);
      mPubRawRightGrayCamInfoTrans = make_cam_info_trans_pub(mRightRawGrayTopic);
    }
  }
  if (mPublishImgRoiMask && (mAutoRoiEnabled || mManualRoiEnabled)) {
    mPubRoiMaskCamInfo = make_cam_info_pub(mRoiMaskTopic);
    mPubRoiMaskCamInfoTrans = make_cam_info_trans_pub(mRoiMaskTopic);
  }
  if (mPublishDepthMap) {
    mPubDepthCamInfo = make_cam_info_pub(mDepthTopic);
    mPubDepthCamInfoTrans = make_cam_info_trans_pub(mDepthTopic);
  }
  if (mPublishDepthImage) {
    mPubDepthImageCamInfo = make_cam_info_pub(mDepthImageTopic);
    mPubDepthImageCamInfoTrans = make_cam_info_trans_pub(mDepthImageTopic);
  }
  if (mPublishConfidence) {
    mPubConfMapCamInfo = make_cam_info_pub(mConfMapTopic);
    mPubConfMapCamInfoTrans = make_cam_info_trans_pub(mConfMapTopic);
  }
  if (mPublishDisparity) {
    mPubDispImgCamInfo = make_cam_info_pub(mDispImgTopic);
    mPubDispImgCamInfoTrans = make_cam_info_trans_pub(mDispImgTopic);
  }
  // <---- Camera Info publishers

  // ----> Other depth-related publishers
  if (!mDepthDisabled) {
    if (mPublishDepthInfo) {
      mPubDepthInfo = create_publisher<zed_msgs::msg::DepthInfoStamped>(
        mDepthInfoTopic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Advertised on topic: " << mPubDepthInfo->get_topic_name());
    }

    // Point cloud and disparity publishers
    if (mPublishDisparity) {
      mPubDisparity = create_publisher<stereo_msgs::msg::DisparityImage>(
        mDisparityTopic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Advertised on topic: " << mPubDisparity->get_topic_name() << "[OBSOLETE]");

      mPubDispMap = create_publisher<stereo_msgs::msg::DisparityImage>(
        mDispMapTopic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(
        get_logger(),
        " * Advertised on topic: " << mPubDispMap->get_topic_name());
    }

    if (mPublishPointcloud) {
#ifdef FOUND_POINT_CLOUD_TRANSPORT
      mPubCloud = point_cloud_transport::create_publisher(
        shared_from_this(), mPointcloudTopic, qos, mPubOpt);
      RCLCPP_INFO_STREAM(get_logger(), " * Advertised on topic: " << mPubCloud.getTopic());
#else
      mPubCloud = create_publisher<sensor_msgs::msg::PointCloud2>(mPointcloudTopic, mQos, mPubOpt);
      RCLCPP_INFO_STREAM(get_logger(), " * Advertised on topic: " << mPubCloud->get_topic_name());
#endif
    }
  }
  // <---- Other depth-related publishers
}

void ZedCamera::getVideoParams()
{
  rclcpp::Parameter paramVal;

  RCLCPP_INFO(get_logger(), "=== VIDEO parameters ===");

  rcl_interfaces::msg::ParameterDescriptor read_only_descriptor;
  read_only_descriptor.read_only = true;

  if (!sl_tools::isZEDX(mCamUserModel)) {
    sl_tools::getParam(
      shared_from_this(), "video.brightness", mCamBrightness,
      mCamBrightness, " * Brightness: ", true, 0, 8);
    sl_tools::getParam(
      shared_from_this(), "video.contrast", mCamContrast,
      mCamContrast, " * Contrast: ", true, 0, 8);
    sl_tools::getParam(
      shared_from_this(), "video.hue", mCamHue, mCamHue,
      " * Hue: ", true, 0, 11);
  }

  sl_tools::getParam(
    shared_from_this(), "video.saturation", mCamSaturation,
    mCamSaturation, " * Saturation: ", true, 0, 8);
  sl_tools::getParam(
    shared_from_this(), "video.sharpness", mCamSharpness,
    mCamSharpness, " * Sharpness: ", true, 0, 8);
  sl_tools::getParam(
    shared_from_this(), "video.gamma", mCamGamma, mCamGamma,
    " * Gamma: ", true, 1, 9);
  sl_tools::getParam(
    shared_from_this(), "video.auto_exposure_gain",
    mCamAutoExpGain, mCamAutoExpGain,
    " * Auto Exposure/Gain: ", true);
  if (mCamAutoExpGain) {
    mTriggerAutoExpGain = true;
  }
  sl_tools::getParam(
    shared_from_this(), "video.exposure", mCamExposure,
    mCamExposure, " * Exposure: ", true, 0, 100);
  sl_tools::getParam(
    shared_from_this(), "video.gain", mCamGain, mCamGain,
    " * Gain: ", true, 0, 100);
  // The white balance is fixed on the ZED X HDR cameras
  if (!sl_tools::isZEDXHDR(mCamUserModel)) {
    sl_tools::getParam(
      shared_from_this(), "video.auto_whitebalance", mCamAutoWB,
      mCamAutoWB, " * Auto White Balance: ", true);
    if (mCamAutoWB) {
      mTriggerAutoWB = true;
    }
    int wb = 42;
    sl_tools::getParam(
      shared_from_this(), "video.whitebalance_temperature", wb,
      wb, " * White Balance Temperature: ", true, 28, 65);
    mCamWBTemp = wb * 100;
  } else {
    mTriggerAutoWB = false;
  }

  // The exposure time range depends on the camera model and its video mode: these limits cover
  // every camera, the range of the open camera is checked by fitExposureTimeToCamera()

  // ZED X HDR cameras: manual exposure time and gains only (analog and
  // digital gain in mdB), the other GMSL settings are not available
  if (sl_tools::isZEDXHDR(mCamUserModel)) {
    sl_tools::getParam(
      shared_from_this(), "video.exposure_time", mGmslExpTime,
      mGmslExpTime, " * Exposure time: ", true, 1, sl_tools::EXPOSURE_TIME_PARAM_MAX);
    sl_tools::getParam(
      shared_from_this(), "video.analog_gain", mGmslAnalogGain,
      mGmslAnalogGain, " * Analog Gain: ", true, 0, 30000);
    sl_tools::getParam(
      shared_from_this(), "video.digital_gain",
      mGmslDigitalGain, mGmslDigitalGain,
      " * Digital Gain: ", true, 0, 5000);
  }

  if (sl_tools::isZEDX(mCamUserModel)) {
    sl_tools::getParam(
      shared_from_this(), "video.exposure_time", mGmslExpTime,
      mGmslExpTime, " * ZED X Exposure time: ", true, 1,
      sl_tools::EXPOSURE_TIME_PARAM_MAX);
    // -1: the camera limit
    sl_tools::getParam(
      shared_from_this(), "video.auto_exposure_time_range_min",
      mGmslAutoExpTimeRangeMin, mGmslAutoExpTimeRangeMin,
      " * ZED X Auto Exp. time range min: ", true, -1, sl_tools::EXPOSURE_TIME_PARAM_MAX);
    sl_tools::getParam(
      shared_from_this(), "video.auto_exposure_time_range_max",
      mGmslAutoExpTimeRangeMax, mGmslAutoExpTimeRangeMax,
      " * ZED X Auto Exp. time range max: ", true, -1, sl_tools::EXPOSURE_TIME_PARAM_MAX);
    sl_tools::getParam(
      shared_from_this(), "video.exposure_compensation",
      mGmslExposureComp, mGmslExposureComp,
      " * ZED X Exposure comp.: ", true, -1, 100);
    sl_tools::getParam(
      shared_from_this(), "video.analog_gain", mGmslAnalogGain,
      mGmslAnalogGain, " * ZED X Analog Gain: ", true, 1000,
      16000);
    sl_tools::getParam(
      shared_from_this(), "video.auto_analog_gain_range_min",
      mGmslAnalogGainRangeMin, mGmslAnalogGainRangeMin,
      " * ZED X Auto Analog Gain range min: ", true, 1000,
      16000);
    sl_tools::getParam(
      shared_from_this(), "video.auto_analog_gain_range_max",
      mGmslAnalogGainRangeMax, mGmslAnalogGainRangeMax,
      " * ZED X Auto Analog Gain range max: ", true, 1000,
      16000);
    sl_tools::getParam(
      shared_from_this(), "video.digital_gain",
      mGmslDigitalGain, mGmslDigitalGain,
      " * ZED X Digital Gain: ", true, 1, 256);
    sl_tools::getParam(
      shared_from_this(), "video.auto_digital_gain_range_min",
      mGmslAutoDigitalGainRangeMin,
      mGmslAutoDigitalGainRangeMin,
      " * ZED X Auto Digital Gain range min: ", true, 1, 256);
    sl_tools::getParam(
      shared_from_this(), "video.auto_digital_gain_range_max",
      mGmslAutoDigitalGainRangeMax,
      mGmslAutoDigitalGainRangeMax,
      " * ZED X Auto Digital Gain range max: ", true, 1, 256);
    sl_tools::getParam(
      shared_from_this(), "video.denoising", mGmslDenoising,
      mGmslDenoising,
      " * ZED X Denoising: ", true, 0, 100);
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
    sl_tools::getParam(
      shared_from_this(), "video.ae_antibanding", mGmslAEAntibanding,
      mGmslAEAntibanding,
      " * ZED X AE Anti-banding (-1=not set,0=OFF,1=AUTO,2=50Hz,3=60Hz): ", true, -1, 3);
#endif
  }
}

void ZedCamera::getDepthParams()
{
  rclcpp::Parameter paramVal;

  rcl_interfaces::msg::ParameterDescriptor read_only_descriptor;
  read_only_descriptor.read_only = true;

  RCLCPP_INFO(get_logger(), "=== DEPTH parameters ===");

  std::string depth_mode_str = sl::toString(mDepthMode).c_str();
  sl_tools::getParam(
    shared_from_this(), "depth.depth_mode", depth_mode_str,
    depth_mode_str);

  // Check for model override syntax: e.g. 'NEURAL_LIGHT:neural_depth_light_5.3.model'
  // Supported separators: ':', ',', ';'
  mDepthModelOverride.clear();
  for (char sep : {':', ',', ';'}) {
    auto pos = depth_mode_str.find(sep);
    if (pos != std::string::npos) {
      mDepthModelOverride = depth_mode_str.substr(pos + 1);
      depth_mode_str = depth_mode_str.substr(0, pos);
      break;
    }
  }

  if (!sl_tools::matchSdkEnum(
      depth_mode_str, sl::DEPTH_MODE::NONE,
      sl::DEPTH_MODE::LAST, mDepthMode))
  {
    mDepthMode = sl::DEPTH_MODE::NEURAL;
    if (sl_tools::toUpper(depth_mode_str) != "NEURAL_LIGHT") {
      RCLCPP_WARN(
        get_logger(),
        "The parameter 'depth.depth_mode' contains a not valid string. "
        "Please check it in 'common_stereo.yaml'.");
      RCLCPP_WARN_STREAM(get_logger(), "Using default value: " << sl::toString(mDepthMode).c_str());
    }
  }

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 54
  // CUSTOM expects the application to provide the depth at every frame: not
  // supported by the ROS 2 Wrapper
  if (mDepthMode == sl::DEPTH_MODE::CUSTOM) {
    mDepthMode = sl::DEPTH_MODE::NEURAL;
    RCLCPP_WARN_STREAM(
      get_logger(),
      "The value 'CUSTOM' of the parameter 'depth.depth_mode' is not supported by the ROS 2 "
      "Wrapper. Using default value: " << sl::toString(mDepthMode).c_str());
  }
#endif

  if (!mDepthModelOverride.empty()) {
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Depth model override: " << mDepthModelOverride);
  }

  if (mDepthMode == sl::DEPTH_MODE::NONE) {
    mDepthDisabled = true;
    mDepthStabilization = 0;
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Depth mode: " << sl::toString(mDepthMode).c_str()
                        << " - DEPTH DISABLED");
  } else {
    mDepthDisabled = false;
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Depth mode: " << sl::toString(mDepthMode).c_str()
                        << " [" << static_cast<int>(mDepthMode)
                        << "]");
  }

  if (!mDepthDisabled) {
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
    sl_tools::getEnumParam(
      shared_from_this(), "depth.depth_precision", "FP16",
      sl::DEPTH_PRECISION::FP16,
      sl::DEPTH_PRECISION::LAST, mDepthPrecision,
      " * Depth precision: ");
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 56
    // Since ZED SDK 5.6 every NEURAL depth mode has an INT8 model, and the ZED SDK
    // itself warns when the depth mode or the GPU cannot use it
    if (mDepthPrecision == sl::DEPTH_PRECISION::INT8 &&
      mDepthMode != sl::DEPTH_MODE::NEURAL)
    {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "'depth.depth_precision' is set to 'INT8', but only 'NEURAL' provides an INT8 model. "
        "The ZED SDK will fall back to 'FP16' with the current 'depth.depth_mode' value: "
          << sl::toString(mDepthMode).c_str());
    }
#endif

    sl_tools::getParam(
      shared_from_this(), "depth.allow_depth_cuda_graph",
      mAllowDepthCudaGraph, mAllowDepthCudaGraph,
      " * Allow depth CUDA Graph: ");
    if (mAllowDepthCudaGraph && !sl_tools::isNeuralDepthMode(mDepthMode)) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "'depth.allow_depth_cuda_graph' is enabled, but the CUDA Graph is only used by the "
        "'NEURAL' depth mode family. It will be ignored with the current 'depth.depth_mode' "
        "value: " << sl::toString(mDepthMode).c_str());
    }
#endif

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
    sl_tools::getEnumParam(
      shared_from_this(), "depth.depth_compute_device", "AUTO",
      sl::DEPTH_COMPUTE_DEVICE::AUTO, sl::DEPTH_COMPUTE_DEVICE::LAST,
      mDepthComputeDevice, " * Depth compute device: ");
    const bool accelerator =
      mDepthComputeDevice == sl::DEPTH_COMPUTE_DEVICE::DLA ||
      mDepthComputeDevice == sl::DEPTH_COMPUTE_DEVICE::PVA;
    if (accelerator && mDepthMode != sl::DEPTH_MODE::NEURAL_LIGHT) {
      // The ZED SDK refuses to open the camera with DLA and another depth mode
      const std::string device = sl::toString(mDepthComputeDevice).c_str();
      RCLCPP_WARN_STREAM(
        get_logger(),
        "'depth.depth_compute_device' is set to '" << device
                                                   << "', which only runs the 'NEURAL_LIGHT' depth mode. "
          "Using 'AUTO' with the current 'depth.depth_mode' value: "
                                                   << sl::toString(mDepthMode).c_str());
      mDepthComputeDevice = sl::DEPTH_COMPUTE_DEVICE::AUTO;
    } else if (accelerator) {
      RCLCPP_INFO(
        get_logger(),
        "   The depth runs on an accelerator at its own precision: 'depth.depth_precision' "
        "is ignored.");
    }
#endif

#if ((ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 51)
    const double default_min_depth = 0.1;
#else
    const double default_min_depth = 0.01;
#endif
    sl_tools::getParam(
      shared_from_this(), "depth.min_depth", mCamMinDepth,
      mCamMinDepth, " * Min depth [m]: ", false,
      default_min_depth, 3.0);
    sl_tools::getParam(
      shared_from_this(), "depth.max_depth", mCamMaxDepth,
      mCamMaxDepth, " * Max depth [m]: ", false, 0.5, 1000.0);

    sl_tools::getParam(
      shared_from_this(), "depth.depth_stabilization",
      mDepthStabilization, mDepthStabilization,
      " * Depth Stabilization: ", false, -1, 100);
    // -1 means use SDK default (mInitParams keeps its constructed default value)

    if (_nitrosDisabled) {
      sl_tools::getParam(
        shared_from_this(), "depth.openni_depth_mode",
        mOpenniDepthMode, mOpenniDepthMode,
        " * OpenNI mode (16bit depth): ");
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      RCLCPP_INFO(get_logger(), " * OpenNI mode (16bit depth): DISABLED with NITROS");
#endif
    }

    sl_tools::getParam(
      shared_from_this(), "depth.point_cloud_freq", mPcPubRate,
      mPcPubRate, "", true, -1.0, static_cast<double>(mCamGrabFrameRate));
    if (mPcPubRate <= 0.0) {
      mPcPubRate = static_cast<double>(mCamGrabFrameRate);
    }
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Point cloud rate [Hz]: " << mPcPubRate);

    std::string out_resol = "COMPACT";
    sl_tools::getParam(
      shared_from_this(), "depth.point_cloud_res", out_resol,
      out_resol);
    if (out_resol == toString(PcRes::PUB)) {
      mPcResolution = PcRes::PUB;
    } else if (out_resol == toString(PcRes::FULL)) {
      mPcResolution = PcRes::FULL;
    } else if (out_resol == toString(PcRes::COMPACT)) {
      mPcResolution = PcRes::COMPACT;
    } else if (out_resol == toString(PcRes::REDUCED)) {
      mPcResolution = PcRes::REDUCED;
    } else {
      RCLCPP_WARN(
        get_logger(),
        "Not valid 'depth.point_cloud_res' value: '%s'. Using default "
        "setting instead.",
        out_resol.c_str());
      out_resol = "COMPACT -> Fix the value in YAML!";
      mPcResolution = PcRes::COMPACT;
    }
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Point cloud resolution: " << out_resol.c_str());

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
    sl_tools::getParam(
      shared_from_this(), "depth.voxel_point_cloud", mVoxelPointCloud,
      mVoxelPointCloud, " * Voxel Point Cloud: ", true);
    {
      double voxel_size_mm = mVoxelParams.voxel_size < 0 ?
        -1.0 : static_cast<double>(mVoxelParams.voxel_size) * 1000.0;
      sl_tools::getParam(
        shared_from_this(), "depth.voxel_size_mm", voxel_size_mm,
        voxel_size_mm, " * Voxel Size [mm]: ", true, -1.0, 10000.0);
      mVoxelParams.voxel_size = voxel_size_mm <= 0 ?
        static_cast<float>(voxel_size_mm) : static_cast<float>(voxel_size_mm / 1000.0);

      std::string voxel_mode = "STEREO_UNCERTAINTY";
      sl_tools::getParam(
        shared_from_this(), "depth.voxel_resolution_mode", voxel_mode,
        voxel_mode);
      if (voxel_mode == "FIXED") {
        mVoxelParams.resolution_mode = sl::VOXELIZATION_MODE::FIXED;
      } else if (voxel_mode == "LINEAR") {
        mVoxelParams.resolution_mode = sl::VOXELIZATION_MODE::LINEAR;
      } else {
        mVoxelParams.resolution_mode = sl::VOXELIZATION_MODE::STEREO_UNCERTAINTY;
      }
      RCLCPP_INFO_STREAM(get_logger(), " * Voxel Resolution Mode: " << voxel_mode);

      double voxel_scale = static_cast<double>(mVoxelParams.resolution_scale);
      sl_tools::getParam(
        shared_from_this(), "depth.voxel_resolution_scale", voxel_scale,
        voxel_scale, " * Voxel Resolution Scale: ", true, 0.01, 3.0);
      mVoxelParams.resolution_scale = static_cast<float>(voxel_scale);
    }
#endif

    sl_tools::getParam(
      shared_from_this(), "depth.depth_confidence", mDepthConf,
      mDepthConf, " * Depth Confidence: ", true, 0, 100);
    sl_tools::getParam(
      shared_from_this(), "depth.depth_texture_conf",
      mDepthTextConf, mDepthTextConf,
      " * Depth Texture Confidence: ", true, 0, 100);
    sl_tools::getParam(
      shared_from_this(), "depth.remove_saturated_areas",
      mRemoveSatAreas, mRemoveSatAreas,
      " * Remove saturated areas: ", true);
    // ------------------------------------------
  }
}

void ZedCamera::fillCamInfo(
  const std::shared_ptr<sl::Camera> & zed,
  const sensor_msgs::msg::CameraInfo::SharedPtr & leftCamInfoMsg,
  const sensor_msgs::msg::CameraInfo::SharedPtr & rightCamInfoMsg,
  const std::string & leftFrameId, const std::string & rightFrameId,
  bool rawParam /*= false*/)
{
  sl::CalibrationParameters zedParam;

  if (rawParam) {
    zedParam = zed->getCameraInformation(mMatResol)
      .camera_configuration.calibration_parameters_raw;
  } else {
    zedParam = zed->getCameraInformation(mMatResol)
      .camera_configuration.calibration_parameters;
  }

  float baseline = zedParam.getCameraBaseline();

  // ----> Distortion models
  // Taken from the model reported by the ZED SDK for these calibration
  // parameters, not guessed from the camera model: the lens decides it.
  sl_tools::fillCamInfoDistortion(zedParam.left_cam, *leftCamInfoMsg);
  sl_tools::fillCamInfoDistortion(zedParam.right_cam, *rightCamInfoMsg);
  // <---- Distortion models

  leftCamInfoMsg->k.fill(0.0);
  rightCamInfoMsg->k.fill(0.0);
  leftCamInfoMsg->k[0] = static_cast<double>(zedParam.left_cam.fx);
  leftCamInfoMsg->k[2] = static_cast<double>(zedParam.left_cam.cx);
  leftCamInfoMsg->k[4] = static_cast<double>(zedParam.left_cam.fy);
  leftCamInfoMsg->k[5] = static_cast<double>(zedParam.left_cam.cy);
  leftCamInfoMsg->k[8] = 1.0;
  rightCamInfoMsg->k[0] = static_cast<double>(zedParam.right_cam.fx);
  rightCamInfoMsg->k[2] = static_cast<double>(zedParam.right_cam.cx);
  rightCamInfoMsg->k[4] = static_cast<double>(zedParam.right_cam.fy);
  rightCamInfoMsg->k[5] = static_cast<double>(zedParam.right_cam.cy);
  rightCamInfoMsg->k[8] = 1.0;
  leftCamInfoMsg->r.fill(0.0);
  rightCamInfoMsg->r.fill(0.0);

  for (size_t i = 0; i < 3; i++) {
    // identity
    rightCamInfoMsg->r[i + i * 3] = 1;
    leftCamInfoMsg->r[i + i * 3] = 1;
  }

  if (rawParam) {
    // ROS frame (X forward, Z up, Y left)
    for (int i = 0; i < 9; i++) {
      rightCamInfoMsg->r[i] =
        zedParam.stereo_transform.getRotationMatrix().r[i];
    }
  }

  leftCamInfoMsg->p.fill(0.0);
  rightCamInfoMsg->p.fill(0.0);
  leftCamInfoMsg->p[0] = static_cast<double>(zedParam.left_cam.fx);
  leftCamInfoMsg->p[2] = static_cast<double>(zedParam.left_cam.cx);
  leftCamInfoMsg->p[5] = static_cast<double>(zedParam.left_cam.fy);
  leftCamInfoMsg->p[6] = static_cast<double>(zedParam.left_cam.cy);
  leftCamInfoMsg->p[10] = 1.0;
  // http://docs.ros.org/api/sensor_msgs/html/msg/CameraInfo.html
  rightCamInfoMsg->p[3] =
    static_cast<double>(-1 * zedParam.left_cam.fx * baseline);
  rightCamInfoMsg->p[0] = static_cast<double>(zedParam.right_cam.fx);
  rightCamInfoMsg->p[2] = static_cast<double>(zedParam.right_cam.cx);
  rightCamInfoMsg->p[5] = static_cast<double>(zedParam.right_cam.fy);
  rightCamInfoMsg->p[6] = static_cast<double>(zedParam.right_cam.cy);
  rightCamInfoMsg->p[10] = 1.0;
  leftCamInfoMsg->width = rightCamInfoMsg->width =
    static_cast<uint32_t>(mMatResol.width);
  leftCamInfoMsg->height = rightCamInfoMsg->height =
    static_cast<uint32_t>(mMatResol.height);
  leftCamInfoMsg->header.frame_id = leftFrameId;
  rightCamInfoMsg->header.frame_id = rightFrameId;
}

bool ZedCamera::areVideoDepthSubscribed()
{
  if (!updateVideoDepthSubscribers()) {
    return false;
  }

  return (
    mRgbSubCount + mRgbRawSubCount + mRgbGraySubCount + mRgbGrayRawSubCount +
    mLeftSubCount + mLeftRawSubCount + mLeftGraySubCount + mLeftGrayRawSubCount +
    mRightSubCount + mRightRawSubCount + mRightGraySubCount + mRightGrayRawSubCount +
    mStereoSubCount + mStereoRawSubCount +
    mDepthSubCount + mDepthImageSubCount + mConfMapSubCount + mDisparitySubCount +
    mDispMapSubCount + mDispImgSubCount + mDepthInfoSubCount
  ) > 0;
}

void ZedCamera::snapshotVideoDepthSubscribers()
{
  mVdFrameSubs.rgb = mRgbSubCount;
  mVdFrameSubs.rgbRaw = mRgbRawSubCount;
  mVdFrameSubs.rgbGray = mRgbGraySubCount;
  mVdFrameSubs.rgbGrayRaw = mRgbGrayRawSubCount;
  mVdFrameSubs.left = mLeftSubCount;
  mVdFrameSubs.leftRaw = mLeftRawSubCount;
  mVdFrameSubs.leftGray = mLeftGraySubCount;
  mVdFrameSubs.leftGrayRaw = mLeftGrayRawSubCount;
  mVdFrameSubs.right = mRightSubCount;
  mVdFrameSubs.rightRaw = mRightRawSubCount;
  mVdFrameSubs.rightGray = mRightGraySubCount;
  mVdFrameSubs.rightGrayRaw = mRightGrayRawSubCount;
  mVdFrameSubs.stereo = mStereoSubCount;
  mVdFrameSubs.stereoRaw = mStereoRawSubCount;
  mVdFrameSubs.depth = mDepthSubCount;
  mVdFrameSubs.depthImage = mDepthImageSubCount;
  mVdFrameSubs.confMap = mConfMapSubCount;
  mVdFrameSubs.disparity = mDisparitySubCount;
  mVdFrameSubs.dispMap = mDispMapSubCount;
  mVdFrameSubs.dispImg = mDispImgSubCount;
  mVdFrameSubs.depthInfo = mDepthInfoSubCount;

  // The ZED SDK returns the depth of an older frame, without error and with the
  // timestamp of this frame, if the grab did not compute the depth: the depth
  // data are published from the next frame
  if (!mGrabDepthComputed) {
    mVdFrameSubs.depth = 0;
    mVdFrameSubs.depthImage = 0;
    mVdFrameSubs.confMap = 0;
    mVdFrameSubs.disparity = 0;
    mVdFrameSubs.dispMap = 0;
    mVdFrameSubs.dispImg = 0;
    mVdFrameSubs.depthInfo = 0;
  }
}

bool ZedCamera::updateVideoDepthSubscribers(bool force)
{
  constexpr auto kSubQueryInterval = std::chrono::milliseconds(200);
  auto now = std::chrono::steady_clock::now();

  if (!force && mVideoDepthSubCountInit &&
    (now - mLastVideoDepthSubCountQuery) < kSubQueryInterval)
  {
    return true;
  }

  mLastVideoDepthSubCountQuery = now;
  mVideoDepthSubCountInit = true;

  mRgbSubCount = 0;
  mRgbRawSubCount = 0;
  mRgbGraySubCount = 0;
  mRgbGrayRawSubCount = 0;
  mLeftSubCount = 0;
  mLeftRawSubCount = 0;
  mLeftGraySubCount = 0;
  mLeftGrayRawSubCount = 0;
  mRightSubCount = 0;
  mRightRawSubCount = 0;
  mRightGraySubCount = 0;
  mRightGrayRawSubCount = 0;
  mStereoSubCount = 0;
  mStereoRawSubCount = 0;
  mDepthSubCount = 0;
  mDepthImageSubCount = 0;
  mConfMapSubCount = 0;
  mDisparitySubCount = 0;
  mDispMapSubCount = 0;
  mDispImgSubCount = 0;
  mDepthInfoSubCount = 0;
  mPcSubCount = 0;

  // Helper to count IPC publisher subscribers (generic lambda for imagePub or adaptedImagePub)
  auto ipc_sub_count = [](const auto & pub) -> size_t {
      return pub ? pub->get_subscription_count() : 0;
    };

  try {
    if (_nitrosDisabled) {
      if (mPublishImgRgb) {
        mRgbSubCount = mPubRgb.getNumSubscribers() + ipc_sub_count(mPubIpcRgb);
        if (mPublishImgRaw) {
          mRgbRawSubCount = mPubRawRgb.getNumSubscribers() + ipc_sub_count(mPubIpcRawRgb);
        }
        if (mPublishImgGray) {
          mRgbGraySubCount = mPubRgbGray.getNumSubscribers() + ipc_sub_count(mPubIpcRgbGray);
          if (mPublishImgRaw) {
            mRgbGrayRawSubCount =
              mPubRawRgbGray.getNumSubscribers() + ipc_sub_count(mPubIpcRawRgbGray);
          }
        }
      }
      if (mPublishImgLeftRight) {
        mLeftSubCount = mPubLeft.getNumSubscribers() + ipc_sub_count(mPubIpcLeft);
        mRightSubCount = mPubRight.getNumSubscribers() + ipc_sub_count(mPubIpcRight);
        if (mPublishImgRaw) {
          mLeftRawSubCount = mPubRawLeft.getNumSubscribers() + ipc_sub_count(mPubIpcRawLeft);
          mRightRawSubCount = mPubRawRight.getNumSubscribers() + ipc_sub_count(mPubIpcRawRight);
        }
        if (mPublishImgGray) {
          mLeftGraySubCount = mPubLeftGray.getNumSubscribers() + ipc_sub_count(mPubIpcLeftGray);
          mRightGraySubCount = mPubRightGray.getNumSubscribers() + ipc_sub_count(mPubIpcRightGray);
          if (mPublishImgRaw) {
            mLeftGrayRawSubCount =
              mPubRawLeftGray.getNumSubscribers() + ipc_sub_count(mPubIpcRawLeftGray);
            mRightGrayRawSubCount =
              mPubRawRightGray.getNumSubscribers() + ipc_sub_count(mPubIpcRawRightGray);
          }
        }
      }
      if (mPublishImgStereo) {
        mStereoSubCount = mPubStereo.getNumSubscribers() + ipc_sub_count(mPubIpcStereo);
        mStereoRawSubCount = mPubRawStereo.getNumSubscribers() + ipc_sub_count(mPubIpcRawStereo);
      }
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      mRgbSubCount = count_subscribers(mRgbTopic) + count_subscribers(mRgbTopic + "/nitros");
      mRgbRawSubCount = count_subscribers(mRgbRawTopic) + count_subscribers(
        mRgbRawTopic + "/nitros");
      mRgbGraySubCount = count_subscribers(mRgbGrayTopic) + count_subscribers(
        mRgbGrayTopic + "/nitros");
      mRgbGrayRawSubCount = count_subscribers(mRgbRawGrayTopic) + count_subscribers(
        mRgbRawGrayTopic + "/nitros");
      mLeftSubCount = count_subscribers(mLeftTopic) + count_subscribers(mLeftTopic + "/nitros");
      mLeftRawSubCount = count_subscribers(mLeftRawTopic) + count_subscribers(
        mLeftRawTopic + "/nitros");
      mLeftGraySubCount = count_subscribers(mLeftGrayTopic) + count_subscribers(
        mLeftGrayTopic + "/nitros");
      mLeftGrayRawSubCount = count_subscribers(mLeftRawGrayTopic) + count_subscribers(
        mLeftRawGrayTopic + "/nitros");
      mRightSubCount = count_subscribers(mRightTopic) + count_subscribers(
        mRightTopic + "/nitros");
      mRightRawSubCount = count_subscribers(mRightRawTopic) + count_subscribers(
        mRightRawTopic + "/nitros");
      mRightGraySubCount = count_subscribers(mRightGrayTopic) + count_subscribers(
        mRightGrayTopic + "/nitros");
      mRightGrayRawSubCount = count_subscribers(mRightRawGrayTopic) + count_subscribers(
        mRightRawGrayTopic + "/nitros");
      mStereoSubCount = count_subscribers(mStereoTopic) + count_subscribers(
        mStereoTopic + "/nitros");
      mStereoRawSubCount = count_subscribers(mStereoRawTopic) + count_subscribers(
        mStereoRawTopic + "/nitros");
#endif
    }

    if (!mDepthDisabled) {
      if (_nitrosDisabled) {
        if (mPublishDepthMap) {
          mDepthSubCount = mPubDepth.getNumSubscribers() + ipc_sub_count(mPubIpcDepth);
        }
        if (mPublishDepthImage) {
          mDepthImageSubCount = mPubDepthImage.getNumSubscribers() +
            ipc_sub_count(mPubIpcDepthImage);
        }
        if (mPublishConfidence) {
          mConfMapSubCount = mPubConfMap.getNumSubscribers() + ipc_sub_count(mPubIpcConfMap);
        }
        if (mPublishDisparity) {
          mDispImgSubCount = mPubDispImg.getNumSubscribers() + ipc_sub_count(mPubIpcDispImg);
        }
      } else {
#ifdef FOUND_ISAAC_ROS_NITROS
        mDepthSubCount = count_subscribers(mDepthTopic) + count_subscribers(
          mDepthTopic + "/nitros");
        mDepthImageSubCount = count_subscribers(mDepthImageTopic) + count_subscribers(
          mDepthImageTopic + "/nitros");
        mConfMapSubCount = count_subscribers(mConfMapTopic) + count_subscribers(
          mConfMapTopic + "/nitros");
        mDispImgSubCount = count_subscribers(mDispImgTopic) + count_subscribers(
          mDispImgTopic + "/nitros");
#endif
      }
      if (mPubDepthInfo) {
        mDepthInfoSubCount = mPubDepthInfo->get_subscription_count();
      }
      if (mPubDisparity) {
        mDisparitySubCount = mPubDisparity->get_subscription_count();
      }
      if (mPubDispMap) {
        mDispMapSubCount = mPubDispMap->get_subscription_count();
      }

#ifdef FOUND_POINT_CLOUD_TRANSPORT
      mPcSubCount = mPubCloud.getNumSubscribers();
#else
      if (mPubCloud) {
        mPcSubCount = mPubCloud->get_subscription_count();
      }
#endif
    }
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_VD(" * [updateVideoDepthSubscribers] Exception while counting subscribers");
    return false;
  }

  return true;
}

bool ZedCamera::isDepthRequired()
{
  // DEBUG_STREAM_COMM( "isDepthRequired called");

  if (mDepthDisabled) {
    DEBUG_STREAM_COMM("Depth not required: depth disabled");
    return false;
  }

  if (!updateVideoDepthSubscribers()) {
    DEBUG_STREAM_VD(" * [isDepthRequired] failed to refresh subscribers, using cached values");
  }

  size_t tot_sub =
    mDepthSubCount + mDepthImageSubCount + mConfMapSubCount + mDisparitySubCount +
    mDispImgSubCount + mDispMapSubCount +
    mPcSubCount +
    mDepthInfoSubCount;

  bool pos_tracking_required = isPosTrackingRequired();
  bool depth_required_for_pos_trk = pos_tracking_required;

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 52
  // With ZED SDK v5.2 we can use Positional Tracking `GEN_3` even if depth is
  // disabled
  depth_required_for_pos_trk = pos_tracking_required &&
    (mPosTrkMode != sl::POSITIONAL_TRACKING_MODE::GEN_3);
#endif

  // Object Detection, Body Tracking and Spatial Mapping are fed by the SDK only
  // on frames grabbed with enable_depth=true: without it, the detection never
  // produces output (is_new stays false forever) and the map stays empty. This
  // is the case whenever nothing else requires depth, e.g. with Positional
  // Tracking GEN_3 (the SDK 5.6 default) and no depth subscribers.
  bool depth_required_for_modules =
    mObjDetRunning || mBodyTrkRunning || mSpatialMappingRunning;

  return tot_sub > 0 || depth_required_for_pos_trk || depth_required_for_modules;
}

void ZedCamera::applyDepthSettings()
{
  if (isDepthRequired()) {
    std::lock_guard<std::mutex> lock(mDynParMutex);
    mRunParams.confidence_threshold =
      mDepthConf;      // Update depth confidence if changed
    mRunParams.texture_confidence_threshold =
      mDepthTextConf;      // Update depth texture confidence if changed
    mRunParams.remove_saturated_areas = mRemoveSatAreas;

    DEBUG_STREAM_COMM("Depth processing enabled");
    mRunParams.enable_depth = true;

  } else {
    DEBUG_STREAM_COMM("Depth processing disabled");
    mRunParams.enable_depth = false;
  }
}

void ZedCamera::switchAutoExpGainOff()
{
  if (mCamAutoExpGain) {
    mCamAutoExpGain = false;
    mAutoExpGainParamStale = true;
  }
}

void ZedCamera::switchAutoWBOff()
{
  if (mCamAutoWB) {
    mCamAutoWB = false;
    mAutoWBParamStale = true;
  }
}

void ZedCamera::syncAutoModeParams()
{
  // Called without mDynParMutex held: set_parameter() runs the parameter callback
  auto sync = [this](std::atomic<bool> & stale, const std::string & name, bool value) {
      if (!stale.exchange(false)) {
        return;
      }
      tMirroringAutoMode = true;
      const auto res = set_parameter(rclcpp::Parameter(name, value));
      tMirroringAutoMode = false;
      DEBUG_STREAM_CTRL(
        "'" << name << "' updated to " << (value ? "true" : "false") << " after a manual value: "
            << (res.successful ? "OK" : res.reason));
    };
  sync(mAutoExpGainParamStale, "video.auto_exposure_gain", mCamAutoExpGain);
  sync(mAutoWBParamStale, "video.auto_whitebalance", mCamAutoWB);

  // A limit of the automatic exposure range set to -1 at runtime: the parameter shows the camera
  // limit in use, as at start
  if (mAutoExpRangeParamStale.exchange(false)) {
    std::vector<rclcpp::Parameter> shown;
    const std::pair<const char *, int> limits[] = {
      {"video.auto_exposure_time_range_min", mGmslAutoExpTimeRangeMin},
      {"video.auto_exposure_time_range_max", mGmslAutoExpTimeRangeMax}};
    for (const auto & limit : limits) {
      // Only a parameter still at -1: a newer value set meanwhile is kept
      if (limit.second > 0 && get_parameter(limit.first).as_int() < 0) {
        shown.emplace_back(limit.first, limit.second);
      }
    }
    if (!shown.empty()) {
      tMirroringAutoMode = true;
      set_parameters(shown);
      tMirroringAutoMode = false;
      DEBUG_STREAM_CTRL("Automatic exposure range parameters updated to the camera limits in use");
    }
  }
}

void ZedCamera::applyVideoSettings()
{
  syncAutoModeParams();

  if (!mSvoMode && mCamSettingsDirty && mFrameCount % 10 == 0) {
    std::lock_guard<std::mutex> lock(mDynParMutex);

    // A new apply cycle (start-up or parameter change): report the refused
    // settings again
    if (mVideoSettingsRetryCount == 0) {
      mVideoSettingsRejected.clear();
    }

    // Assume success; each helper sets this to false if a setting could not
    // be applied to the camera.
    mVideoSettingsApplyOk = true;

    applyAutoExposureGainSettings();
    applyExposureGainSettings();
    if (!sl_tools::isZEDXHDR(mCamRealModel)) {
      applyWhiteBalanceSettings();
    }
    applyBrightnessContrastHueSettings();
    applySaturationSharpnessGammaSettings();
    applyZEDXSettings();

    // Only stop re-applying once every setting has been successfully pushed to
    // the camera. The ZED SDK keeps the last video settings in the camera's
    // volatile memory across open/close, so if we cleared this flag after a
    // failed/skipped apply (e.g. a transient read error at start-up, or USB
    // bandwidth contention when several cameras open at once) the camera would
    // silently keep the values left by the previous application (e.g. ZED
    // Explorer) for the whole session.
    if (mVideoSettingsApplyOk) {
      mCamSettingsDirty = false;
      mVideoSettingsRetryCount = 0;
    } else if (++mVideoSettingsRetryCount >= mVideoSettingsMaxRetries) {
      // Bound the retries so a setting that is genuinely unsupported on this
      // camera model does not keep retrying (and logging) forever.
      RCLCPP_WARN(
        get_logger(),
        "Some video settings could not be applied after %d attempts; "
        "giving up until the next parameter change.",
        mVideoSettingsMaxRetries);
      mCamSettingsDirty = false;
      mVideoSettingsRetryCount = 0;
    }
  }
}

// Helper: robustly enforce a single integer video setting.
bool ZedCamera::applyVideoSetting(sl::VIDEO_SETTINGS setting, int value)
{
  int current = 0;
  sl::ERROR_CODE err = mZed->getCameraSettings(setting, current);

  // Write when we could not read the current value (read failed) OR it differs
  // from the requested one. A failed read must NOT suppress the write:
  // otherwise the configured value would never reach the camera and the stale
  // value persisted from a previous application would remain in effect.
  if (err != sl::ERROR_CODE::SUCCESS || current != value) {
    err = mZed->setCameraSettings(setting, value);
    if (err != sl::ERROR_CODE::SUCCESS) {
      return checkVideoSettingError(setting, err);
    }
    DEBUG_STREAM_CTRL(
      "New setting for " << sl::toString(setting).c_str() << ": " << value);
  }
  return true;
}

bool ZedCamera::checkVideoSettingError(sl::VIDEO_SETTINGS setting, sl::ERROR_CODE err)
{
  if (sl_tools::isVideoSettingRejected(err)) {
    if (!mVideoSettingsRejected.insert(setting).second) {
      return true;  // Already reported in this apply cycle
    }
    if (mSimMode) {
      RCLCPP_INFO_STREAM(
        get_logger(),
        "'" << videoSettingParamName(setting) <<
          "' is not supported by the simulator: not applied.");
    } else {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "'" << videoSettingParamName(setting) << "' not applied ("
            << sl::toString(err).c_str()
            << "): see the ZED SDK message for the reason. It is not retried until "
          "the video parameters change.");
    }
    return true;
  }

  RCLCPP_WARN_STREAM(
    get_logger(),
    "Error setting " << sl::toString(setting).c_str() << ": "
                     << sl::toString(err).c_str());
  return false;
}

// Helper: Auto Exposure/Gain
void ZedCamera::applyAutoExposureGainSettings()
{
  sl::ERROR_CODE err;
  sl::VIDEO_SETTINGS setting;

  if (mTriggerAutoExpGain) {
    setting = sl::VIDEO_SETTINGS::AEC_AGC;
    err = mZed->setCameraSettings(setting, (mCamAutoExpGain ? 1 : 0));
    if (err != sl::ERROR_CODE::SUCCESS) {
      if (checkVideoSettingError(setting, err)) {
        mTriggerAutoExpGain = false;
      } else {
        mVideoSettingsApplyOk = false;
      }
    } else {
      mTriggerAutoExpGain = false;
      DEBUG_STREAM_CTRL(
        "New setting for " << sl::toString(setting).c_str()
                           << ": "
                           << (mCamAutoExpGain ? 1 : 0));
    }
  }
}

// Helper: Exposure and Gain
void ZedCamera::applyExposureGainSettings()
{
  if (!mCamAutoExpGain) {
    mVideoSettingsApplyOk &=
      applyVideoSetting(sl::VIDEO_SETTINGS::EXPOSURE, mCamExposure);
    mVideoSettingsApplyOk &=
      applyVideoSetting(sl::VIDEO_SETTINGS::GAIN, mCamGain);
  }
}

// Helper: White Balance
void ZedCamera::applyWhiteBalanceSettings()
{
  sl::ERROR_CODE err;
  sl::VIDEO_SETTINGS setting;

  if (mTriggerAutoWB) {
    setting = sl::VIDEO_SETTINGS::WHITEBALANCE_AUTO;
    err = mZed->setCameraSettings(setting, (mCamAutoWB ? 1 : 0));
    if (err != sl::ERROR_CODE::SUCCESS) {
      if (checkVideoSettingError(setting, err)) {
        mTriggerAutoWB = false;
      } else {
        mVideoSettingsApplyOk = false;
      }
    } else {
      mTriggerAutoWB = false;
      DEBUG_STREAM_CTRL(
        "New setting for " << sl::toString(setting).c_str()
                           << ": " << (mCamAutoWB ? 1 : 0));
    }
  }

  if (!mCamAutoWB) {
    mVideoSettingsApplyOk &= applyVideoSetting(
      sl::VIDEO_SETTINGS::WHITEBALANCE_TEMPERATURE, mCamWBTemp);
  }
}

// Helper: Brightness, Contrast, Hue (not for ZED X)
void ZedCamera::applyBrightnessContrastHueSettings()
{
  if (!sl_tools::isZEDX(mCamRealModel)) {
    mVideoSettingsApplyOk &=
      applyVideoSetting(sl::VIDEO_SETTINGS::BRIGHTNESS, mCamBrightness);
    mVideoSettingsApplyOk &=
      applyVideoSetting(sl::VIDEO_SETTINGS::CONTRAST, mCamContrast);
    mVideoSettingsApplyOk &=
      applyVideoSetting(sl::VIDEO_SETTINGS::HUE, mCamHue);
  }
}

// Helper: Saturation, Sharpness, Gamma
void ZedCamera::applySaturationSharpnessGammaSettings()
{
  mVideoSettingsApplyOk &=
    applyVideoSetting(sl::VIDEO_SETTINGS::SATURATION, mCamSaturation);
  mVideoSettingsApplyOk &=
    applyVideoSetting(sl::VIDEO_SETTINGS::SHARPNESS, mCamSharpness);
  mVideoSettingsApplyOk &=
    applyVideoSetting(sl::VIDEO_SETTINGS::GAMMA, mCamGamma);
}

// Helper: ZED X specific settings
void ZedCamera::applyZEDXSettings()
{
  if (sl_tools::isZEDXHDR(mCamRealModel)) {
    applyZEDXExposureSettings();
    applyZEDXAnalogDigitalGain();
    return;
  }
  if (!sl_tools::isZEDX(mCamRealModel)) {
    return;
  }

  applyZEDXExposureSettings();
  applyZEDXAutoExposureTimeRange();
  applyZEDXExposureCompensation();
  applyZEDXAnalogDigitalGain();
  applyZEDXAutoAnalogGainRange();
  applyZEDXAutoDigitalGainRange();
  applyZEDXDenoising();
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  applyZEDXAEAntibanding();
#endif
}

void ZedCamera::applyZEDXExposureSettings()
{
  if (!mCamAutoExpGain) {
    mVideoSettingsApplyOk &=
      applyVideoSetting(sl::VIDEO_SETTINGS::EXPOSURE_TIME, mGmslExpTime);
  }
}

void ZedCamera::fitExposureTimeToCamera()
{
  const bool live = !mSvoMode && !mStreamMode && !mSimMode;
  if (!has_parameter("video.exposure_time") ||
    !sl_tools::getExposureTimeRange(*mZed, live, mCamExpTimeLimitMin, mCamExpTimeLimitMax))
  {
    // A bound of -1 is sent as it is: the ZED SDK, or the stream sender, uses the camera limit
    return;
  }
  const int lo = mCamExpTimeLimitMin;
  const int hi = mCamExpTimeLimitMax;
  RCLCPP_INFO_STREAM(
    get_logger(), " * Exposure time range of the camera: [" << lo << ", " << hi << "] us");

  // `warn`: false when the value is not used, so that a default value outside the range of a
  // fast video mode (e.g. 16000 us at 120 fps) is fitted silently
  auto fit = [&](const std::string & name, int & value, int limit, bool warn) {
      if (!has_parameter(name)) {
        return;
      }
      const int configured = value;
      if (sl_tools::fitExposureTime(value, lo, hi, limit) && warn) {
        RCLCPP_WARN_STREAM(
          get_logger(), "'" << name << "' (" << configured
                            << " us) is outside the exposure time range of the camera in its video mode, ["
                            << lo << ", " << hi << "] us: " << value << " us is used.");
      }
      // The parameter shows the value in use (the parameter callback is not set yet)
      set_parameter(rclcpp::Parameter(name, value));
    };
  // The exposure time is used only with the manual exposure
  fit("video.exposure_time", mGmslExpTime, lo, !mCamAutoExpGain);
  fit("video.auto_exposure_time_range_min", mGmslAutoExpTimeRangeMin, lo, true);
  fit("video.auto_exposure_time_range_max", mGmslAutoExpTimeRangeMax, hi, true);
}

void ZedCamera::applyZEDXAutoExposureTimeRange()
{
  // ----> TODO(Walter) Remove this check when fixed in ZED SDK
  if (mCamRealModel == sl::MODEL::VIRTUAL_ZED_X) {
    DEBUG_VD(
      "Auto Digital Gain Range not supported for VIRTUAL_ZED_X model. "
      "Skipping setting.");
    return;
  }
  // <---- TODO(Walter) Remove this check when fixed in ZED SDK

  sl::ERROR_CODE err;
  int value_min, value_max;
  err = mZed->getCameraSettings(
    sl::VIDEO_SETTINGS::AUTO_EXPOSURE_TIME_RANGE,
    value_min, value_max);
  if (err != sl::ERROR_CODE::SUCCESS ||
    value_min != mGmslAutoExpTimeRangeMin ||
    value_max != mGmslAutoExpTimeRangeMax)
  {
    err = mZed->setCameraSettings(
      sl::VIDEO_SETTINGS::AUTO_EXPOSURE_TIME_RANGE,
      mGmslAutoExpTimeRangeMin, mGmslAutoExpTimeRangeMax);
    if (err != sl::ERROR_CODE::SUCCESS) {
      mVideoSettingsApplyOk &=
        checkVideoSettingError(sl::VIDEO_SETTINGS::AUTO_EXPOSURE_TIME_RANGE, err);
    }
  }
}

void ZedCamera::applyZEDXExposureCompensation()
{
  // -1: not set by the node, the camera keeps its current value
  if (!mStreamMode && mGmslExposureComp >= 0) {
    mVideoSettingsApplyOk &= applyVideoSetting(
      sl::VIDEO_SETTINGS::EXPOSURE_COMPENSATION, mGmslExposureComp);
  }
}

void ZedCamera::applyZEDXAnalogDigitalGain()
{
  if (!mCamAutoExpGain) {
    mVideoSettingsApplyOk &=
      applyVideoSetting(sl::VIDEO_SETTINGS::ANALOG_GAIN, mGmslAnalogGain);
    mVideoSettingsApplyOk &=
      applyVideoSetting(sl::VIDEO_SETTINGS::DIGITAL_GAIN, mGmslDigitalGain);
  }
}

void ZedCamera::applyZEDXAutoAnalogGainRange()
{
  // ----> TODO(Walter) Remove this check when fixed in ZED SDK
  if (mCamRealModel == sl::MODEL::VIRTUAL_ZED_X) {
    DEBUG_VD(
      "Auto Analog Gain Range not supported for VIRTUAL_ZED_X model. "
      "Skipping setting.");
    return;
  }
  // <---- TODO(Walter) Remove this check when fixed in ZED SDK

  sl::ERROR_CODE err;
  int value_min, value_max;
  err = mZed->getCameraSettings(
    sl::VIDEO_SETTINGS::AUTO_ANALOG_GAIN_RANGE,
    value_min, value_max);
  if (err != sl::ERROR_CODE::SUCCESS ||
    value_min != mGmslAnalogGainRangeMin ||
    value_max != mGmslAnalogGainRangeMax)
  {
    err = mZed->setCameraSettings(
      sl::VIDEO_SETTINGS::AUTO_ANALOG_GAIN_RANGE,
      mGmslAnalogGainRangeMin,
      mGmslAnalogGainRangeMax);

    if (err != sl::ERROR_CODE::SUCCESS) {
      mVideoSettingsApplyOk &=
        checkVideoSettingError(sl::VIDEO_SETTINGS::AUTO_ANALOG_GAIN_RANGE, err);
    }
  }
}

void ZedCamera::applyZEDXAutoDigitalGainRange()
{
  // ----> TODO(Walter) Remove this check when fixed in ZED SDK
  if (mCamRealModel == sl::MODEL::VIRTUAL_ZED_X) {
    DEBUG_VD(
      "Auto Digital Gain Range not supported for VIRTUAL_ZED_X model. "
      "Skipping setting.");
    return;
  }
  // <---- TODO(Walter) Remove this check when fixed in ZED SDK

  sl::ERROR_CODE err;
  int value_min, value_max;
  err = mZed->getCameraSettings(
    sl::VIDEO_SETTINGS::AUTO_DIGITAL_GAIN_RANGE,
    value_min, value_max);
  if (err != sl::ERROR_CODE::SUCCESS ||
    value_min != mGmslAutoDigitalGainRangeMin ||
    value_max != mGmslAutoDigitalGainRangeMax)
  {
    err = mZed->setCameraSettings(
      sl::VIDEO_SETTINGS::AUTO_DIGITAL_GAIN_RANGE,
      mGmslAutoDigitalGainRangeMin,
      mGmslAutoDigitalGainRangeMax);
    if (err != sl::ERROR_CODE::SUCCESS) {
      mVideoSettingsApplyOk &=
        checkVideoSettingError(sl::VIDEO_SETTINGS::AUTO_DIGITAL_GAIN_RANGE, err);
    }
  }
}

void ZedCamera::applyZEDXDenoising()
{
  if (!mStreamMode) {
    mVideoSettingsApplyOk &=
      applyVideoSetting(sl::VIDEO_SETTINGS::DENOISING, mGmslDenoising);
  }
}

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
void ZedCamera::applyZEDXAEAntibanding()
{
  // -1: not set by the node, the camera keeps its current value
  if (!mStreamMode && mGmslAEAntibanding >= 0) {
    mVideoSettingsApplyOk &=
      applyVideoSetting(sl::VIDEO_SETTINGS::AE_ANTIBANDING, mGmslAEAntibanding);
  }
}

void ZedCamera::readSceneIlluminance()
{
  // Only GMSL2 (ZED X) cameras expose this metric. Leave mSceneIlluminance at
  // -1 on every other model, and when there is no live camera to query, so
  // subscribers can tell "unsupported" from a real reading.
  if (mSvoMode || mSimMode || !sl_tools::isZEDX(mCamRealModel)) {
    return;
  }

  // The scene illuminance is a live measurement, so it must not be tied to the
  // video settings apply cycle: throttle it on the frame counter instead, the
  // same way applyVideoSettings() bounds its own camera queries.
  if (mFrameCount % 10 != 0) {
    return;
  }

  sl::ERROR_CODE err;
  int value = -1;
  err = mZed->getCameraSettings(sl::VIDEO_SETTINGS::SCENE_ILLUMINANCE, value);
  if (err == sl::ERROR_CODE::SUCCESS) {
    mSceneIlluminance = value;
  }
}
#endif

void ZedCamera::processVideoDepth()
{
  DEBUG_VD("=== Process Video/Depth ===");

  // If no subscribers, do not retrieve data
  if (areVideoDepthSubscribed()) {
    DEBUG_VD(" * [processVideoDepth] vd_lock -> defer");
    std::unique_lock<std::mutex> vd_lock(mVdMutex, std::defer_lock);

    DEBUG_VD(" * [processVideoDepth] vd_lock -> try_lock");
    if (vd_lock.try_lock()) {
      // The data of this frame are retrieved and published for these counts
      snapshotVideoDepthSubscribers();

      // Retrieve on GPU the data published with the CUDA transport
      bool gpu = mCudaBufferActive;
#ifdef FOUND_ISAAC_ROS_NITROS
      if (!_nitrosDisabled) {
        gpu = true;
      }
#endif
      retrieveVideoDepth(gpu);

      // Signal Video/Depth thread that new data is ready
      mVdDataReady = true;
      mVdPublishing = true;
      mVdDataReadyCondVar.notify_one();
    } else {
      if (mSyncPubToTs) {
        // Timestamp-sync mode: the publish thread should always be back on
        // the condition variable before the next bucket boundary; losing the
        // boundary frame here means a whole pub window is skipped.
        rclcpp::Clock steady_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(
          get_logger(), steady_clock, 5000.0,
          "Synchronized publishing: images skipped because the previous ones "
          "were still being published. Reduce 'general.pub_frame_rate' if it "
          "happens often.");
      }
      DEBUG_VD(" * [processVideoDepth] vd_lock not locked");
    }
  } else {
    mVdPublishing = false;
    DEBUG_VD(" * [processVideoDepth] No video/depth subscribers");

    // Publish camera infos even if no video/depth subscribers are present, at
    // `general.pub_frame_rate` like the images. This runs at every grab: half a
    // grab period of tolerance keeps the grab jitter from skipping a frame.
    auto now = std::chrono::steady_clock::now();
    double min_period = 0.0;
    if (mVdPubRate > 0.0) {
      min_period = 1.0 / mVdPubRate;
      if (mCamGrabFrameRate > 0) {
        min_period -= 0.5 / mCamGrabFrameRate;
      }
    }
    if (std::chrono::duration<double>(now - mCamInfoLastPub).count() >= min_period) {
      mCamInfoLastPub = now;
      publishCameraInfos();
    }
  }
  DEBUG_VD("=== Process Video/Depth done ===");
}

void ZedCamera::retrieveVideoDepth(bool gpu)
{
  DEBUG_VD(" *** Retrieving Video/Depth Data ***");
  mRgbSubscribed = false;
  bool retrieved_video = false;
  bool retrieved_depth = false;

  DEBUG_STREAM_VD(" *** Retrieving Video Data ***");
  retrieved_video |= retrieveLeftImage(gpu);
  retrieved_video |= retrieveLeftRawImage(gpu);
  retrieved_video |= retrieveRightImage(gpu);
  retrieved_video |= retrieveRightRawImage(gpu);
  retrieved_video |= retrieveLeftGrayImage(gpu);
  retrieved_video |= retrieveLeftRawGrayImage(gpu);
  retrieved_video |= retrieveRightGrayImage(gpu);
  retrieved_video |= retrieveRightRawGrayImage(gpu);

  if (retrieved_video) {
    DEBUG_STREAM_VD(" *** Video Data retrieved ***");
  }

  DEBUG_STREAM_VD(" *** Retrieving Depth Data ***");
  retrieved_depth |= retrieveDepthMap(gpu);
  retrieved_depth |= retrieveDepthImage(gpu);
  retrieved_depth |= retrieveConfidence(gpu);
  retrieved_depth |= retrieveDisparityMap();
  retrieved_depth |= retrieveDepthInfo();

  if (retrieved_depth) {
    DEBUG_STREAM_VD(" *** Depth Data retrieved ***");
  }

  if (retrieved_video || retrieved_depth) {
    mSdkGrabTS = getFrameSdkTimestamp();
    // Note: with 'IMAGE_CENTER_OF_EXPOSURE' this latency includes half an exposure
    // more than with 'IMAGE', since the reference sits earlier in the frame.
    auto now = mZed->getTimestamp(sl::TIME_REFERENCE::CURRENT);
    DEBUG_STREAM_VD(
      " * Video/Depth Latency: " << static_cast<double>(now - mSdkGrabTS) * 1e-9 << " sec");
  }

  DEBUG_VD(" *** Retrieving Video/Depth Data DONE ***");
}

// Helper functions for retrieveVideoDepth()

bool ZedCamera::retrieveLeftImage(bool gpu)
{
  if (mVdFrameSubs.rgb + mVdFrameSubs.left + mVdFrameSubs.stereo > 0) {
    DEBUG_VD(" * Retrieving Left image");
    bool ok = sl::ERROR_CODE::SUCCESS ==
      mZed->retrieveImage(
      mMatLeft,
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
      m24bitMode ? sl::VIEW::LEFT_BGR : sl::VIEW::LEFT_BGRA,
#else
      sl::VIEW::LEFT,
#endif
      gpu ? sl::MEM::GPU : sl::MEM::CPU, mMatResol);
    if (ok) {
      mRgbSubscribed = true;
      DEBUG_STREAM_VD(" * Left image retrieved into " << (gpu ? "GPU" : "CPU") << " memory");
    }
    return ok;
  }
  return false;
}

bool ZedCamera::retrieveLeftRawImage(bool gpu)
{
  if (mVdFrameSubs.rgbRaw + mVdFrameSubs.leftRaw + mVdFrameSubs.stereoRaw > 0) {
    DEBUG_VD(" * Retrieving Left raw image");
    bool ok = sl::ERROR_CODE::SUCCESS ==
      mZed->retrieveImage(
      mMatLeftRaw,
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
      m24bitMode ? sl::VIEW::LEFT_UNRECTIFIED_BGR : sl::VIEW::LEFT_UNRECTIFIED_BGRA,
#else
      sl::VIEW::LEFT_UNRECTIFIED,
#endif
      gpu ? sl::MEM::GPU : sl::MEM::CPU, mMatResol);
    if (ok) {
      DEBUG_STREAM_VD(" * Left raw image retrieved into " << (gpu ? "GPU" : "CPU") << " memory");
    }
    return ok;
  }
  return false;
}

bool ZedCamera::retrieveRightImage(bool gpu)
{
  if (mVdFrameSubs.right + mVdFrameSubs.stereo > 0) {
    DEBUG_VD(" * Retrieving Right image");
    bool ok = sl::ERROR_CODE::SUCCESS ==
      mZed->retrieveImage(
      mMatRight,
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
      m24bitMode ? sl::VIEW::RIGHT_BGR : sl::VIEW::RIGHT_BGRA,
#else
      sl::VIEW::RIGHT,
#endif
      gpu ? sl::MEM::GPU : sl::MEM::CPU, mMatResol);
    if (ok) {
      DEBUG_STREAM_VD(" * Right image retrieved into " << (gpu ? "GPU" : "CPU") << " memory");
    }
    return ok;
  }
  return false;
}

bool ZedCamera::retrieveRightRawImage(bool gpu)
{
  if (mVdFrameSubs.rightRaw + mVdFrameSubs.stereoRaw > 0) {
    DEBUG_VD(" * Retrieving Right raw image");
    bool ok = sl::ERROR_CODE::SUCCESS ==
      mZed->retrieveImage(
      mMatRightRaw,
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
      m24bitMode ? sl::VIEW::RIGHT_UNRECTIFIED_BGR : sl::VIEW::RIGHT_UNRECTIFIED_BGRA,
#else
      sl::VIEW::RIGHT_UNRECTIFIED,
#endif
      gpu ? sl::MEM::GPU : sl::MEM::CPU, mMatResol);
    if (ok) {
      DEBUG_STREAM_VD(" * Right raw image retrieved into " << (gpu ? "GPU" : "CPU") << " memory");
    }
    return ok;
  }
  return false;
}

bool ZedCamera::retrieveLeftGrayImage(bool gpu)
{
  if (mVdFrameSubs.rgbGray + mVdFrameSubs.leftGray > 0) {
    DEBUG_VD(" * Retrieving Left gray image");
    bool ok = sl::ERROR_CODE::SUCCESS ==
      mZed->retrieveImage(
      mMatLeftGray, sl::VIEW::LEFT_GRAY,
      gpu ? sl::MEM::GPU : sl::MEM::CPU, mMatResol);
    if (ok) {
      DEBUG_STREAM_VD(" * Left gray image retrieved into " << (gpu ? "GPU" : "CPU") << " memory");
    }
    return ok;
  }
  return false;
}

bool ZedCamera::retrieveLeftRawGrayImage(bool gpu)
{
  if (mVdFrameSubs.rgbGrayRaw + mVdFrameSubs.leftGrayRaw > 0) {
    DEBUG_VD(" * Retrieving Left gray raw image");
    bool ok = sl::ERROR_CODE::SUCCESS ==
      mZed->retrieveImage(
      mMatLeftRawGray, sl::VIEW::LEFT_UNRECTIFIED_GRAY,
      gpu ? sl::MEM::GPU : sl::MEM::CPU, mMatResol);
    if (ok) {
      DEBUG_STREAM_VD(
        " * Left gray raw image retrieved into " << (gpu ? "GPU" : "CPU") <<
          " memory");
    }
    return ok;
  }
  return false;
}

bool ZedCamera::retrieveRightGrayImage(bool gpu)
{
  if (mVdFrameSubs.rightGray > 0) {
    DEBUG_VD(" * Retrieving Right gray image");
    bool ok = sl::ERROR_CODE::SUCCESS ==
      mZed->retrieveImage(
      mMatRightGray, sl::VIEW::RIGHT_GRAY,
      gpu ? sl::MEM::GPU : sl::MEM::CPU, mMatResol);
    if (ok) {
      DEBUG_STREAM_VD(" * Right gray image retrieved into " << (gpu ? "GPU" : "CPU") << " memory");
    }
    return ok;
  }
  return false;
}

bool ZedCamera::retrieveRightRawGrayImage(bool gpu)
{
  if (mVdFrameSubs.rightGrayRaw > 0) {
    DEBUG_VD(" * Retrieving Right gray raw image");
    bool ok = sl::ERROR_CODE::SUCCESS ==
      mZed->retrieveImage(
      mMatRightRawGray, sl::VIEW::RIGHT_UNRECTIFIED_GRAY,
      gpu ? sl::MEM::GPU : sl::MEM::CPU, mMatResol);
    if (ok) {
      DEBUG_STREAM_VD(
        " * Right gray raw image retrieved into " << (gpu ? "GPU" : "CPU") << " memory");
    }
    return ok;
  }
  return false;
}

bool ZedCamera::retrieveDepthMap(bool gpu)
{
  if (mVdFrameSubs.depth > 0 || mVdFrameSubs.depthInfo > 0) {
    DEBUG_STREAM_VD(" * Retrieving Depth Map");
    bool ok = sl::ERROR_CODE::SUCCESS ==
      mZed->retrieveMeasure(
      mMatDepth, sl::MEASURE::DEPTH,
      gpu ? sl::MEM::GPU : sl::MEM::CPU, mMatResol);
    if (ok) {
      DEBUG_STREAM_VD(" * Depth map retrieved into " << (gpu ? "GPU" : "CPU") << " memory");
    }
    return ok;
  }
  return false;
}

bool ZedCamera::retrieveDepthImage(bool gpu)
{
  if (mVdFrameSubs.depthImage > 0) {
    DEBUG_STREAM_VD(" * Retrieving Depth image");
    bool ok = sl::ERROR_CODE::SUCCESS ==
      mZed->retrieveImage(
      mMatDepthImage,
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 51
      m24bitMode ? sl::VIEW::DEPTH_BGR : sl::VIEW::DEPTH_BGRA,
#else
      sl::VIEW::DEPTH,
#endif
      gpu ? sl::MEM::GPU : sl::MEM::CPU, mMatResol);
    if (ok) {
      DEBUG_STREAM_VD(
        " * Depth image retrieved into " << (gpu ? "GPU" : "CPU") << " memory");
    }
    return ok;
  }
  return false;
}

bool ZedCamera::retrieveDisparityMap()
{
  if (mVdFrameSubs.disparity > 0 || mVdFrameSubs.dispMap > 0 || mVdFrameSubs.dispImg > 0) {
    DEBUG_STREAM_VD(" * Retrieving Disparity Map");
    bool ok = sl::ERROR_CODE::SUCCESS ==
      mZed->retrieveMeasure(
      mMatDispMap, sl::MEASURE::DISPARITY,
      sl::MEM::CPU, mMatResol);
    if (ok) {
      DEBUG_VD(" * Disparity map retrieved");
    }
    return ok;
  }
  return false;
}

bool ZedCamera::retrieveConfidence(bool gpu)
{
  if (mVdFrameSubs.confMap > 0) {
    DEBUG_STREAM_VD(" * Retrieving Confidence");
    bool ok = sl::ERROR_CODE::SUCCESS ==
      mZed->retrieveMeasure(
      mMatConf, sl::MEASURE::CONFIDENCE,
      gpu ? sl::MEM::GPU : sl::MEM::CPU, mMatResol);
    if (ok) {
      DEBUG_STREAM_VD(" * Confidence map retrieved into " << (gpu ? "GPU" : "CPU") << " memory");
    }
    return ok;
  }
  return false;
}

bool ZedCamera::retrieveDepthInfo()
{
  if (mVdFrameSubs.depthInfo > 0) {
    bool ok = sl::ERROR_CODE::SUCCESS ==
      mZed->getCurrentMinMaxDepth(mMinDepth, mMaxDepth);
    if (ok) {
      DEBUG_VD(" * Depth info retrieved");
    }
    return ok;
  }
  return false;
}

void ZedCamera::publishVideoDepth(rclcpp::Time & out_pub_ts)
{
  DEBUG_VD("=== Publish Video and Depth topics === ");
  sl_tools::StopWatch vdElabTimer(get_clock());

  checkRgbDepthSync();

  vdElabTimer.tic();
  rclcpp::Time timeStamp;

  if (!checkGrabAndUpdateTimestamp(timeStamp)) {
    return;
  }

  publishLeftAndRgbImages(timeStamp);
  publishLeftRawAndRgbRawImages(timeStamp);
  publishLeftGrayAndRgbGrayImages(timeStamp);
  publishLeftRawGrayAndRgbRawGrayImages(timeStamp);
  publishRightImages(timeStamp);
  publishRightRawImages(timeStamp);
  publishRightGrayImages(timeStamp);
  publishRightRawGrayImages(timeStamp);
  publishStereoImages(timeStamp);
  publishStereoRawImages(timeStamp);
  publishDepthImage(timeStamp);
  publishDepthColorImage(timeStamp);
  publishConfidenceMap(timeStamp);
  publishDisparity(timeStamp);
  publishDepthInfo(timeStamp);


  mVideoDepthElabMean_sec->addValue(vdElabTimer.toc());

  out_pub_ts = timeStamp;

  DEBUG_VD("=== Video and Depth topics published === ");
}

// Helper functions for publishVideoDepth

void ZedCamera::checkRgbDepthSync()
{
  sl::Timestamp ts_rgb = 0;
  sl::Timestamp ts_depth = 0;

  if (mRgbSubscribed && (mVdFrameSubs.depth > 0 || mVdFrameSubs.depthInfo > 0)) {
    ts_rgb = mMatLeft.timestamp;
    ts_depth = mMatDepth.timestamp;

    if (mRgbSubscribed &&
      (ts_rgb.data_ns != 0 && (ts_depth.data_ns != ts_rgb.data_ns)))
    {
      RCLCPP_WARN_STREAM(
        get_logger(),
        " !!!!! DEPTH/RGB ASYNC !!!!! - Delta: "
          << 1e-9 * static_cast<double>(ts_depth - ts_rgb)
          << " sec");
      RCLCPP_WARN(
        get_logger(),
        " NOTE: this should never happen, please contact the node "
        "maintainer in case you get this warning.");
    }
  }
}

bool ZedCamera::checkGrabAndUpdateTimestamp(rclcpp::Time & out_pub_ts)
{
  if (mSdkGrabTS.getNanoseconds() == mLastTs_grab.getNanoseconds()) {
    out_pub_ts = TIMEZERO_ROS;
    DEBUG_VD(" * publishVideoDepth: ignoring not update data");
    DEBUG_STREAM_VD(
      " * Latest Ts: " << mLastTs_grab.getNanoseconds() << " - New Ts: " <<
        mSdkGrabTS.getNanoseconds());
    return false;
  }

  if (mSdkGrabTS.data_ns != 0) {
    if (!mSvoMode) {
      double period_sec =
        static_cast<double>(mSdkGrabTS.data_ns - mLastTs_grab.data_ns) / 1e9;
      DEBUG_STREAM_VD(
        " * VIDEO/DEPTH PUB LAST PERIOD: "
          << period_sec << " sec @" << 1. / period_sec << " Hz / Expected: " << 1. / mVdPubRate <<
          " sec @" << mVdPubRate <<
          " Hz");

      mVideoDepthPeriodMean_sec->addValue(period_sec);
      DEBUG_STREAM_VD(
        " * VIDEO/DEPTH PUB MEAN PERIOD: "
          << mVideoDepthPeriodMean_sec->getAvg() << " sec @"
          << 1. / mVideoDepthPeriodMean_sec->getAvg() << " Hz / Expected: " << 1. / mVdPubRate <<
          " sec @" << mVdPubRate <<
          " Hz");
      mLastTs_grab = mSdkGrabTS;
    }
  }

  if (mSvoMode) {
    out_pub_ts = mUsePubTimestamps ? get_clock()->now() : mFrameTimestamp;
  } else if (mSimMode) {
    if (mUseSimTime) {
      out_pub_ts = get_clock()->now();
    } else {
      out_pub_ts = mUsePubTimestamps ? get_clock()->now() :
        sl_tools::slTime2Ros(mZed->getTimestamp(sl::TIME_REFERENCE::IMAGE));
    }
  } else {
    out_pub_ts = mUsePubTimestamps ? get_clock()->now() : sl_tools::slTime2Ros(
      mSdkGrabTS,
      get_clock()->get_clock_type());
  }
  return true;
}

void ZedCamera::publishLeftAndRgbImages(const rclcpp::Time & t)
{
  if (mVdFrameSubs.left > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.left: " << mVdFrameSubs.left);

    if (_nitrosDisabled) {
      publishImageWithInfo(
        mMatLeft, mPubIpcLeft, mPubLeft, mPubLeftCamInfo, mPubLeftCamInfoTrans,
        mLeftCamInfoMsg, mLeftCamOptFrameId, t);
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      publishImageWithInfo(
        mMatLeft, mNitrosPubLeft, mPubLeftCamInfo, mPubLeftCamInfoTrans, mLeftCamInfoMsg,
        mLeftCamOptFrameId, t);
#endif
    }
  } else {
    publishCameraInfo(mPubLeftCamInfo, mLeftCamInfoMsg, t);
    publishCameraInfo(mPubLeftCamInfoTrans, mLeftCamInfoMsg, t);
  }

  if (mVdFrameSubs.rgb > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.rgb: " << mVdFrameSubs.rgb);

    if (_nitrosDisabled) {
      publishImageWithInfo(
        mMatLeft, mPubIpcRgb, mPubRgb, mPubRgbCamInfo, mPubRgbCamInfoTrans, mLeftCamInfoMsg,
        mLeftCamOptFrameId, t);
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      publishImageWithInfo(
        mMatLeft, mNitrosPubRgb, mPubRgbCamInfo, mPubRgbCamInfoTrans, mLeftCamInfoMsg,
        mLeftCamOptFrameId, t);
#endif
    }
  } else {
    publishCameraInfo(mPubRgbCamInfo, mLeftCamInfoMsg, t);
    publishCameraInfo(mPubRgbCamInfoTrans, mLeftCamInfoMsg, t);
  }
}

void ZedCamera::publishLeftRawAndRgbRawImages(const rclcpp::Time & t)
{
  if (mVdFrameSubs.leftRaw > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.leftRaw: " << mVdFrameSubs.leftRaw);
    if (_nitrosDisabled) {
      publishImageWithInfo(
        mMatLeftRaw, mPubIpcRawLeft, mPubRawLeft,
        mPubRawLeftCamInfo, mPubRawLeftCamInfoTrans,
        mLeftCamInfoRawMsg, mLeftCamOptFrameId, t);
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      publishImageWithInfo(
        mMatLeftRaw, mNitrosPubRawLeft, mPubRawLeftCamInfo, mPubRawLeftCamInfoTrans,
        mLeftCamInfoRawMsg, mLeftCamOptFrameId, t);
#endif
    }
  } else {
    publishCameraInfo(mPubRawLeftCamInfo, mLeftCamInfoRawMsg, t);
    publishCameraInfo(mPubRawLeftCamInfoTrans, mLeftCamInfoRawMsg, t);
  }

  if (mVdFrameSubs.rgbRaw > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.rgbRaw: " << mVdFrameSubs.rgbRaw);
    if (_nitrosDisabled) {
      publishImageWithInfo(
        mMatLeftRaw, mPubIpcRawRgb, mPubRawRgb, mPubRawRgbCamInfo, mPubRawRgbCamInfoTrans,
        mLeftCamInfoRawMsg, mLeftCamOptFrameId, t);
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      publishImageWithInfo(
        mMatLeftRaw, mNitrosPubRawRgb, mPubRawRgbCamInfo, mPubRawRgbCamInfoTrans,
        mLeftCamInfoRawMsg, mLeftCamOptFrameId, t);
#endif
    }
  } else {
    publishCameraInfo(mPubRawRgbCamInfo, mLeftCamInfoRawMsg, t);
    publishCameraInfo(mPubRawRgbCamInfoTrans, mLeftCamInfoRawMsg, t);
  }
}

void ZedCamera::publishLeftGrayAndRgbGrayImages(const rclcpp::Time & t)
{
  if (mVdFrameSubs.leftGray > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.leftGray: " << mVdFrameSubs.leftGray);

    if (_nitrosDisabled) {
      publishImageWithInfo(
        mMatLeftGray, mPubIpcLeftGray, mPubLeftGray,
        mPubLeftGrayCamInfo, mPubLeftGrayCamInfoTrans,
        mLeftCamInfoMsg, mLeftCamOptFrameId, t);
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      publishImageWithInfo(
        mMatLeftGray, mNitrosPubLeftGray, mPubLeftGrayCamInfo, mPubLeftGrayCamInfoTrans,
        mLeftCamInfoMsg, mLeftCamOptFrameId, t);
#endif
    }
  } else {
    publishCameraInfo(mPubLeftGrayCamInfo, mLeftCamInfoMsg, t);
    publishCameraInfo(mPubLeftGrayCamInfoTrans, mLeftCamInfoMsg, t);
  }

  if (mVdFrameSubs.rgbGray > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.rgbGray: " << mVdFrameSubs.rgbGray);
    if (_nitrosDisabled) {
      publishImageWithInfo(
        mMatLeftGray, mPubIpcRgbGray, mPubRgbGray,
        mPubRgbGrayCamInfo, mPubRgbGrayCamInfoTrans,
        mLeftCamInfoMsg, mLeftCamOptFrameId, t);
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      publishImageWithInfo(
        mMatLeftGray, mNitrosPubRgbGray, mPubRgbGrayCamInfo, mPubRgbGrayCamInfoTrans,
        mLeftCamInfoMsg, mLeftCamOptFrameId, t);
#endif
    }
  } else {
    publishCameraInfo(mPubRgbGrayCamInfo, mLeftCamInfoMsg, t);
    publishCameraInfo(mPubRgbGrayCamInfoTrans, mLeftCamInfoMsg, t);
  }
}

void ZedCamera::publishLeftRawGrayAndRgbRawGrayImages(const rclcpp::Time & t)
{
  if (mVdFrameSubs.leftGrayRaw > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.leftGrayRaw: " << mVdFrameSubs.leftGrayRaw);
    if (_nitrosDisabled) {
      publishImageWithInfo(
        mMatLeftRawGray, mPubIpcRawLeftGray, mPubRawLeftGray,
        mPubRawLeftGrayCamInfo, mPubRawLeftGrayCamInfoTrans,
        mLeftCamInfoRawMsg, mLeftCamOptFrameId, t);
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      publishImageWithInfo(
        mMatLeftRawGray, mNitrosPubRawLeftGray, mPubRawLeftGrayCamInfo, mPubRawLeftGrayCamInfoTrans,
        mLeftCamInfoRawMsg, mLeftCamOptFrameId, t);
#endif
    }
  } else {
    publishCameraInfo(mPubRawLeftGrayCamInfo, mLeftCamInfoRawMsg, t);
    publishCameraInfo(mPubRawLeftGrayCamInfoTrans, mLeftCamInfoRawMsg, t);
  }

  if (mVdFrameSubs.rgbGrayRaw > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.rgbGrayRaw: " << mVdFrameSubs.rgbGrayRaw);
    if (_nitrosDisabled) {
      publishImageWithInfo(
        mMatLeftRawGray, mPubIpcRawRgbGray, mPubRawRgbGray,
        mPubRawRgbGrayCamInfo, mPubRawRgbGrayCamInfoTrans,
        mLeftCamInfoRawMsg, mLeftCamOptFrameId, t);
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      publishImageWithInfo(
        mMatLeftRawGray, mNitrosPubRawRgbGray, mPubRawRgbGrayCamInfo, mPubRawRgbGrayCamInfoTrans,
        mLeftCamInfoRawMsg, mLeftCamOptFrameId, t);
#endif
    }
  } else {
    publishCameraInfo(mPubRawRgbGrayCamInfo, mLeftCamInfoRawMsg, t);
    publishCameraInfo(mPubRawRgbGrayCamInfoTrans, mLeftCamInfoRawMsg, t);
  }
}

void ZedCamera::publishRightImages(const rclcpp::Time & t)
{
  if (mVdFrameSubs.right > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.right: " << mVdFrameSubs.right);
    if (_nitrosDisabled) {
      publishImageWithInfo(
        mMatRight, mPubIpcRight, mPubRight, mPubRightCamInfo, mPubRightCamInfoTrans,
        mRightCamInfoMsg, mRightCamOptFrameId, t);
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      publishImageWithInfo(
        mMatRight, mNitrosPubRight, mPubRightCamInfo, mPubRightCamInfoTrans,
        mRightCamInfoMsg, mRightCamOptFrameId, t);
#endif
    }
  } else {
    publishCameraInfo(mPubRightCamInfo, mRightCamInfoMsg, t);
    publishCameraInfo(mPubRightCamInfoTrans, mRightCamInfoMsg, t);
  }
}

void ZedCamera::publishRightRawImages(const rclcpp::Time & t)
{
  if (mVdFrameSubs.rightRaw > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.rightRaw: " << mVdFrameSubs.rightRaw);
    if (_nitrosDisabled) {
      publishImageWithInfo(
        mMatRightRaw, mPubIpcRawRight, mPubRawRight,
        mPubRawRightCamInfo, mPubRawRightCamInfoTrans,
        mRightCamInfoRawMsg, mRightCamOptFrameId, t);
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      publishImageWithInfo(
        mMatRightRaw, mNitrosPubRawRight, mPubRawRightCamInfo, mPubRawRightCamInfoTrans,
        mRightCamInfoRawMsg, mRightCamOptFrameId, t);
#endif
    }
  } else {
    publishCameraInfo(mPubRawRightCamInfo, mRightCamInfoRawMsg, t);
    publishCameraInfo(mPubRawRightCamInfoTrans, mRightCamInfoRawMsg, t);
  }
}

void ZedCamera::publishRightGrayImages(const rclcpp::Time & t)
{
  if (mVdFrameSubs.rightGray > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.rightGray: " << mVdFrameSubs.rightGray);
    if (_nitrosDisabled) {
      publishImageWithInfo(
        mMatRightGray, mPubIpcRightGray, mPubRightGray,
        mPubRightGrayCamInfo, mPubRightGrayCamInfoTrans,
        mRightCamInfoMsg, mRightCamOptFrameId, t);
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      publishImageWithInfo(
        mMatRightGray, mNitrosPubRightGray, mPubRightGrayCamInfo, mPubRightGrayCamInfoTrans,
        mRightCamInfoMsg, mRightCamOptFrameId, t);
#endif
    }
  } else {
    publishCameraInfo(mPubRightGrayCamInfo, mRightCamInfoMsg, t);
    publishCameraInfo(mPubRightGrayCamInfoTrans, mRightCamInfoMsg, t);
  }
}

void ZedCamera::publishRightRawGrayImages(const rclcpp::Time & t)
{
  if (mVdFrameSubs.rightGrayRaw > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.rightGrayRaw: " << mVdFrameSubs.rightGrayRaw);
    if (_nitrosDisabled) {
      publishImageWithInfo(
        mMatRightRawGray, mPubIpcRawRightGray, mPubRawRightGray,
        mPubRawRightGrayCamInfo, mPubRawRightGrayCamInfoTrans,
        mRightCamInfoRawMsg, mRightCamOptFrameId, t);
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      publishImageWithInfo(
        mMatRightRawGray, mNitrosPubRawRightGray, mPubRawRightGrayCamInfo,
        mPubRawRightGrayCamInfoTrans,
        mRightCamInfoRawMsg, mRightCamOptFrameId, t);
#endif
    }
  } else {
    publishCameraInfo(mPubRawRightGrayCamInfo, mRightCamInfoRawMsg, t);
    publishCameraInfo(mPubRawRightGrayCamInfoTrans, mRightCamInfoRawMsg, t);
  }
}

void ZedCamera::publishStereoImages(const rclcpp::Time & t)
{
  if (mVdFrameSubs.stereo > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.stereo: " << mVdFrameSubs.stereo);
    if (mMatLeft.getMemoryType() == sl::MEM::GPU) {
      publishGpuStereoImages(mMatLeft, mMatRight, mPubIpcStereo, mPubStereo, t);
      return;
    }
    auto combined = sl_tools::imagesToROSmsg(
      mMatLeft, mMatRight, mCenterFrameId, t, mUsePubTimestamps);
    DEBUG_STREAM_VD(" * Publishing SIDE-BY-SIDE message");
    try {
      // TypeAdapter publisher handles raw + zero-copy
      // Compression only (raw plugin disabled via enable_pub_plugins)
      const bool it_sub = mPubStereo.getNumSubscribers() > 0;
      if (mPubIpcStereo && mPubIpcStereo->get_subscription_count() > 0) {
        // Copied only when the compression publisher also needs the message
        mPubIpcStereo->publish(
          it_sub ? std::make_unique<sensor_msgs::msg::Image>(*combined) : std::move(combined));
      }
      if (it_sub) {
        mPubStereo.publish(std::move(combined));
      }
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM(" * Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM(" * Message publishing generic exception: ");
    }
  }
}

void ZedCamera::publishStereoRawImages(const rclcpp::Time & t)
{
  if (mVdFrameSubs.stereoRaw > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.stereoRaw: " << mVdFrameSubs.stereoRaw);
    if (mMatLeftRaw.getMemoryType() == sl::MEM::GPU) {
      publishGpuStereoImages(mMatLeftRaw, mMatRightRaw, mPubIpcRawStereo, mPubRawStereo, t);
      return;
    }
    auto combined = sl_tools::imagesToROSmsg(
      mMatLeftRaw, mMatRightRaw, mCenterFrameId, t, mUsePubTimestamps);
    DEBUG_STREAM_VD(" * Publishing SIDE-BY-SIDE RAW message");
    try {
      // TypeAdapter publisher handles raw + zero-copy
      // Compression only (raw plugin disabled via enable_pub_plugins)
      const bool it_sub = mPubRawStereo.getNumSubscribers() > 0;
      if (mPubIpcRawStereo && mPubIpcRawStereo->get_subscription_count() > 0) {
        // Copied only when the compression publisher also needs the message
        mPubIpcRawStereo->publish(
          it_sub ? std::make_unique<sensor_msgs::msg::Image>(*combined) : std::move(combined));
      }
      if (it_sub) {
        mPubRawStereo.publish(std::move(combined));
      }
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM(" * Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM(" * Message publishing generic exception: ");
    }
  }
}

void ZedCamera::publishDepthImage(const rclcpp::Time & t)
{
  if (mVdFrameSubs.depth > 0) {
    publishDepthMapWithInfo(mMatDepth, t);
  } else {
    publishCameraInfo(mPubDepthCamInfo, mLeftCamInfoMsg, t);
    publishCameraInfo(mPubDepthCamInfoTrans, mLeftCamInfoMsg, t);
  }
}

void ZedCamera::publishDepthColorImage(const rclcpp::Time & t)
{
  if (mVdFrameSubs.depthImage > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.depthImage: " << mVdFrameSubs.depthImage);

    if (_nitrosDisabled) {
      publishImageWithInfo(
        mMatDepthImage, mPubIpcDepthImage, mPubDepthImage, mPubDepthImageCamInfo,
        mPubDepthImageCamInfoTrans, mLeftCamInfoMsg, mDepthOptFrameId, t);
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      publishImageWithInfo(
        mMatDepthImage, mNitrosPubDepthImage, mPubDepthImageCamInfo, mPubDepthImageCamInfoTrans,
        mLeftCamInfoMsg, mDepthOptFrameId, t);
#endif
    }
  } else {
    publishCameraInfo(mPubDepthImageCamInfo, mLeftCamInfoMsg, t);
    publishCameraInfo(mPubDepthImageCamInfoTrans, mLeftCamInfoMsg, t);
  }
}

void ZedCamera::publishConfidenceMap(const rclcpp::Time & t)
{
  if (mVdFrameSubs.confMap > 0) {
    DEBUG_STREAM_VD(" * mVdFrameSubs.confMap: " << mVdFrameSubs.confMap);
    if (_nitrosDisabled) {
      publishImageWithInfo(
        mMatConf, mPubIpcConfMap, mPubConfMap, mPubConfMapCamInfo, mPubConfMapCamInfoTrans,
        mLeftCamInfoMsg, mLeftCamOptFrameId, t);
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      publishImageWithInfo(
        mMatConf, mNitrosPubConfMap, mPubConfMapCamInfo, mPubConfMapCamInfoTrans,
        mLeftCamInfoMsg, mLeftCamOptFrameId, t);
#endif
    }
  } else {
    publishCameraInfo(mPubConfMapCamInfo, mLeftCamInfoMsg, t);
    publishCameraInfo(mPubConfMapCamInfoTrans, mLeftCamInfoMsg, t);
  }
}

void ZedCamera::publishDisparity(const rclcpp::Time & t)
{
  if (mVdFrameSubs.disparity > 0 || mVdFrameSubs.dispMap > 0 || mVdFrameSubs.dispImg > 0) {
    publishDisparityMap(mMatDispMap, t);
  }
}

void ZedCamera::publishDepthInfo(const rclcpp::Time & t)
{
  if (mVdFrameSubs.depthInfo > 0) {
    auto depthInfoMsg = std::make_unique<zed_msgs::msg::DepthInfoStamped>();
    depthInfoMsg->header.stamp = mUsePubTimestamps ? get_clock()->now() : t;
    depthInfoMsg->header.frame_id = mDepthOptFrameId;
    depthInfoMsg->min_depth = mMinDepth;
    depthInfoMsg->max_depth = mMaxDepth;

    DEBUG_STREAM_VD(" * Publishing DEPTH INFO message");
    try {
      if (mPubDepthInfo) {
        mPubDepthInfo->publish(std::move(depthInfoMsg));
      }
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM(" * Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM(" * Message publishing generic exception: ");
    }
  }
}

void ZedCamera::publishCameraInfo(
  const camInfoPub & infoPub,
  camInfoMsgPtr & camInfoMsg,
  const rclcpp::Time & t)
{
  auto ts = mUsePubTimestamps ? get_clock()->now() : t;
  camInfoMsg->header.stamp = ts;

  if (infoPub) {
    if (infoPub->get_subscription_count() > 0) {
      infoPub->publish(*camInfoMsg);
      DEBUG_STREAM_VD(" * Camera Info message published: " << infoPub->get_topic_name());
      DEBUG_STREAM_VD("   * Timestamp: " << ts.nanoseconds() << " nsec");
    }
  }
}

void ZedCamera::publishImageWithInfo(
  const sl::Mat & img,
  const image_transport::Publisher & pubImg,
  const camInfoPub & infoPub,
  const camInfoPub & infoPubTrans,
  camInfoMsgPtr & camInfoMsg,
  const std::string & imgFrameId,
  const rclcpp::Time & t)
{
  auto image = sl_tools::imageToROSmsg(img, imgFrameId, t, mUsePubTimestamps);
  DEBUG_STREAM_VD(
    " * Publishing IMAGE message: " << (mUsePubTimestamps ? get_clock()->now() : t).nanoseconds() <<
      " nsec");
  try {
    publishCameraInfo(infoPub, camInfoMsg, image->header.stamp);
    publishCameraInfo(infoPubTrans, camInfoMsg, image->header.stamp);
    pubImg.publish(std::move(image));
  } catch (std::system_error & e) {
    DEBUG_STREAM_COMM(" * Message publishing exception: " << e.what());
  } catch (...) {
    DEBUG_STREAM_COMM(" * Message publishing generic exception: ");
  }
}

void ZedCamera::publishImageWithInfo(
  const sl::Mat & img,
  const adaptedImagePub & ipcPubImg,
  const image_transport::Publisher & itPubImg,
  const camInfoPub & infoPub,
  const camInfoPub & infoPubTrans,
  camInfoMsgPtr & camInfoMsg,
  const std::string & imgFrameId,
  const rclcpp::Time & t)
{
  auto stamp = mUsePubTimestamps ? get_clock()->now() : t;
  DEBUG_STREAM_VD(
    " * Publishing IMAGE message (IPC): " << stamp.nanoseconds() << " nsec");
  try {
    publishCameraInfo(infoPub, camInfoMsg, stamp);
    publishCameraInfo(infoPubTrans, camInfoMsg, stamp);

    // Image retrieved on GPU for the CUDA transport
    if (img.getMemoryType() == sl::MEM::GPU) {
      publishGpuImage(img, ipcPubImg, itPubImg, imgFrameId, stamp);
      return;
    }

    // TypeAdapter path: handles raw inter-process (auto-converts to Image)
    // and intra-process zero-copy (delivers StampedSlMat directly)
    if (ipcPubImg && ipcPubImg->get_subscription_count() > 0) {
      stereolabs::StampedSlMat adapted_msg;
      if (ipcPubImg->get_intra_process_subscription_count() > 0) {
        // Clone the sl::Mat because the wrapper reuses member variables
        // (mMatLeft, etc.) via retrieveImage() on the next grab() cycle.
        // Intra-process publish is async, so the subscriber may still be
        // processing when the buffer gets overwritten.
        adapted_msg.mat.clone(img);
      } else {
        // Only subscribers in other processes: the message is converted to
        // a ROS message inside publish(), the shallow copy is enough
        adapted_msg.mat = img;
      }
      adapted_msg.frame_id = imgFrameId;
      adapted_msg.stamp = stamp;
      ipcPubImg->publish(std::move(adapted_msg));
    }

    // Compression path: only fires if compression plugin subscribers exist.
    // The raw transport plugin is disabled via enable_pub_plugins parameter,
    // so getNumSubscribers() counts only compression subscribers (compressed,
    // theora, zstd). No duplicate on the base topic.
    if (itPubImg.getNumSubscribers() > 0) {
      auto image = sl_tools::imageToROSmsg(img, imgFrameId, t, mUsePubTimestamps);
      itPubImg.publish(std::move(image));
    }
  } catch (std::system_error & e) {
    DEBUG_STREAM_COMM(" * Message publishing exception: " << e.what());
  } catch (...) {
    DEBUG_STREAM_COMM(" * Message publishing generic exception: ");
  }
}

#ifdef FOUND_ISAAC_ROS_NITROS
void ZedCamera::publishImageWithInfo(
  const sl::Mat & img,
  const nitrosImgPub & nitrosPubImg,
  const camInfoPub & infoPub,
  const camInfoPub & infoPubTrans,
  camInfoMsgPtr & camInfoMsg,
  const std::string & imgFrameId,
  const rclcpp::Time & t)
{
  DEBUG_STREAM_VD(" * Publishing NITROS IMAGE message: " << t.nanoseconds() << " nsec");
  try {
    size_t dpitch = img.getWidthBytes();
    size_t spitch = img.getStepBytes(sl::MEM::GPU); // SL Mat can be padded

    DEBUG_NITROS(
      " * Nitros Image publish - Width: %zu Height: %zu PixelBytes: %zu "
      "Spitch: %zu Dpitch: %zu",
      img.getWidth(), img.getHeight(), img.getPixelBytes(), spitch, dpitch);

    size_t dbuffer_size{spitch * img.getHeight()};
    void * dbuffer;
    CUDA_CHECK(cudaMalloc(&dbuffer, dbuffer_size));

    DEBUG_NITROS("Sent CUDA Image buffer with memory at: %p", dbuffer);

    // Copy data bytes to CUDA buffer
    CUDA_CHECK(
      cudaMemcpy2D(
        dbuffer,
        dpitch,
        img.getPtr<sl::uchar1>(sl::MEM::GPU),
        spitch,
        img.getWidth() * img.getPixelBytes(), img.getHeight(),
        cudaMemcpyDeviceToDevice));

    // Adding header data
    std_msgs::msg::Header header;
    header.stamp = mUsePubTimestamps ? get_clock()->now() : t;
    header.frame_id = imgFrameId;

    auto encoding = img_encodings::BGRA8; // Default encoding
    if (img.getDataType() == sl::MAT_TYPE::U8_C1) {
      encoding = img_encodings::MONO8; // Mono image
    } else if (img.getDataType() == sl::MAT_TYPE::U8_C3) {
      encoding = img_encodings::BGR8; // BGR image
    } else if (img.getDataType() == sl::MAT_TYPE::F32_C1) {
      encoding = img_encodings::TYPE_32FC1; // Float image
    }

    // Create NitrosImage wrapping CUDA buffer
    nvidia::isaac_ros::nitros::NitrosImage nitros_image =
      nvidia::isaac_ros::nitros::NitrosImageBuilder()
      .WithHeader(header)
      .WithEncoding(encoding)
      .WithDimensions(img.getHeight(), img.getWidth())
      .WithGpuData(dbuffer)
      //.WithGpuData(img.getPtr<sl::uchar4>(sl::MEM::GPU)) // TODO: Enable direct GPU memory sharing when supported by Isaac ROS.
      .Build();

    if (nitrosPubImg) {
      nitrosPubImg->publish(nitros_image);
    }
    publishCameraInfo(infoPub, camInfoMsg, header.stamp);
    publishCameraInfo(infoPubTrans, camInfoMsg, header.stamp);
  } catch (std::system_error & e) {
    DEBUG_STREAM_COMM(" * Message publishing exception: " << e.what());
  } catch (...) {
    DEBUG_STREAM_COMM(" * Message publishing generic exception: ");
  }
}
#endif

void ZedCamera::publishDepthMapWithInfo(
  const sl::Mat & depth,
  const rclcpp::Time & t)
{
  mLeftCamInfoMsg->header.stamp = mUsePubTimestamps ? get_clock()->now() : t;

  if (_nitrosDisabled) {
    // CPU depth data used by the CPU publishers
    const sl::Mat * depth_cpu = &depth;
    sl::Mat depth_download;
    // True if the depth map has been sent as a CUDA-backed message
    bool cuda_sent = false;

    if (depth.getMemoryType() == sl::MEM::GPU) {
      // Depth map retrieved on GPU for the CUDA transport
      bool cpu_required = mPubDepth.getNumSubscribers() > 0;
      if (mOpenniDepthMode) {
        // The OpenNI conversion is performed on CPU
        cpu_required |= mPubIpcDepth && mPubIpcDepth->get_subscription_count() > 0;
      } else {
        sl_tools::BufferRoute route = sl_tools::getBufferRoute(mPubIpcDepth);
        if (route.cuda) {
          cuda_sent = publishCudaImage(
            depth, mPubIpcDepth, mDepthOptFrameId,
            mUsePubTimestamps ? get_clock()->now() : t);
        }
        cpu_required |= route.cpu || (route.cuda && !cuda_sent);
      }

      if (!cpu_required) {
        publishCameraInfo(mPubDepthCamInfo, mLeftCamInfoMsg, t);
        publishCameraInfo(mPubDepthCamInfoTrans, mLeftCamInfoMsg, t);
        return;
      }
      if (!downloadGpuMat(depth, depth_download)) {
        return;
      }
      depth_cpu = &depth_download;
    }

    if (!mOpenniDepthMode) {
      auto depth_img = sl_tools::imageToROSmsg(
        *depth_cpu, mDepthOptFrameId, t,
        mUsePubTimestamps);
      DEBUG_STREAM_VD(
        " * Publishing DEPTH message: " << t.nanoseconds()
                                        << " nsec");
      try {
        publishCameraInfo(mPubDepthCamInfo, mLeftCamInfoMsg, t);
        publishCameraInfo(mPubDepthCamInfoTrans, mLeftCamInfoMsg, t);

        // TypeAdapter publisher handles raw + zero-copy
        // Compression only (raw plugin disabled via enable_pub_plugins)
        const bool it_sub = mPubDepth.getNumSubscribers() > 0;
        if (!cuda_sent && mPubIpcDepth && mPubIpcDepth->get_subscription_count() > 0) {
          // Copied only when the compression publisher also needs the message
          mPubIpcDepth->publish(
            it_sub ? std::make_unique<sensor_msgs::msg::Image>(*depth_img) : std::move(depth_img));
        }
        if (it_sub) {
          mPubDepth.publish(std::move(depth_img));
        }
      } catch (std::system_error & e) {
        DEBUG_STREAM_COMM(" * Message publishing exception: " << e.what());
      } catch (...) {
        DEBUG_STREAM_COMM(" * Message publishing generic exception: ");
      }
      return;
    }

    // OPENNI CONVERSION (meter -> millimeters - float32 -> uint16)
    auto openniDepthMsg = std::make_unique<sensor_msgs::msg::Image>();

    openniDepthMsg->header.stamp = mUsePubTimestamps ? get_clock()->now() : t;
    openniDepthMsg->header.frame_id = mDepthOptFrameId;
    openniDepthMsg->height = depth_cpu->getHeight();
    openniDepthMsg->width = depth_cpu->getWidth();

    int num = 1;  // for endianness detection
    openniDepthMsg->is_bigendian = !(*reinterpret_cast<char *>(&num) == 1);

    openniDepthMsg->step = openniDepthMsg->width * sizeof(uint16_t);
    openniDepthMsg->encoding = sensor_msgs::image_encodings::MONO16;

    size_t size = openniDepthMsg->step * openniDepthMsg->height;
    openniDepthMsg->data.resize(size);

    uint16_t * data = reinterpret_cast<uint16_t *>(&openniDepthMsg->data[0]);

    int dataSize = openniDepthMsg->width * openniDepthMsg->height;
    sl::float1 * depthDataPtr = depth_cpu->getPtr<sl::float1>();

    for (int i = 0; i < dataSize; i++) {
      *(data++) = static_cast<uint16_t>(
        std::round(*(depthDataPtr++) * 1000));    // in mm, rounded
    }

    DEBUG_STREAM_VD(" * Publishing OPENNI DEPTH message");
    try {
      publishCameraInfo(mPubDepthCamInfo, mLeftCamInfoMsg, t);
      // TypeAdapter publisher handles raw + zero-copy
      // Compression only (raw plugin disabled via enable_pub_plugins)
      const bool it_sub = mPubDepth.getNumSubscribers() > 0;
      if (mPubIpcDepth && mPubIpcDepth->get_subscription_count() > 0) {
        // Copied only when the compression publisher also needs the message
        mPubIpcDepth->publish(
          it_sub ? std::make_unique<sensor_msgs::msg::Image>(*openniDepthMsg) : std::move(
            openniDepthMsg));
      }
      if (it_sub) {
        mPubDepth.publish(std::move(openniDepthMsg));
      }
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM(" * Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM(" * Message publishing generic exception: ");
    }
  } else {
#ifdef FOUND_ISAAC_ROS_NITROS
    DEBUG_STREAM_VD(" * Publishing NITROS DEPTH IMAGE message: " << t.nanoseconds() << " nsec");
    try {
      size_t dpitch = depth.getWidthBytes();
      size_t spitch = depth.getStepBytes(sl::MEM::GPU); // SL Mat can be padded

      size_t dbuffer_size{dpitch * depth.getHeight()};
      void * dbuffer;
      CUDA_CHECK(cudaMalloc(&dbuffer, dbuffer_size));

      DEBUG_NITROS("Sent Depth CUDA buffer with memory at: %p", dbuffer);

      // Copy data bytes to CUDA buffer
      CUDA_CHECK(
        cudaMemcpy2D(
          dbuffer,
          dpitch,
          depth.getPtr<sl::uchar1>(sl::MEM::GPU),
          spitch,
          depth.getWidth() * depth.getPixelBytes(), depth.getHeight(),
          cudaMemcpyDeviceToDevice));

      // Adding header data
      std_msgs::msg::Header header;
      header.stamp = mUsePubTimestamps ? get_clock()->now() : t;
      header.frame_id = mDepthOptFrameId;

      // Create NitrosImage wrapping CUDA buffer
      nvidia::isaac_ros::nitros::NitrosImage nitros_image =
        nvidia::isaac_ros::nitros::NitrosImageBuilder()
        .WithHeader(header)
        .WithEncoding(img_encodings::TYPE_32FC1)
        .WithDimensions(depth.getHeight(), depth.getWidth())
        .WithGpuData(dbuffer)
        //.WithGpuData(depth.getPtr<sl::float1>(sl::MEM::GPU)) // TODO: Enable direct GPU memory sharing when supported by Isaac ROS.
        .Build();

      if (mNitrosPubDepth) {
        mNitrosPubDepth->publish(nitros_image);
      }
      publishCameraInfo(mPubDepthCamInfo, mLeftCamInfoMsg, t);
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM(" * Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM(" * Message publishing generic exception: ");
    }
#endif
  }
}

void ZedCamera::publishDisparityMap(
  const sl::Mat & disparity,
  const rclcpp::Time & t)
{
  if (mVdFrameSubs.disparity > 0 || mVdFrameSubs.dispMap > 0) {
    sl::CameraInformation zedParam = mZed->getCameraInformation(mMatResol);
    float f = zedParam.camera_configuration.calibration_parameters.left_cam.fx;
    // Use positive baseline and positive disparity convention (standard stereo_msgs expectation).
    // ZED SDK returns negative d; we negate pixel values and T together so depth = f*T/d stays valid.
    float baseline = zedParam.camera_configuration.calibration_parameters.getCameraBaseline();

    // Actual scene depth range: getCurrentMinMaxDepth gives per-frame observed depths,
    // which produce a meaningful disparity range for visualization (unlike depth_minimum_distance
    // which is a SDK filter threshold that can be as small as 1 cm).
    float actual_min_depth, actual_max_depth;
    if (mZed->getCurrentMinMaxDepth(
        actual_min_depth,
        actual_max_depth) != sl::ERROR_CODE::SUCCESS ||
      actual_min_depth <= 0.0f || actual_max_depth <= actual_min_depth)
    {
      actual_min_depth = mCamMinDepth > 0.0f ? static_cast<float>(mCamMinDepth) : 0.3f;
      actual_max_depth = mCamMaxDepth > 0.0f ? static_cast<float>(mCamMaxDepth) : 15.0f;
    }
    // min_disparity = far objects (small), max_disparity = near objects (large).
    float min_disp = f * baseline / actual_max_depth;
    float max_disp = f * baseline / actual_min_depth;

    std::unique_ptr<sensor_msgs::msg::Image> disparity_image =
      sl_tools::imageToROSmsg(disparity, mDepthOptFrameId, t, mUsePubTimestamps);

    // Negate pixel values: SDK returns negative disparity; positive convention expected by viewers.
    float * fdata = reinterpret_cast<float *>(disparity_image->data.data());
    int npixels = disparity_image->width * disparity_image->height;
    for (int i = 0; i < npixels; ++i) {
      if (!std::isnan(fdata[i]) && !std::isinf(fdata[i])) {
        fdata[i] = -fdata[i];
      }
    }

    auto disparityMsg = std::make_unique<stereo_msgs::msg::DisparityImage>();
    disparityMsg->image = std::move(*disparity_image);
    disparityMsg->header = disparityMsg->image.header;
    disparityMsg->f = f;
    disparityMsg->t = baseline;
    disparityMsg->min_disparity = min_disp;
    disparityMsg->max_disparity = max_disp;
    disparityMsg->delta_d = 1.0f / 16.0f;

    DEBUG_STREAM_VD(" * Publishing DISPARITY message");
    try {
      // `mPubDisparity` is the deprecated topic: copied only when both have subscribers
      const bool disp_map_sub = mPubDispMap && mVdFrameSubs.dispMap > 0;
      if (mPubDisparity && mVdFrameSubs.disparity > 0) {
        mPubDisparity->publish(
          disp_map_sub ? std::make_unique<stereo_msgs::msg::DisparityImage>(*disparityMsg) :
          std::move(disparityMsg));
      }
      if (disp_map_sub) {
        mPubDispMap->publish(std::move(disparityMsg));
      }
    } catch (std::system_error & e) {
      DEBUG_STREAM_COMM(" * Message publishing exception: " << e.what());
    } catch (...) {
      DEBUG_STREAM_COMM(" * Message publishing generic exception: ");
    }
  }

  if (mVdFrameSubs.dispImg > 0) {
    // Normalize F32_C1 disparity to MONO8: near objects → 255 (bright), far → 0 (dark).
    int width = static_cast<int>(disparity.getWidth());
    int height = static_cast<int>(disparity.getHeight());

    if (mMatDispImg.getWidth() != static_cast<size_t>(width) ||
      mMatDispImg.getHeight() != static_cast<size_t>(height))
    {
      mMatDispImg.alloc(sl::Resolution(width, height), sl::MAT_TYPE::U8_C1, sl::MEM::CPU);
    }

    const float * src = reinterpret_cast<const float *>(disparity.getPtr<sl::float1>());
    uint8_t * dst = reinterpret_cast<uint8_t *>(mMatDispImg.getPtr<sl::uchar1>());
    int data_size = width * height;

    // Per-frame min/max normalization on valid pixels.
    // depth_minimum/maximum_distance define a huge theoretical range that actual
    // scene disparities rarely approach, so we stretch over the observed range instead.
    float d_min = std::numeric_limits<float>::max();
    float d_max = std::numeric_limits<float>::lowest();
    for (int i = 0; i < data_size; ++i) {
      float a = std::abs(src[i]);
      if (!std::isnan(a) && !std::isinf(a) && a > 0.0f) {
        if (a < d_min) {d_min = a;}
        if (a > d_max) {d_max = a;}
      }
    }

    if (d_max <= d_min) {
      std::memset(dst, 0, data_size);
    } else {
      float inv_range = 1.0f / (d_max - d_min);
      for (int i = 0; i < data_size; ++i) {
        float d = src[i];
        if (std::isnan(d) || std::isinf(d) || d == 0.0f) {
          dst[i] = 0;
        } else {
          // d_min = far (bright=255), d_max = near (dark=0).
          dst[i] = static_cast<uint8_t>((1.0f - (std::abs(d) - d_min) * inv_range) * 255.0f);
        }
      }
    }

    DEBUG_STREAM_VD(" * Publishing DISPARITY IMAGE message");
    if (_nitrosDisabled) {
      publishImageWithInfo(
        mMatDispImg, mPubIpcDispImg, mPubDispImg, mPubDispImgCamInfo, mPubDispImgCamInfoTrans,
        mLeftCamInfoMsg, mLeftCamOptFrameId, t);
    } else {
#ifdef FOUND_ISAAC_ROS_NITROS
      publishImageWithInfo(
        mMatDispImg, mNitrosPubDispImg, mPubDispImgCamInfo, mPubDispImgCamInfoTrans,
        mLeftCamInfoMsg, mLeftCamOptFrameId, t);
#endif
    }
  }
}

void ZedCamera::processPointCloud()
{
  DEBUG_PC("=== Process Point Cloud ===");

  if (isPointCloudSubscribed()) {
    if (!mGrabDepthComputed) {
      // The grab did not compute the depth: the ZED SDK would return the point
      // cloud of an older frame (see `mGrabDepthComputed`)
      DEBUG_PC(" * [processPointCloud] Depth not computed for this frame");
      return;
    }

    // Run the point cloud conversion asynchronously to avoid slowing down
    // all the program
    // Retrieve raw pointCloud data if latest Pointcloud is ready
    DEBUG_PC(" * [processPointCloud] pc_lock -> defer");
    std::unique_lock<std::mutex> pc_lock(mPcMutex, std::defer_lock);

    DEBUG_PC(" * [processPointCloud] pc_lock -> try_lock");
    if (pc_lock.try_lock()) {
      DEBUG_STREAM_PC(
        " * [processPointCloud] Retrieving point cloud size: " << mPcResol.width << "x" <<
          mPcResol.height);
      sl::ERROR_CODE pc_err;
      // Retrieve on GPU for the CUDA transport: the point cloud is copied to
      // CPU at publish time if required.
      bool gpu_cloud = mCudaBufferActive;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) < 55
      // Retrieving the voxelized cloud on the transport stream requires
      // ZED SDK >= 5.5
      gpu_cloud = gpu_cloud && !mVoxelPointCloud;
#endif
      if (gpu_cloud) {
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
        if (mVoxelPointCloud) {
          pc_err = mZed->retrieveVoxelMeasure(
            mMatCloud, sl::MEASURE::XYZBGRA, sl::MEM::GPU, mVoxelParams);
        } else {
          pc_err = mZed->retrieveMeasure(
            mMatCloud, sl::MEASURE::XYZBGRA, sl::MEM::GPU, mPcResol);
        }
#else
        pc_err = mZed->retrieveMeasure(
          mMatCloud, sl::MEASURE::XYZBGRA, sl::MEM::GPU, mPcResol);
#endif
      } else {
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
        if (mVoxelPointCloud) {
          // Voxelized clouds have a dynamic point count, so the data is copied
          // into the (re)sized message at publish time.
          pc_err = mZed->retrieveVoxelMeasure(
            mMatCloud, sl::MEASURE::XYZBGRA, sl::MEM::CPU, mVoxelParams);
        } else {
          // Zero-copy: size the reusable message for the current resolution and
          // bind the SDK matrix to its memory so retrieveMeasure writes the
          // XYZBGRA cloud straight into mPcMsg.data (the SDK float4 layout
          // matches x,y,z,rgb), avoiding a full-cloud memcpy and a duplicate
          // CPU buffer at publish time.
          if (prepareCloudMsg(mPcResol.width, mPcResol.height)) {
            mMatCloud = sl::Mat(
              mPcResol.width, mPcResol.height, sl::MAT_TYPE::F32_C4,
              reinterpret_cast<sl::uchar1 *>(mPcMsg.data.data()),
              mPcResol.width * sizeof(sl::float4), sl::MEM::CPU);
          }
          pc_err = mZed->retrieveMeasure(
            mMatCloud, sl::MEASURE::XYZBGRA, sl::MEM::CPU, mPcResol);
        }
#else
        // Zero-copy retrieve into the reusable message buffer (see the
        // SDK >= 5.3 branch above for details).
        if (prepareCloudMsg(mPcResol.width, mPcResol.height)) {
          mMatCloud = sl::Mat(
            mPcResol.width, mPcResol.height, sl::MAT_TYPE::F32_C4,
            reinterpret_cast<sl::uchar1 *>(mPcMsg.data.data()),
            mPcResol.width * sizeof(sl::float4), sl::MEM::CPU);
        }
        pc_err = mZed->retrieveMeasure(
          mMatCloud, sl::MEASURE::XYZBGRA, sl::MEM::CPU, mPcResol);
#endif
      }
      if (pc_err != sl::ERROR_CODE::SUCCESS) {
        rclcpp::Clock steady_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_STREAM_THROTTLE(
          get_logger(), steady_clock, 1000.0,
          "Point cloud retrieve error: " << sl::toString(pc_err));
        return;
      }
      DEBUG_STREAM_PC(
        " * [processPointCloud] Retrieved point cloud size: " << mMatCloud.getWidth() << "x" <<
          mMatCloud.getHeight());

      // Signal Pointcloud thread that new data is ready
      mPcDataReady = true;
      mPcPublishing = true;
      mPcDataReadyCondVar.notify_one();

      DEBUG_STREAM_PC(
        " * [processPointCloud] Extracted point cloud: " << mMatCloud.getInfos().c_str() );
    } else {
      if (mSyncPubToTs) {
        // Timestamp-sync mode: see processVideoDepth, a busy publish thread
        // at a bucket boundary silently skips a whole point cloud window.
        rclcpp::Clock steady_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(
          get_logger(), steady_clock, 5000.0,
          "Synchronized publishing: point cloud skipped because the previous "
          "one was still being published. Reduce 'general.pub_frame_rate' if "
          "it happens often.");
      }
      DEBUG_PC(" * [processPointCloud] pc_lock not locked");
    }
  } else {
    mPcPublishing = false;
    DEBUG_PC(" * [processPointCloud] No point cloud subscribers");
  }

  DEBUG_PC("=== Process Point Cloud done ===");
}

bool ZedCamera::isPointCloudSubscribed()
{
  size_t cloudSubCount = 0;
  try {
#ifdef FOUND_POINT_CLOUD_TRANSPORT
    cloudSubCount = mPubCloud.getNumSubscribers();
#else
    if (mPubCloud) {
      cloudSubCount = mPubCloud->get_subscription_count();
    }
#endif
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_PC(
      " * [isPointCloudSubscribed] Exception while counting point cloud "
      "subscribers");
    return false;
  }

  return cloudSubCount > 0;
}

bool ZedCamera::prepareCloudMsg(size_t width, size_t height)
{
  if (mPcMsg.width == static_cast<uint32_t>(width) &&
    mPcMsg.height == static_cast<uint32_t>(height))
  {
    return false;  // Already configured for this resolution
  }

  mPcMsg.header.frame_id = mPointCloudFrameId;

  int val = 1;
  mPcMsg.is_bigendian = !(*reinterpret_cast<char *>(&val) == 1);
  mPcMsg.is_dense = false;

  mPcMsg.width = width;
  mPcMsg.height = height;

  sensor_msgs::PointCloud2Modifier modifier(mPcMsg);
  modifier.setPointCloud2Fields(
    4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
    sensor_msgs::msg::PointField::FLOAT32, "z", 1,
    sensor_msgs::msg::PointField::FLOAT32, "rgb", 1,
    sensor_msgs::msg::PointField::FLOAT32);

  return true;
}

void ZedCamera::publishPointCloud()
{
  sl_tools::StopWatch pcElabTimer(get_clock());

  rclcpp::Time stamp;
  if (mSvoMode) {
    stamp = mUsePubTimestamps ? get_clock()->now() : mFrameTimestamp;
  } else if (mSimMode) {
    if (mUseSimTime) {
      stamp = mUsePubTimestamps ? get_clock()->now() : mFrameTimestamp;
    } else {
      stamp = mUsePubTimestamps ? get_clock()->now() : sl_tools::slTime2Ros(
        mMatCloud.timestamp);
    }
  } else {
    stamp = mUsePubTimestamps ? get_clock()->now() : sl_tools::slTime2Ros(
      mMatCloud.timestamp);
  }

  // ---> Check that timestamp is not the same of the latest
  // published pointcloud. Avoid publishing the same old data.
  if (mLastTs_pc == stamp) {
    DEBUG_STREAM_PC(" * [publishPointCloud] ignoring not update data");
    return;
  }
  mLastTs_pc = stamp;
  // <--- Check timestamp

  if (mMatCloud.getMemoryType() == sl::MEM::GPU) {
    // Point cloud retrieved on GPU for the CUDA transport
    publishGpuPointCloud(stamp);
  } else {
    publishCpuPointCloud(stamp);
  }

  // Publish freq calculation
  double mean = mPcPeriodMean_sec->addValue(mPcFreqTimer.toc());
  mPcFreqTimer.tic();

  // Point cloud elaboration time
  mPcProcMean_sec->addValue(pcElabTimer.toc());
  DEBUG_STREAM_PC(" * [publishPointCloud] Point cloud freq: " << 1. / mean);
}

void ZedCamera::publishCpuPointCloud(const rclcpp::Time & stamp)
{
  int width = mMatCloud.getWidth();
  int height = mMatCloud.getHeight();
  int ptsCount = width * height;

  if (mMatCloud.getMemoryType() == sl::MEM::GPU) {
    // Point cloud retrieved on GPU for the CUDA transport: copy it into the
    // reusable message
    prepareCloudMsg(width, height);
    std::string err = "CUDA transport not initialized";
    bool ok = false;
#ifdef FOUND_CUDA_BUFFER
    if (mCudaBuffer) {
      ok = mCudaBuffer->download(mMatCloud, mPcMsg.data.data(), mPcMsg.row_step, err);
    }
#endif
    if (!ok) {
      RCLCPP_WARN_STREAM_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Cannot copy the GPU point cloud to CPU: " << err);
      return;
    }
  } else if (mVoxelPointCloud) {
    // Voxelized clouds have a dynamic point count: (re)size the reusable
    // message and copy the data in.
    prepareCloudMsg(width, height);
    memcpy(
      mPcMsg.data.data(), mMatCloud.getPtr<sl::float4>(),
      static_cast<size_t>(ptsCount) * 4 * sizeof(float));
  }
  // Standard path: the SDK already wrote the cloud straight into mPcMsg.data
  // in processPointCloud() (zero-copy), so no copy is needed here.

  mPcMsg.header.stamp = stamp;

  // Pointcloud publishing
  DEBUG_PC(" * [publishPointCloud] Publishing POINT CLOUD message");
#ifdef FOUND_POINT_CLOUD_TRANSPORT
  try {
    mPubCloud.publish(mPcMsg);
  } catch (std::system_error & e) {
    DEBUG_STREAM_PC(" * [publishPointCloud] Message publishing exception: " << e.what());
  } catch (...) {
    DEBUG_STREAM_PC(" * [publishPointCloud] Message publishing generic exception");
  }
#else
  try {
    if (mPubCloud) {
      mPubCloud->publish(mPcMsg);
    }
  } catch (std::system_error & e) {
    DEBUG_STREAM_PC(" * [publishPointCloud] Message publishing exception: " << e.what());
  } catch (...) {
    DEBUG_STREAM_PC(" * [publishPointCloud] Message publishing generic exception");
  }
#endif
}

void ZedCamera::threadFunc_videoDepthElab()
{
  DEBUG_STREAM_VD("Video Depth thread started");

  // Set the name of the videoDepthElab thread for easier identification in
  // system monitors
  pthread_setname_np(pthread_self(), (get_name() + std::string("_videoDepthElab")).c_str());

  setupVideoDepthThread();

  mVdDataReady = false;
  std::unique_lock<std::mutex> lock(mVdMutex);

  while (1) {
    if (!rclcpp::ok()) {
      DEBUG_VD(" * [threadFunc_videoDepthElab] Ctrl+C received: stopping video depth thread");
      break;
    }
    if (mThreadStop) {
      DEBUG_VD(
        " * [threadFunc_videoDepthElab] Video/Depth thread stopped");
      break;
    }

    if (!waitForVideoDepthData(lock)) {
      break;
    }

    handleVideoDepthPublishing();

    mVdDataReady = false;
  }

  DEBUG_STREAM_VD("Video/Depth thread finished");
}

// Helper: Setup thread scheduling and debug info
void ZedCamera::setupVideoDepthThread()
{
  if (mChangeThreadSched) {
    DEBUG_STREAM_ADV("Video/Depth thread settings");
    if (_debugAdvanced) {
      int policy;
      sched_param par;
      if (pthread_getschedparam(pthread_self(), &policy, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to get thread policy! - "
            << std::strerror(errno));
      } else {
        DEBUG_STREAM_ADV(
          " * Default Video/Depth thread (#"
            << pthread_self() << ") settings - Policy: "
            << sl_tools::threadSched2Str(policy).c_str()
            << " - Priority: " << par.sched_priority);
      }
    }

    sched_param par;
    par.sched_priority =
      (mThreadSchedPolicy == "SCHED_FIFO" || mThreadSchedPolicy == "SCHED_RR") ?
      mThreadPrioPointCloud :
      0;

    int sched_policy = SCHED_OTHER;
    if (mThreadSchedPolicy == "SCHED_OTHER") {
      sched_policy = SCHED_OTHER;
    } else if (mThreadSchedPolicy == "SCHED_BATCH") {
      sched_policy = SCHED_BATCH;
    } else if (mThreadSchedPolicy == "SCHED_FIFO") {
      sched_policy = SCHED_FIFO;
    } else if (mThreadSchedPolicy == "SCHED_RR") {
      sched_policy = SCHED_RR;
    } else {
      RCLCPP_WARN_STREAM(
        get_logger(),
        " ! Failed to set thread params! - Policy not supported");
      return;
    }

    if (pthread_setschedparam(pthread_self(), sched_policy, &par)) {
      RCLCPP_WARN_STREAM(
        get_logger(), " ! Failed to set thread params! - "
          << std::strerror(errno));
    }

    if (_debugAdvanced) {
      int policy;
      sched_param par2;
      if (pthread_getschedparam(pthread_self(), &policy, &par2)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to get thread policy! - "
            << std::strerror(errno));
      } else {
        DEBUG_STREAM_ADV(
          " * New Video/Depth thread (#"
            << pthread_self() << ") settings - Policy: "
            << sl_tools::threadSched2Str(policy).c_str()
            << " - Priority: " << par2.sched_priority);
      }
    }
  }
}

// Helper: Wait for video/depth data or thread stop
bool ZedCamera::waitForVideoDepthData(std::unique_lock<std::mutex> & lock)
{
  while (!mVdDataReady) { // loop to avoid spurious wakeups
    if (mVdDataReadyCondVar.wait_for(lock, std::chrono::milliseconds(500)) ==
      std::cv_status::timeout)
    {
      // Check thread stopping
      if (!rclcpp::ok()) {
        DEBUG_VD("[waitForVideoDepthData] Ctrl+C received: stopping video/depth thread");
        mThreadStop = true;
        return false;
      }
      if (mThreadStop) {
        DEBUG_VD(
          "[waitForVideoDepthData] Video/Depth thread stopped");
        return false;
      }

      DEBUG_VD(" * [waitForVideoDepthData] Waiting for Video/Depth data");
    }
  }
  DEBUG_VD(" * [waitForVideoDepthData] Video/Depth data ready to be published");
  DEBUG_STREAM_VD(
    " * [waitForVideoDepthData] mVdMutex: " <<
      (lock.owns_lock() ? "Locked" : "Unlocked"));
  return true;
}

// Helper: Handle publishing and frequency control
void ZedCamera::handleVideoDepthPublishing()
{
  rclcpp::Time pub_ts = TIMEZERO_ROS;
  publishVideoDepth(pub_ts);

  // ----> Publish sync sensors data if needed
  if (mSensCameraSync) {
    if (!sl_tools::isZED(mCamRealModel) && mVdPublishing &&
      pub_ts != TIMEZERO_ROS)
    {
      publishSensorsData(pub_ts);
    }
  }
  // <---- Publish sync sensors data if needed

  // ----> Check publishing frequency
  // Timestamp-sync mode: no free-running throttle, the grab thread's
  // timestamp bucket gate is the only decimator. Sleeping here (while holding
  // mVdMutex) would make the grab thread's try_lock fail on bucket-boundary
  // frames and drop them.
  if (!mSyncPubToTs) {
    double vd_period_usec = 1e6 / mVdPubRate;
    double elapsed_usec = mVdPubFreqTimer.toc() * 1e6;

    DEBUG_STREAM_VD(" * [handleVideoDepthPublishing] elapsed_usec " << elapsed_usec);

    int wait_usec = 100;
    if (elapsed_usec < vd_period_usec) {
      wait_usec = static_cast<int>(vd_period_usec - elapsed_usec);
      rclcpp::sleep_for(std::chrono::microseconds(wait_usec));
      DEBUG_STREAM_VD(" * [handleVideoDepthPublishing] wait_usec " << wait_usec);
    } else {
      rclcpp::sleep_for(std::chrono::microseconds(wait_usec));
    }
    DEBUG_STREAM_VD(" * [handleVideoDepthPublishing] sleeped for " << wait_usec << " µsec");

    mVdPubFreqTimer.tic();
  }
  // <---- Check publishing frequency
}

void ZedCamera::publishCameraInfos()
{
  rclcpp::Time pub_ts = mUsePubTimestamps ? get_clock()->now() : mFrameTimestamp;

  publishCameraInfo(mPubRgbCamInfo, mLeftCamInfoMsg, pub_ts);
  publishCameraInfo(mPubRawRgbCamInfo, mLeftCamInfoRawMsg, pub_ts);
  publishCameraInfo(mPubLeftCamInfo, mLeftCamInfoMsg, pub_ts);
  publishCameraInfo(mPubRawLeftCamInfo, mLeftCamInfoRawMsg, pub_ts);
  publishCameraInfo(mPubRightCamInfo, mRightCamInfoMsg, pub_ts);
  publishCameraInfo(mPubRawRightCamInfo, mRightCamInfoRawMsg, pub_ts);
  publishCameraInfo(mPubRgbGrayCamInfo, mLeftCamInfoMsg, pub_ts);
  publishCameraInfo(mPubRawRgbGrayCamInfo, mLeftCamInfoRawMsg, pub_ts);
  publishCameraInfo(mPubLeftGrayCamInfo, mLeftCamInfoMsg, pub_ts);
  publishCameraInfo(mPubRawLeftGrayCamInfo, mLeftCamInfoRawMsg, pub_ts);
  publishCameraInfo(mPubRightGrayCamInfo, mRightCamInfoMsg, pub_ts);
  publishCameraInfo(mPubRawRightGrayCamInfo, mRightCamInfoRawMsg, pub_ts);
  publishCameraInfo(mPubDepthCamInfo, mLeftCamInfoMsg, pub_ts);
  publishCameraInfo(mPubConfMapCamInfo, mLeftCamInfoMsg, pub_ts);
  publishCameraInfo(mPubRgbCamInfoTrans, mLeftCamInfoMsg, pub_ts);
  publishCameraInfo(mPubRawRgbCamInfoTrans, mLeftCamInfoRawMsg, pub_ts);
  publishCameraInfo(mPubLeftCamInfoTrans, mLeftCamInfoMsg, pub_ts);
  publishCameraInfo(mPubRawLeftCamInfoTrans, mLeftCamInfoRawMsg, pub_ts);
  publishCameraInfo(mPubRightCamInfoTrans, mRightCamInfoMsg, pub_ts);
  publishCameraInfo(mPubRawRightCamInfoTrans, mRightCamInfoRawMsg, pub_ts);
  publishCameraInfo(mPubRgbGrayCamInfoTrans, mLeftCamInfoMsg, pub_ts);
  publishCameraInfo(mPubRawRgbGrayCamInfoTrans, mLeftCamInfoRawMsg, pub_ts);
  publishCameraInfo(mPubLeftGrayCamInfoTrans, mLeftCamInfoMsg, pub_ts);
  publishCameraInfo(mPubRawLeftGrayCamInfoTrans, mLeftCamInfoRawMsg, pub_ts);
  publishCameraInfo(mPubRightGrayCamInfoTrans, mRightCamInfoMsg, pub_ts);
  publishCameraInfo(mPubRawRightGrayCamInfoTrans, mRightCamInfoRawMsg, pub_ts);
  publishCameraInfo(mPubDepthCamInfoTrans, mLeftCamInfoMsg, pub_ts);
  publishCameraInfo(mPubConfMapCamInfoTrans, mLeftCamInfoMsg, pub_ts);
}

void ZedCamera::setupPointCloudThread()
{
  if (mChangeThreadSched) {
    DEBUG_STREAM_ADV("Point Cloud thread settings");
    if (_debugAdvanced) {
      int policy;
      sched_param par;
      if (pthread_getschedparam(pthread_self(), &policy, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to get thread policy! - "
            << std::strerror(errno));
      } else {
        DEBUG_STREAM_ADV(
          " * Default Point Cloud thread (#"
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
      par.sched_priority = mThreadPrioPointCloud;
      if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &par)) {
        RCLCPP_WARN_STREAM(
          get_logger(), " ! Failed to set thread params! - "
            << std::strerror(errno));
      }
    } else if (mThreadSchedPolicy == "SCHED_RR") {
      sched_param par;
      par.sched_priority = mThreadPrioPointCloud;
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
          " * New Point Cloud thread (#"
            << pthread_self() << ") settings - Policy: "
            << sl_tools::threadSched2Str(policy).c_str()
            << " - Priority: " << par.sched_priority);
      }
    }
  }
}

bool ZedCamera::waitForPointCloudData(std::unique_lock<std::mutex> & lock)
{
  while (!mPcDataReady) {  // loop to avoid spurious wakeups
    if (mPcDataReadyCondVar.wait_for(lock, std::chrono::milliseconds(500)) ==
      std::cv_status::timeout)
    {
      // Check thread stopping
      if (!rclcpp::ok()) {
        DEBUG_PC(" * [waitForPointCloudData] Ctrl+C received: stopping point cloud thread");
        mThreadStop = true;
        return false;
      }
      if (mThreadStop) {
        DEBUG_PC(
          " * [waitForPointCloudData] Point Cloud thread stopped");
        return false;
      }

      DEBUG_PC(" * [waitForPointCloudData] Waiting for point cloud data");
    }
  }
  DEBUG_PC(" * [waitForPointCloudData] Point Cloud ready to be published");
  DEBUG_STREAM_PC(
    " * [waitForPointCloudData] mPcMutex: " <<
      (lock.owns_lock() ? "Locked" : "Unlocked"));
  return true;
}

void ZedCamera::handlePointCloudPublishing()
{
  publishPointCloud();

  // ----> Check publishing frequency
  // Timestamp-sync mode: no free-running throttle, see handleVideoDepthPublishing.
  if (!mSyncPubToTs) {
    double pc_period_usec = 1e6 / mPcPubRate;

    double elapsed_usec = mPcPubFreqTimer.toc() * 1e6;

    DEBUG_STREAM_PC(" * [handlePointCloudPublishing] elapsed_usec " << elapsed_usec);

    int wait_usec = 100;
    if (elapsed_usec < pc_period_usec) {
      wait_usec = static_cast<int>(pc_period_usec - elapsed_usec);
      rclcpp::sleep_for(std::chrono::microseconds(wait_usec));
      DEBUG_STREAM_PC(" * [handlePointCloudPublishing] wait_usec " << wait_usec);
    } else {
      rclcpp::sleep_for(std::chrono::microseconds(wait_usec));
    }
    DEBUG_STREAM_PC(" * [handlePointCloudPublishing] sleeped for " << wait_usec << " µsec");

    mPcPubFreqTimer.tic();
  }
  // <---- Check publishing frequency

  mPcDataReady = false;
}

void ZedCamera::threadFunc_pointcloudElab()
{
  DEBUG_STREAM_PC("Point Cloud thread started");

  // Set the name of the pointcloudElab thread for easier identification in
  // system monitors
  pthread_setname_np(pthread_self(), (get_name() + std::string("_pointcloudElab")).c_str());

  setupPointCloudThread();

  mPcDataReady = false;

  std::unique_lock<std::mutex> lock(mPcMutex);

  while (1) {
    if (!rclcpp::ok()) {
      DEBUG_PC(" * [threadFunc_pointcloudElab] Ctrl+C received: stopping point cloud thread");
      break;
    }
    if (mThreadStop) {
      DEBUG_STREAM_PC(
        " * [threadFunc_pointcloudElab] Point Cloud thread stopped");
      break;
    }

    if (!waitForPointCloudData(lock)) {
      break;
    }

    handlePointCloudPublishing();
  }

  DEBUG_STREAM_PC("Pointcloud thread finished");
}

bool ZedCamera::handleVideoDepthDynamicParams(
  const rclcpp::Parameter & param,
  rcl_interfaces::msg::SetParametersResult & result)
{
  DEBUG_VD("handleVideoDepthDynamicParams");

  // Split handling into smaller helper functions for maintainability
  if (sl_tools::isZEDX(mCamRealModel)) {
    if (handleGmsl2Params(param, result)) {return true;}
  } else {
    // The ZED X HDR cameras have both brightness/contrast/hue and the GMSL
    // exposure time and gains
    if (sl_tools::isZEDXHDR(mCamRealModel) && handleGmsl2Params(param, result)) {return true;}
    if (handleUsb3Params(param, result)) {return true;}
  }
  if (handleCommonVideoParams(param, result)) {return true;}
  if (handleDepthParams(param, result)) {return true;}

  // If parameter was not handled, return true (no error, but not handled)
  return true;
}

// Helper for GMSL2 (ZED X) parameters
bool ZedCamera::handleGmsl2Params(
  const rclcpp::Parameter & param,
  rcl_interfaces::msg::SetParametersResult & result)
{
  const std::string & name = param.get_name();
  if (name == "video.exposure_time" ||
    name == "video.auto_exposure_time_range_min" ||
    name == "video.auto_exposure_time_range_max" ||
    name == "video.exposure_compensation" ||
    name == "video.analog_gain" ||
    name == "video.auto_analog_gain_range_min" ||
    name == "video.auto_analog_gain_range_max" ||
    name == "video.digital_gain" ||
    name == "video.auto_digital_gain_range_min" ||
    name == "video.auto_digital_gain_range_max" ||
    name == "video.denoising" ||
    name == "video.ae_antibanding")
  {
    rclcpp::ParameterType correctType = rclcpp::ParameterType::PARAMETER_INTEGER;
    if (param.get_type() != correctType) {
      result.successful = false;
      result.reason = name + " must be a " + rclcpp::to_string(correctType);
      RCLCPP_WARN_STREAM(get_logger(), result.reason);
      return true;
    }
    int val = param.as_int();
    if (name == "video.exposure_time") {
      mGmslExpTime = val;
      switchAutoExpGainOff();
    } else if (name == "video.auto_exposure_time_range_min") {
      // -1: the camera limit, applied as the camera minimum when the camera range is known
      if (mCamExpTimeLimitMin > 0) {
        sl_tools::fitExposureTime(val, mCamExpTimeLimitMin, mCamExpTimeLimitMax, mCamExpTimeLimitMin);
      }
      if (tMirroringAutoMode) {
        // The grab thread shows the value in use: nothing to apply
        return true;
      }
      mGmslAutoExpTimeRangeMin = val;
      if (val != param.as_int()) {
        // The parameter must show the value in use instead of -1
        mAutoExpRangeParamStale = true;
      }
    } else if (name == "video.auto_exposure_time_range_max") {
      // -1: the camera limit, applied as the camera maximum when the camera range is known
      if (mCamExpTimeLimitMin > 0) {
        sl_tools::fitExposureTime(val, mCamExpTimeLimitMin, mCamExpTimeLimitMax, mCamExpTimeLimitMax);
      }
      if (tMirroringAutoMode) {
        // The grab thread shows the value in use: nothing to apply
        return true;
      }
      mGmslAutoExpTimeRangeMax = val;
      if (val != param.as_int()) {
        // The parameter must show the value in use instead of -1
        mAutoExpRangeParamStale = true;
      }
    } else if (name == "video.exposure_compensation") {
      mGmslExposureComp = val;
    } else if (name == "video.analog_gain") {
      mGmslAnalogGain = val;
      switchAutoExpGainOff();
    } else if (name == "video.auto_analog_gain_range_min") {
      mGmslAnalogGainRangeMin = val;
    } else if (name == "video.auto_analog_gain_range_max") {
      mGmslAnalogGainRangeMax = val;
    } else if (name == "video.digital_gain") {
      mGmslDigitalGain = val;
      switchAutoExpGainOff();
    } else if (name == "video.auto_digital_gain_range_min") {
      mGmslAutoDigitalGainRangeMin = val;
    } else if (name == "video.auto_digital_gain_range_max") {
      mGmslAutoDigitalGainRangeMax = val;
    } else if (name == "video.denoising") {
      mGmslDenoising = val;
    } else if (name == "video.ae_antibanding") {
      mGmslAEAntibanding = val;
    }
    mCamSettingsDirty = true;
    DEBUG_STREAM_DYN_PARAMS("Parameter '" << name << "' correctly set to " << val);
    return true;
  }
  return false;
}

// Helper for USB3 (ZED/ZED2) parameters
bool ZedCamera::handleUsb3Params(
  const rclcpp::Parameter & param,
  rcl_interfaces::msg::SetParametersResult & result)
{
  const std::string & name = param.get_name();
  if (name == "video.brightness" || name == "video.contrast" || name == "video.hue") {
    if (sl_tools::isZEDX(mCamRealModel)) {
      RCLCPP_WARN_STREAM(
        get_logger(),
        "Parameter '" << name << "' not available for " << sl::toString(mCamRealModel).c_str());
      return true;
    }
    rclcpp::ParameterType correctType = rclcpp::ParameterType::PARAMETER_INTEGER;
    if (param.get_type() != correctType) {
      result.successful = false;
      result.reason = name + " must be a " + rclcpp::to_string(correctType);
      RCLCPP_WARN_STREAM(get_logger(), result.reason);
      return true;
    }
    int val = param.as_int();
    if (name == "video.brightness") {
      mCamBrightness = val;
    } else if (name == "video.contrast") {
      mCamContrast = val;
    } else if (name == "video.hue") {
      mCamHue = val;
    }
    mCamSettingsDirty = true;
    DEBUG_STREAM_DYN_PARAMS("Parameter '" << name << "' correctly set to " << val);
    return true;
  }
  return false;
}

// Helper for common video parameters
bool ZedCamera::handleCommonVideoParams(
  const rclcpp::Parameter & param,
  rcl_interfaces::msg::SetParametersResult & result)
{
  const std::string & name = param.get_name();
  if (name == "video.saturation" || name == "video.sharpness" || name == "video.gamma" ||
    name == "video.exposure" || name == "video.gain" || name == "video.whitebalance_temperature")
  {
    rclcpp::ParameterType correctType = rclcpp::ParameterType::PARAMETER_INTEGER;
    if (param.get_type() != correctType) {
      result.successful = false;
      result.reason = name + " must be a " + rclcpp::to_string(correctType);
      RCLCPP_WARN_STREAM(get_logger(), result.reason);
      return true;
    }
    int val = param.as_int();
    if (name == "video.saturation") {
      mCamSaturation = val;
    } else if (name == "video.sharpness") {
      mCamSharpness = val;
    } else if (name == "video.gamma") {
      mCamGamma = val;
    } else if (name == "video.exposure") {
      mCamExposure = val;
      switchAutoExpGainOff();
    } else if (name == "video.gain") {
      mCamGain = val;
      switchAutoExpGainOff();
    } else if (name == "video.whitebalance_temperature") {
      mCamWBTemp = val * 100;
      switchAutoWBOff();
    }
    mCamSettingsDirty = true;
    DEBUG_STREAM_DYN_PARAMS("Parameter '" << name << "' correctly set to " << val);
    return true;
  } else if (name == "video.auto_exposure_gain") {
    rclcpp::ParameterType correctType = rclcpp::ParameterType::PARAMETER_BOOL;
    if (param.get_type() != correctType) {
      result.successful = false;
      result.reason = name + " must be a " + rclcpp::to_string(correctType);
      RCLCPP_WARN_STREAM(get_logger(), result.reason);
      return true;
    }
    bool val = param.as_bool();
    // A request received after the manual value wins over the update of the grab thread
    if (tMirroringAutoMode && val != mCamAutoExpGain) {
      result.successful = false;
      result.reason = name + " changed meanwhile, the newer value is kept";
      return true;
    }
    if (val != mCamAutoExpGain) {
      mTriggerAutoExpGain = true;
    }
    mCamAutoExpGain = val;
    mCamSettingsDirty = true;
    DEBUG_STREAM_DYN_PARAMS("Parameter '" << name << "' correctly set to " << val);
    return true;
  } else if (name == "video.auto_whitebalance") {
    rclcpp::ParameterType correctType = rclcpp::ParameterType::PARAMETER_BOOL;
    if (param.get_type() != correctType) {
      result.successful = false;
      result.reason = name + " must be a " + rclcpp::to_string(correctType);
      RCLCPP_WARN_STREAM(get_logger(), result.reason);
      return true;
    }
    bool val = param.as_bool();
    // A request received after the manual value wins over the update of the grab thread
    if (tMirroringAutoMode && val != mCamAutoWB) {
      result.successful = false;
      result.reason = name + " changed meanwhile, the newer value is kept";
      return true;
    }
    if (val != mCamAutoWB) {
      mTriggerAutoWB = true;
    }
    mCamAutoWB = val;
    mCamSettingsDirty = true;
    DEBUG_STREAM_DYN_PARAMS("Parameter '" << name << "' correctly set to " << val);
    return true;
  } else if (name == "general.pub_frame_rate") {
    rclcpp::ParameterType correctType = rclcpp::ParameterType::PARAMETER_DOUBLE;
    if (param.get_type() != correctType) {
      result.successful = false;
      result.reason = name + " must be a " + rclcpp::to_string(correctType);
      RCLCPP_WARN_STREAM(get_logger(), result.reason);
      return true;
    }
    double val = param.as_double();
    if (val < -1.0 || val > mCamGrabFrameRate) {
      result.successful = false;
      result.reason = name + " must be >= -1 and <= `grab_frame_rate` (0 or -1 = no limit)";
      RCLCPP_WARN_STREAM(get_logger(), result.reason);
      return true;
    }
    mVdPubRateAuto = (val <= 0.0);
    if (mVdPubRateAuto) {
      val = static_cast<double>(mCamGrabFrameRate);
    }
    mVdPubRate = val;
    DEBUG_STREAM_DYN_PARAMS("Parameter '" << name << "' correctly set to " << val);
    return true;
  }
  return false;
}

// Helper for depth-related parameters
bool ZedCamera::handleDepthParams(
  const rclcpp::Parameter & param,
  rcl_interfaces::msg::SetParametersResult & result)
{
  const std::string & name = param.get_name();
  if (name == "depth.point_cloud_freq") {
    rclcpp::ParameterType correctType = rclcpp::ParameterType::PARAMETER_DOUBLE;
    if (param.get_type() != correctType) {
      result.successful = false;
      result.reason = name + " must be a " + rclcpp::to_string(correctType);
      RCLCPP_WARN_STREAM(get_logger(), result.reason);
      return true;
    }
    double val = param.as_double();
    if (val < -1.0 || val > mCamGrabFrameRate) {
      result.successful = false;
      result.reason = name + " must be >= -1 and <= `grab_frame_rate` (0 or -1 = no limit)";
      RCLCPP_WARN_STREAM(get_logger(), result.reason);
      return true;
    }
    if (val <= 0.0) {
      val = static_cast<double>(mCamGrabFrameRate);
    }
    mPcPubRate = val;
    DEBUG_STREAM_DYN_PARAMS("Parameter '" << name << "' correctly set to " << val);
    return true;
  } else if (name == "depth.depth_confidence" || name == "depth.depth_texture_conf") {
    rclcpp::ParameterType correctType = rclcpp::ParameterType::PARAMETER_INTEGER;
    if (param.get_type() != correctType) {
      result.successful = false;
      result.reason = name + " must be a " + rclcpp::to_string(correctType);
      RCLCPP_WARN_STREAM(get_logger(), result.reason);
      return true;
    }
    int val = param.as_int();
    if (name == "depth.depth_confidence") {
      mDepthConf = val;
    } else if (name == "depth.depth_texture_conf") {
      mDepthTextConf = val;
    }

    DEBUG_STREAM_DYN_PARAMS("Parameter '" << name << "' correctly set to " << val);
    return true;
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  } else if (name == "depth.voxel_point_cloud") {
    rclcpp::ParameterType correctType = rclcpp::ParameterType::PARAMETER_BOOL;
    if (param.get_type() != correctType) {
      result.successful = false;
      result.reason = name + " must be a " + rclcpp::to_string(correctType);
      RCLCPP_WARN_STREAM(get_logger(), result.reason);
      return true;
    }
    mVoxelPointCloud = param.as_bool();
    DEBUG_STREAM_DYN_PARAMS(
      "Parameter '" << name << "' correctly set to " <<
        (mVoxelPointCloud ? "TRUE" : "FALSE"));
    return true;
  } else if (name == "depth.voxel_size_mm") {
    rclcpp::ParameterType correctType = rclcpp::ParameterType::PARAMETER_DOUBLE;
    if (param.get_type() != correctType) {
      result.successful = false;
      result.reason = name + " must be a " + rclcpp::to_string(correctType);
      RCLCPP_WARN_STREAM(get_logger(), result.reason);
      return true;
    }
    double voxel_size_mm = param.as_double();
    mVoxelParams.voxel_size = voxel_size_mm <= 0 ?
      static_cast<float>(voxel_size_mm) : static_cast<float>(voxel_size_mm / 1000.0);
    DEBUG_STREAM_DYN_PARAMS(
      "Parameter '" << name << "' correctly set to " << voxel_size_mm << " mm (" <<
        mVoxelParams.voxel_size <<
        " m)");
    return true;
  } else if (name == "depth.voxel_resolution_scale") {
    rclcpp::ParameterType correctType = rclcpp::ParameterType::PARAMETER_DOUBLE;
    if (param.get_type() != correctType) {
      result.successful = false;
      result.reason = name + " must be a " + rclcpp::to_string(correctType);
      RCLCPP_WARN_STREAM(get_logger(), result.reason);
      return true;
    }
    mVoxelParams.resolution_scale = static_cast<float>(param.as_double());
    DEBUG_STREAM_DYN_PARAMS(
      "Parameter '" << name << "' correctly set to " << mVoxelParams.resolution_scale);
    return true;
  } else if (name == "depth.voxel_resolution_mode") {
    rclcpp::ParameterType correctType = rclcpp::ParameterType::PARAMETER_STRING;
    if (param.get_type() != correctType) {
      result.successful = false;
      result.reason = name + " must be a " + rclcpp::to_string(correctType);
      RCLCPP_WARN_STREAM(get_logger(), result.reason);
      return true;
    }
    std::string voxel_mode = param.as_string();
    if (voxel_mode == "FIXED") {
      mVoxelParams.resolution_mode = sl::VOXELIZATION_MODE::FIXED;
    } else if (voxel_mode == "LINEAR") {
      mVoxelParams.resolution_mode = sl::VOXELIZATION_MODE::LINEAR;
    } else {
      mVoxelParams.resolution_mode = sl::VOXELIZATION_MODE::STEREO_UNCERTAINTY;
    }
    DEBUG_STREAM_DYN_PARAMS("Parameter '" << name << "' correctly set to " << voxel_mode);
    return true;
#endif
  } else if (name == "depth.remove_saturated_areas") {
    rclcpp::ParameterType correctType = rclcpp::ParameterType::PARAMETER_BOOL;
    if (param.get_type() != correctType) {
      result.successful = false;
      result.reason = name + " must be a " + rclcpp::to_string(correctType);
      RCLCPP_WARN_STREAM(get_logger(), result.reason);
      return true;
    }
    mRemoveSatAreas = param.as_bool();
    DEBUG_STREAM_DYN_PARAMS(

      "Parameter '"
        << name << "' correctly set to "
        << (mRemoveSatAreas ? "TRUE" : "FALSE"));
    return true;
  }
  return false;
}

// ----> `rosidl::Buffer` CUDA transport

void ZedCamera::initCudaBufferTransport()
{
  mCudaBufferActive = false;

  if (mBufferBackend != "cuda") {
    RCLCPP_INFO(get_logger(), " * Buffer transport: CPU [general.buffer_backend: 'cpu']");
    return;
  }

#ifdef FOUND_CUDA_BUFFER
  std::string rmw_reason;
  if (!sl_tools::isCudaBufferRmwSupported(rmw_get_implementation_identifier(), rmw_reason)) {
    RCLCPP_INFO_STREAM(
      get_logger(),
      " * Buffer transport: CPU [CUDA zero-copy not available: " << rmw_reason << "]");
    return;
  }

  std::vector<std::string> installed;
  if (!sl_tools::isCudaBufferBackendInstalled(installed)) {
    std::string list;
    for (const auto & name : installed) {
      list += (list.empty() ? "" : ", ") + name;
    }
    RCLCPP_WARN_STREAM(
      get_logger(),
      " * Buffer transport: CPU [the '" << sl_tools::CUDA_BUFFER_BACKEND
                                        << "' buffer backend plugin is not installed. "
                                        << "Installed backends: [" << list
                                        << "]. Build the 'cuda_buffer_backend' package from "
                                        << "source in your workspace "
                                        << "(https://github.com/ros2/rosidl_buffer_backends) "
                                        << "to enable the CUDA zero-copy transport. Do not "
                                        << "install its Debian package: it is built for the "
                                        << "CUDA 12 runtime and the NVIDIA desktop drivers]");
    return;
  }

  mCudaBuffer = std::make_unique<sl_tools::CudaBufferTransport>();
  std::string err;
  // The data are retrieved on the default stream of the ZED SDK and the copies
  // wait for its GPU work. Retrieving on the transport stream is not safe: the
  // ZED SDK reuses the source memory of a retrieve in the following retrieves
  // and grabs, which do not wait for the transport stream, and the published
  // left and right images could then be the same image (issue #464).
  // The copies are made before the next retrieve (`mVdMutex`, `mPcMutex`).
  if (!mCudaBuffer->init(mZed->getCUDAContext(), mZed->getCUDAStream(), false, err)) {
    RCLCPP_WARN_STREAM(
      get_logger(),
      " * Buffer transport: CPU [CUDA zero-copy initialization failed: " << err << "]");
    mCudaBuffer.reset();
    return;
  }

  mCudaBufferActive = true;
  RCLCPP_INFO(
    get_logger(),
    " * Buffer transport: CUDA zero-copy [automatic CPU fallback for subscribers "
    "that cannot use it]");
  if (mQos.durability() == rclcpp::DurabilityPolicy::TransientLocal) {
    RCLCPP_WARN(
      get_logger(),
      "   The CUDA zero-copy transport does not support the TRANSIENT_LOCAL "
      "durability: CPU data will be published");
  }
#else
  RCLCPP_INFO(
    get_logger(),
    " * Buffer transport: CPU [CUDA zero-copy not available: it requires ROS 2 "
    "Lyrical or newer with the 'cuda_buffer' package]");
#endif
}

void ZedCamera::resetCudaBufferTransport()
{
  mCudaBufferActive = false;
#ifdef FOUND_CUDA_BUFFER
  mCudaBuffer.reset();
#endif
}

bool ZedCamera::downloadGpuMat(const sl::Mat & gpu, sl::Mat & cpu)
{
  std::string err;
  bool ok = false;
#ifdef FOUND_CUDA_BUFFER
  if (mCudaBuffer) {
    ok = mCudaBuffer->download(gpu, cpu, err);
  } else
#endif
  {
    sl::ERROR_CODE sl_err = gpu.copyTo(cpu, sl::COPY_TYPE::GPU_CPU);
    ok = (sl_err == sl::ERROR_CODE::SUCCESS);
    err = sl::toString(sl_err).c_str();
  }

  if (!ok) {
    RCLCPP_WARN_STREAM_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Cannot copy the GPU data to CPU: " << err);
  }
  return ok;
}

bool ZedCamera::publishCudaImage(
  const sl::Mat & img, const adaptedImagePub & pubImg,
  const std::string & imgFrameId, const rclcpp::Time & stamp)
{
#ifdef FOUND_CUDA_BUFFER
  if (!mCudaBuffer || !pubImg) {
    return false;
  }

  auto msg = std::make_unique<sensor_msgs::msg::Image>();
  msg->header.stamp = stamp;
  msg->header.frame_id = imgFrameId;

  std::string err;
  if (!mCudaBuffer->toImageMsg(img, *msg, err)) {
    RCLCPP_WARN_STREAM_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Cannot publish CUDA data on '" << pubImg->get_topic_name() << "': " << err
                                      << ". Publishing CPU data.");
    return false;
  }

  DEBUG_STREAM_VD(" * Publishing CUDA IMAGE message on " << pubImg->get_topic_name());
  pubImg->publish(std::move(msg));
  return true;
#else
  (void)img;
  (void)pubImg;
  (void)imgFrameId;
  (void)stamp;
  return false;
#endif
}

void ZedCamera::publishGpuImage(
  const sl::Mat & img, const adaptedImagePub & ipcPubImg,
  const image_transport::Publisher & itPubImg,
  const std::string & imgFrameId, const rclcpp::Time & stamp)
{
  sl_tools::BufferRoute route = sl_tools::getBufferRoute(ipcPubImg);
  if (route.cuda && !publishCudaImage(img, ipcPubImg, imgFrameId, stamp)) {
    route.cpu = true;
  }

  // The compression plugins of image_transport require CPU data
  const bool it_sub = itPubImg.getNumSubscribers() > 0;
  if (!route.cpu && !it_sub) {
    return;
  }

  stereolabs::StampedSlMat cpu_msg;
  if (!downloadGpuMat(img, cpu_msg.mat)) {
    return;
  }

  if (it_sub) {
    itPubImg.publish(sl_tools::imageToROSmsg(cpu_msg.mat, imgFrameId, stamp, false));
  }

  if (route.cpu) {
    cpu_msg.frame_id = imgFrameId;
    cpu_msg.stamp = stamp;
    ipcPubImg->publish(std::move(cpu_msg));
  }
}

void ZedCamera::publishGpuStereoImages(
  const sl::Mat & left, const sl::Mat & right,
  const adaptedImagePub & ipcPubImg, const image_transport::Publisher & itPubImg,
  const rclcpp::Time & t)
{
  const auto stamp = mUsePubTimestamps ? get_clock()->now() : t;
  DEBUG_STREAM_VD(" * Publishing SIDE-BY-SIDE message from GPU data");
  try {
    sl_tools::BufferRoute route = sl_tools::getBufferRoute(ipcPubImg);
#ifdef FOUND_CUDA_BUFFER
    if (route.cuda && mCudaBuffer) {
      auto msg = std::make_unique<sensor_msgs::msg::Image>();
      msg->header.stamp = stamp;
      msg->header.frame_id = mCenterFrameId;
      std::string err;
      if (mCudaBuffer->toStereoImageMsg(left, right, *msg, err)) {
        ipcPubImg->publish(std::move(msg));
      } else {
        RCLCPP_WARN_STREAM_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Cannot publish CUDA data on '" << ipcPubImg->get_topic_name() << "': " << err
                                          << ". Publishing CPU data.");
        route.cpu = true;
      }
    } else
#endif
    {
      route.cpu |= route.cuda;
    }

    // The compression plugins of image_transport require CPU data
    const bool it_sub = itPubImg.getNumSubscribers() > 0;
    if (!route.cpu && !it_sub) {
      return;
    }

    sl::Mat left_cpu, right_cpu;
    if (!downloadGpuMat(left, left_cpu) || !downloadGpuMat(right, right_cpu)) {
      return;
    }
    auto combined = sl_tools::imagesToROSmsg(left_cpu, right_cpu, mCenterFrameId, stamp, false);

    if (route.cpu) {
      if (it_sub) {
        ipcPubImg->publish(std::make_unique<sensor_msgs::msg::Image>(*combined));
      } else {
        ipcPubImg->publish(std::move(combined));
      }
    }
    if (it_sub) {
      itPubImg.publish(std::move(combined));
    }
  } catch (std::system_error & e) {
    DEBUG_STREAM_COMM(" * Message publishing exception: " << e.what());
  } catch (...) {
    DEBUG_STREAM_COMM(" * Message publishing generic exception: ");
  }
}

void ZedCamera::publishGpuPointCloud(const rclcpp::Time & stamp)
{
#ifdef FOUND_CUDA_BUFFER
  // ----> Find the publisher of the uncompressed point cloud
  pointcloudPub raw_pub;
  // Subscribers of the compressed point cloud transports
  size_t compressed_sub_count = 0;
#ifdef FOUND_POINT_CLOUD_TRANSPORT
  try {
    for (const auto & [transport, pub] : mPubCloud.getPublishers()) {
      if (transport == "raw") {
        raw_pub = std::dynamic_pointer_cast<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>>(pub);
      } else if (pub) {
        compressed_sub_count += pub->get_subscription_count();
      }
    }
  } catch (...) {
    rcutils_reset_error();
    DEBUG_STREAM_PC(" * [publishGpuPointCloud] Exception while counting subscribers");
    return;
  }
#else
  raw_pub = mPubCloud;
#endif
  // <---- Find the publisher of the uncompressed point cloud

  sl_tools::BufferRoute route = sl_tools::getBufferRoute(raw_pub);
  if (route.cuda && compressed_sub_count > 0) {
    // point_cloud_transport publishes the same CPU message on all the
    // transports: the uncompressed one cannot receive a CUDA-backed message
    // without being published twice.
    route.cuda = false;
    route.cpu = true;
  }

  if (route.cuda && mCudaBuffer) {
    auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
    msg->header.stamp = stamp;
    msg->header.frame_id = mPointCloudFrameId;
    int val = 1;
    msg->is_bigendian = !(*reinterpret_cast<char *>(&val) == 1);
    msg->is_dense = false;

    // Set the fields with an empty cloud to not allocate CPU memory
    sensor_msgs::PointCloud2Modifier modifier(*msg);
    modifier.setPointCloud2Fields(
      4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
      sensor_msgs::msg::PointField::FLOAT32, "z", 1,
      sensor_msgs::msg::PointField::FLOAT32, "rgb", 1,
      sensor_msgs::msg::PointField::FLOAT32);
    msg->width = mMatCloud.getWidth();
    msg->height = mMatCloud.getHeight();
    msg->row_step = msg->width * msg->point_step;

    std::string err;
    if (mCudaBuffer->toPointCloudData(mMatCloud, *msg, err)) {
      DEBUG_PC(" * [publishGpuPointCloud] Publishing CUDA POINT CLOUD message");
      try {
        raw_pub->publish(std::move(msg));
      } catch (std::system_error & e) {
        DEBUG_STREAM_PC(" * [publishGpuPointCloud] Message publishing exception: " << e.what());
      } catch (...) {
        DEBUG_STREAM_PC(" * [publishGpuPointCloud] Message publishing generic exception");
      }
    } else {
      RCLCPP_WARN_STREAM_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Cannot publish CUDA data on '" << raw_pub->get_topic_name() << "': " << err
                                        << ". Publishing CPU data.");
      route.cpu = true;
    }
  } else {
    route.cpu |= route.cuda;
  }

  if (route.cpu || compressed_sub_count > 0) {
    publishCpuPointCloud(stamp);
  }
#else
  publishCpuPointCloud(stamp);
#endif
}
// <---- `rosidl::Buffer` CUDA transport

} // namespace stereolabs
