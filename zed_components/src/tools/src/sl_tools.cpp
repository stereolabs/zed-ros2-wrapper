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

#include <float.h>
#include <sys/stat.h>
#include <unistd.h> // getuid

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <thread>
#include <vector>

#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "sl_tools.hpp"

namespace sl_tools
{
std::vector<float> convertRodrigues(sl::float3 r)
{
  float theta = sqrt(r.x * r.x + r.y * r.y + r.z * r.z);

  std::vector<float> R = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};

  if (theta < FLT_EPSILON) {
    return R;
  } else {
    float c = cos(theta);
    float s = sin(theta);
    float c1 = 1.f - c;
    float itheta = theta ? 1.f / theta : 0.f;

    r *= itheta;

    std::vector<float> rrt = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};

    float * p = rrt.data();
    p[0] = r.x * r.x;
    p[1] = r.x * r.y;
    p[2] = r.x * r.z;
    p[3] = r.x * r.y;
    p[4] = r.y * r.y;
    p[5] = r.y * r.z;
    p[6] = r.x * r.z;
    p[7] = r.y * r.z;
    p[8] = r.z * r.z;

    std::vector<float> r_x = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
    p = r_x.data();
    p[0] = 0;
    p[1] = -r.z;
    p[2] = r.y;
    p[3] = r.z;
    p[4] = 0;
    p[5] = -r.x;
    p[6] = -r.y;
    p[7] = r.x;
    p[8] = 0;

    // R = cos(theta)*I + (1 - cos(theta))*r*rT + sin(theta)*[r_x]

    sl::Matrix3f eye;
    eye.setIdentity();

    sl::Matrix3f sl_R(R.data());
    sl::Matrix3f sl_rrt(rrt.data());
    sl::Matrix3f sl_r_x(r_x.data());

    sl_R = eye * c + sl_rrt * c1 + sl_r_x * s;

    R[0] = sl_R.r00;
    R[1] = sl_R.r01;
    R[2] = sl_R.r02;
    R[3] = sl_R.r10;
    R[4] = sl_R.r11;
    R[5] = sl_R.r12;
    R[6] = sl_R.r20;
    R[7] = sl_R.r21;
    R[8] = sl_R.r22;
  }

  return R;
}

std::string getFullFilePath(const std::string & file_name)
{
  std::string new_filename;
  if (file_name.front() == '~') {
    const char * home_env = std::getenv("HOME");
    std::string home_path = home_env ? home_env : "/tmp";
    if (!home_path.empty()) {
      new_filename = home_path;
      new_filename += file_name.substr(1, file_name.size() - 1);
    }
  } else {
    new_filename = file_name;
  }

  std::filesystem::path path(new_filename);
  auto abs_path = std::filesystem::absolute(path);
  return abs_path.string();
}

std::string getSDKVersion(int & major, int & minor, int & sub_minor)
{
  std::string ver = sl::Camera::getSDKVersion().c_str();
  std::vector<std::string> strings;
  std::istringstream f(ver);
  std::string s;

  while (getline(f, s, '.')) {
    strings.push_back(s);
  }

  major = 0;
  minor = 0;
  sub_minor = 0;

  switch (strings.size()) {
    case 3:
      sub_minor = std::stoi(strings[2]);

    case 2:
      minor = std::stoi(strings[1]);

    case 1:
      major = std::stoi(strings[0]);
  }

  return ver;
}

namespace
{
std::atomic<int64_t> g_sdk_live_time_offset_ns{0};
std::atomic<bool> g_sdk_replay_mode{false};
}  // namespace

void setSdkLiveTimeOffsetNs(int64_t offset_ns)
{
  g_sdk_live_time_offset_ns.store(offset_ns, std::memory_order_relaxed);
}

int64_t getSdkLiveTimeOffsetNs()
{
  return g_sdk_live_time_offset_ns.load(std::memory_order_relaxed);
}

void setSdkReplayMode(bool isReplay)
{
  g_sdk_replay_mode.store(isReplay, std::memory_order_relaxed);
}

bool getSdkReplayMode()
{
  return g_sdk_replay_mode.load(std::memory_order_relaxed);
}

rclcpp::Time slTime2Ros(sl::Timestamp t, rcl_clock_type_t clock_type)
{
  const bool replay = g_sdk_replay_mode.load(std::memory_order_relaxed);
  const int64_t offset =
    replay ? 0 : g_sdk_live_time_offset_ns.load(std::memory_order_relaxed);
  if (offset == 0) {
    uint64_t ts_nsec = t.getNanoseconds();
    uint32_t sec = static_cast<uint32_t>(ts_nsec / 1000000000);
    uint32_t nsec = static_cast<uint32_t>(ts_nsec % 1000000000);
    return rclcpp::Time(sec, nsec, clock_type);
  }
  const int64_t ts_nsec =
    static_cast<int64_t>(t.getNanoseconds()) + offset;
  return rclcpp::Time(ts_nsec, clock_type);
}

sl::Timestamp rosTime2Sl(const rclcpp::Time & t)
{
  const bool replay = g_sdk_replay_mode.load(std::memory_order_relaxed);
  const int64_t offset =
    replay ? 0 : g_sdk_live_time_offset_ns.load(std::memory_order_relaxed);
  const int64_t ts_nsec = static_cast<int64_t>(t.nanoseconds()) - offset;
  sl::Timestamp ts;
  ts.setNanoseconds(static_cast<uint64_t>(ts_nsec < 0 ? 0 : ts_nsec));
  return ts;
}

std::unique_ptr<sensor_msgs::msg::Image> imageToROSmsg(
  const sl::Mat & img, const std::string & frameId, const rclcpp::Time & t, bool use_pub_timestamp)
{
  std::unique_ptr<sensor_msgs::msg::Image> imgMessage = std::make_unique<sensor_msgs::msg::Image>();

  imgMessage->header.stamp = use_pub_timestamp ? rclcpp::Clock().now() : t;
  imgMessage->header.frame_id = frameId;
  imgMessage->height = img.getHeight();
  imgMessage->width = img.getWidth();

  int num = 1;  // for endianness detection
  imgMessage->is_bigendian = !(*reinterpret_cast<char *>(&num) == 1);

  imgMessage->step = img.getStepBytes();

  size_t size = imgMessage->step * imgMessage->height;

  uint8_t * data_ptr = nullptr;

  sl::MAT_TYPE dataType = img.getDataType();

  switch (dataType) {
    case sl::MAT_TYPE::F32_C1: /**< float 1 channel.*/
      imgMessage->encoding = sensor_msgs::image_encodings::TYPE_32FC1;
      data_ptr = reinterpret_cast<uint8_t *>(img.getPtr<sl::float1>());
      break;

    case sl::MAT_TYPE::F32_C2: /**< float 2 channels.*/
      imgMessage->encoding = sensor_msgs::image_encodings::TYPE_32FC2;
      data_ptr = reinterpret_cast<uint8_t *>(img.getPtr<sl::float2>());
      break;

    case sl::MAT_TYPE::F32_C3: /**< float 3 channels.*/
      imgMessage->encoding = sensor_msgs::image_encodings::TYPE_32FC3;
      data_ptr = reinterpret_cast<uint8_t *>(img.getPtr<sl::float3>());
      break;

    case sl::MAT_TYPE::F32_C4: /**< float 4 channels.*/
      imgMessage->encoding = sensor_msgs::image_encodings::TYPE_32FC4;
      data_ptr = reinterpret_cast<uint8_t *>(img.getPtr<sl::float4>());
      break;

    case sl::MAT_TYPE::U8_C1: /**< unsigned char 1 channel.*/
      imgMessage->encoding = sensor_msgs::image_encodings::MONO8;
      data_ptr = reinterpret_cast<uint8_t *>(img.getPtr<sl::uchar1>());
      break;

    case sl::MAT_TYPE::U8_C2: /**< unsigned char 2 channels.*/
      imgMessage->encoding = sensor_msgs::image_encodings::TYPE_8UC2;
      data_ptr = reinterpret_cast<uint8_t *>(img.getPtr<sl::uchar2>());
      break;

    case sl::MAT_TYPE::U8_C3: /**< unsigned char 3 channels.*/
      imgMessage->encoding = sensor_msgs::image_encodings::BGR8;
      data_ptr = reinterpret_cast<uint8_t *>(img.getPtr<sl::uchar3>());
      break;

    case sl::MAT_TYPE::U8_C4: /**< unsigned char 4 channels.*/
      imgMessage->encoding = sensor_msgs::image_encodings::BGRA8;
      data_ptr = reinterpret_cast<uint8_t *>(img.getPtr<sl::uchar4>());
      break;

    default:
      RCLCPP_ERROR(
        rclcpp::get_logger("sl_tools"),
        "imageToROSmsg: unsupported MAT_TYPE %d", static_cast<int>(dataType));
      return imgMessage;
  }

  if (data_ptr == nullptr) {
    RCLCPP_ERROR(
      rclcpp::get_logger("sl_tools"),
      "imageToROSmsg: getPtr returned nullptr (GPU-only or unallocated Mat)");
    return imgMessage;
  }

  imgMessage->data = std::vector<uint8_t>(data_ptr, data_ptr + size);

  return imgMessage;
}

std::unique_ptr<sensor_msgs::msg::Image> imagesToROSmsg(
  const sl::Mat & left, const sl::Mat & right, const std::string & frameId,
  const rclcpp::Time & t, bool use_pub_timestamp)
{
  std::unique_ptr<sensor_msgs::msg::Image> imgMsgPtr = std::make_unique<sensor_msgs::msg::Image>();

  if (
    left.getWidth() != right.getWidth() || left.getHeight() != right.getHeight() ||
    left.getChannels() != right.getChannels() || left.getDataType() != right.getDataType())
  {
    return imgMsgPtr;
  }

  imgMsgPtr->header.stamp = use_pub_timestamp ? rclcpp::Clock().now() : t;
  imgMsgPtr->header.frame_id = frameId;
  imgMsgPtr->height = left.getHeight();
  imgMsgPtr->width = 2 * left.getWidth();

  int num = 1;  // for endianness detection
  imgMsgPtr->is_bigendian = !(*reinterpret_cast<char *>(&num) == 1);

  imgMsgPtr->step = 2 * left.getStepBytes();

  size_t size = imgMsgPtr->step * imgMsgPtr->height;
  imgMsgPtr->data.resize(size);

  sl::MAT_TYPE dataType = left.getDataType();

  char * srcL;
  char * srcR;

  switch (dataType) {
    case sl::MAT_TYPE::F32_C1: /**< float 1 channel.*/
      imgMsgPtr->encoding = sensor_msgs::image_encodings::TYPE_32FC1;
      srcL = reinterpret_cast<char *>(left.getPtr<sl::float1>());
      srcR = reinterpret_cast<char *>(right.getPtr<sl::float1>());
      break;

    case sl::MAT_TYPE::F32_C2: /**< float 2 channels.*/
      imgMsgPtr->encoding = sensor_msgs::image_encodings::TYPE_32FC2;
      srcL = reinterpret_cast<char *>(left.getPtr<sl::float2>());
      srcR = reinterpret_cast<char *>(right.getPtr<sl::float2>());
      break;

    case sl::MAT_TYPE::F32_C3: /**< float 3 channels.*/
      imgMsgPtr->encoding = sensor_msgs::image_encodings::TYPE_32FC3;
      srcL = reinterpret_cast<char *>(left.getPtr<sl::float3>());
      srcR = reinterpret_cast<char *>(right.getPtr<sl::float3>());
      break;

    case sl::MAT_TYPE::F32_C4: /**< float 4 channels.*/
      imgMsgPtr->encoding = sensor_msgs::image_encodings::TYPE_32FC4;
      srcL = reinterpret_cast<char *>(left.getPtr<sl::float4>());
      srcR = reinterpret_cast<char *>(right.getPtr<sl::float4>());
      break;

    case sl::MAT_TYPE::U8_C1: /**< unsigned char 1 channel.*/
      imgMsgPtr->encoding = sensor_msgs::image_encodings::MONO8;
      srcL = reinterpret_cast<char *>(left.getPtr<sl::uchar1>());
      srcR = reinterpret_cast<char *>(right.getPtr<sl::uchar1>());
      break;

    case sl::MAT_TYPE::U8_C2: /**< unsigned char 2 channels.*/
      imgMsgPtr->encoding = sensor_msgs::image_encodings::TYPE_8UC2;
      srcL = reinterpret_cast<char *>(left.getPtr<sl::uchar2>());
      srcR = reinterpret_cast<char *>(right.getPtr<sl::uchar2>());
      break;

    case sl::MAT_TYPE::U8_C3: /**< unsigned char 3 channels.*/
      imgMsgPtr->encoding = sensor_msgs::image_encodings::BGR8;
      srcL = reinterpret_cast<char *>(left.getPtr<sl::uchar3>());
      srcR = reinterpret_cast<char *>(right.getPtr<sl::uchar3>());
      break;

    case sl::MAT_TYPE::U8_C4: /**< unsigned char 4 channels.*/
      imgMsgPtr->encoding = sensor_msgs::image_encodings::BGRA8;
      srcL = reinterpret_cast<char *>(left.getPtr<sl::uchar4>());
      srcR = reinterpret_cast<char *>(right.getPtr<sl::uchar4>());
      break;

    default:
      RCLCPP_ERROR(
        rclcpp::get_logger("sl_tools"),
        "imagesToROSmsg: unsupported MAT_TYPE %d", static_cast<int>(dataType));
      return imgMsgPtr;
  }

  if (srcL == nullptr || srcR == nullptr) {
    RCLCPP_ERROR(
      rclcpp::get_logger("sl_tools"),
      "imagesToROSmsg: getPtr returned nullptr (GPU-only or unallocated Mat)");
    return imgMsgPtr;
  }

  char * dest = reinterpret_cast<char *>((&imgMsgPtr->data[0]));

  for (int i = 0; i < left.getHeight(); i++) {
    memcpy(dest, srcL, left.getStepBytes());
    dest += left.getStepBytes();
    memcpy(dest, srcR, right.getStepBytes());
    dest += right.getStepBytes();

    srcL += left.getStepBytes();
    srcR += right.getStepBytes();
  }

  return imgMsgPtr;
}

std::string qos2str(rmw_qos_history_policy_t qos)
{
  if (qos == RMW_QOS_POLICY_HISTORY_KEEP_LAST) {
    return "KEEP_LAST";
  }

  if (qos == RMW_QOS_POLICY_HISTORY_KEEP_ALL) {
    return "KEEP_ALL";
  }

  return "Unknown QoS value";
}

std::string qos2str(rmw_qos_reliability_policy_t qos)
{
  if (qos == RMW_QOS_POLICY_RELIABILITY_RELIABLE) {
    return "RELIABLE";
  }

  if (qos == RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT) {
    return "BEST_EFFORT";
  }

  return "Unknown QoS value";
}

std::string qos2str(rmw_qos_durability_policy_t qos)
{
  if (qos == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL) {
    return "TRANSIENT_LOCAL";
  }

  if (qos == RMW_QOS_POLICY_DURABILITY_VOLATILE) {
    return "VOLATILE";
  }

  return "Unknown QoS value";
}

inline bool contains(const std::vector<sl::float2> & poly, sl::float2 test)
{
  int i, j;
  bool c = false;
  const int nvert = poly.size();
  for (i = 0, j = nvert - 1; i < nvert; j = i++) {
    if (
      ((poly[i].y > test.y) != (poly[j].y > test.y)) &&
      (test.x <
      (poly[j].x - poly[i].x) * (test.y - poly[i].y) / (poly[j].y - poly[i].y) + poly[i].x))
    {
      c = !c;
    }
  }
  return c;
}

bool generateROI(const std::vector<sl::float2> & poly, sl::Mat & out_roi)
{
  if (poly.size() < 3) {
    out_roi = sl::Mat();
    return false;
  }

  // Set each pixel to valid
  //std::cerr << "Setting ROI mask to full valid" << std::endl;
  out_roi.setTo<sl::uchar1>(255, sl::MEM::CPU);

  // ----> De-normalize coordinates
  size_t w = out_roi.getWidth();
  size_t h = out_roi.getHeight();

  //std::cerr << "De-normalize coordinates" << std::endl;
  //std::cerr << "Image resolution: " << w << "x" << h << std::endl;
  //std::cerr << "Polygon size: " << poly.size() << std::endl;
  std::vector<sl::float2> poly_img;
  size_t idx = 0;
  for (auto & it : poly) {
    sl::float2 pt;
    pt.x = it.x * w;
    pt.y = it.y * h;

    if (pt.x >= w) {
      pt.x = (w - 1);
    }
    if (pt.y >= h) {
      pt.y = (h - 1);
    }

    poly_img.push_back(pt);

    //std::cerr << "Pushed pt #: " << idx << std::endl;
    ++idx;
  }
  // <---- De-normalize coordinates

  // ----> Unset ROI pixels outside the polygon
  //std::cerr << "Unset ROI pixels outside the polygon" << std::endl;
  //std::cerr << "Set mask" << std::endl;
  for (int v = 0; v < h; v++) {
    for (int u = 0; u < w; u++) {
      if (!contains(poly_img, sl::float2(u, v))) {
        out_roi.setValue<sl::uchar1>(u, v, 0, sl::MEM::CPU);
      }
    }
  }
  //std::cerr << "Mask ready" << std::endl;
  //std::cerr << "ROI resolution: " << w << "x" << h << std::endl;
  // <---- Unset ROI pixels outside the polygon

  return true;
}

std::vector<int> parseStringVector_int(
  const std::string & input,
  std::string & error_return)
{
  std::vector<int> result;

  if (input == "[]") {
    error_return = "";
    return result;
  }

  if (input.empty() || input.front() != '[' || input.back() != ']') {
    error_return = "Vector string must start with [ and end with ]";
    return result;
  }

  std::string trimmed = input;
  trimmed.erase(
    std::remove(trimmed.begin(), trimmed.end(), '['),
    trimmed.end());
  trimmed.erase(
    std::remove(trimmed.begin(), trimmed.end(), ']'),
    trimmed.end());

  std::stringstream ss(trimmed);
  std::string token;
  while (std::getline(ss, token, ',')) {
    // Trim leading and trailing whitespace
    token.erase(0, token.find_first_not_of(" \t\n\r"));
    token.erase(token.find_last_not_of(" \t\n\r") + 1);

    if (token.empty()) {
      continue;
    }

    try {
      int value = std::stoi(token);
      result.push_back(value);
    } catch (const std::exception & e) {
      error_return = "Failed to parse integer: " + token;
      return result;
    }
  }
  error_return = "";
  return result;
}

std::vector<std::vector<float>> parseStringMultiVector_float(
  const std::string & input, std::string & error_return)
{
  std::vector<std::vector<float>> result;

  std::stringstream input_ss(input);
  int depth = 0;
  std::vector<float> current_vector;
  while (!!input_ss && !input_ss.eof()) {
    switch (input_ss.peek()) {
      case EOF:
        break;
      case '[':
        depth++;
        if (depth > 2) {
          error_return = "Array depth greater than 2";
          return result;
        }
        input_ss.get();
        current_vector.clear();
        break;
      case ']':
        depth--;
        if (depth < 0) {
          error_return = "More close ] than open [";
          return result;
        }
        input_ss.get();
        if (depth == 1) {
          result.push_back(current_vector);
        }
        break;
      case ',':
      case ' ':
      case '\t':
        input_ss.get();
        break;
      default:  // All other characters should be part of the numbers.
        if (depth != 2) {
          std::stringstream err_ss;
          err_ss << "Numbers at depth other than 2. Char was '" << char(input_ss.peek()) << "'.";
          error_return = err_ss.str();
          return result;
        }
        float value;
        input_ss >> value;
        if (!!input_ss) {
          current_vector.push_back(value);
        }
        break;
    }
  }

  if (depth != 0) {
    error_return = "Unterminated vector string.";
  } else {
    error_return = "";
  }

  return result;
}

std::string threadSched2Str(int thread_sched_policy)
{
  switch (thread_sched_policy) {
    case SCHED_OTHER:
      return "SCHED_OTHER";
    case SCHED_FIFO:
      return "SCHED_FIFO";
    case SCHED_RR:
      return "SCHED_RR";
#ifdef __USE_GNU
    case SCHED_BATCH:
      return "SCHED_BATCH";
    case SCHED_ISO:
      return "SCHED_ISO";
    case SCHED_IDLE:
      return "SCHED_IDLE";
    case SCHED_DEADLINE:
      return "SCHED_DEADLINE";
#endif
    default:
      return "";
  }
}

bool checkRoot()
{
  if (getuid()) {
    return false;
  } else {
    return true;
  }
}

bool ReadCocoYaml(
  const std::string & label_file, std::unordered_map<std::string,
  std::string> & out_labels)
{
  // Open the YAML file
  std::ifstream file(label_file.c_str());
  if (!file.is_open()) {
    return false;
  }

  // Read the file line by line
  std::string line;
  std::vector<std::string> lines;
  while (std::getline(file, line)) {
    lines.push_back(line);
  }

  // Find the start and end of the names section
  std::size_t start = 0;
  std::size_t end = 0;
  for (std::size_t i = 0; i < lines.size(); i++) {
    if (lines[i].find("names:") != std::string::npos) {
      start = i + 1;
    } else if (start > 0 && lines[i].find(':') == std::string::npos) {
      end = i;
      break;
    }
  }

  // Extract the labels
  for (std::size_t i = start; i < end; i++) {
    std::stringstream ss(lines[i]);
    std::string class_id, label;
    std::getline(ss, class_id, ':'); // Extract the number before the delimiter
    // ---> remove heading spaces and tabs
    class_id.erase(remove(class_id.begin(), class_id.end(), ' '), class_id.end());
    class_id.erase(remove(class_id.begin(), class_id.end(), '\t'), class_id.end());
    // <--- remove heading spaces and tabs
    std::getline(ss, label); // Extract the string after the delimiter
    out_labels[class_id] = label;
  }

  return true;
}


bool isZED(sl::MODEL camModel)
{
  if (camModel == sl::MODEL::ZED) {
    return true;
  }
  return false;
}

bool isZEDM(sl::MODEL camModel)
{
  if (camModel == sl::MODEL::ZED_M) {
    return true;
  }
  return false;
}

bool isZED2OrZED2i(sl::MODEL camModel)
{
  if (camModel == sl::MODEL::ZED2) {
    return true;
  }
  if (camModel == sl::MODEL::ZED2i) {
    return true;
  }
  return false;
}

bool isZEDX(sl::MODEL camModel)
{
  if (camModel == sl::MODEL::ZED_X) {
    return true;
  }
  if (camModel == sl::MODEL::ZED_XM) {
    return true;
  }
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
  if (camModel == sl::MODEL::ZED_X_NANO) {
    return true;
  }
#endif
  if (camModel == sl::MODEL::VIRTUAL_ZED_X) {
    return true;
  }
  return false;
}

std::string cameraModelLaunchValue(sl::MODEL camModel)
{
  switch (camModel) {
    case sl::MODEL::ZED: return "zed";
    case sl::MODEL::ZED_M: return "zedm";
    case sl::MODEL::ZED2: return "zed2";
    case sl::MODEL::ZED2i: return "zed2i";
    case sl::MODEL::ZED_X: return "zedx";
    case sl::MODEL::ZED_XM: return "zedxm";
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 53
    case sl::MODEL::ZED_X_NANO: return "zedxnano";
#endif
    case sl::MODEL::ZED_X_HDR: return "zedxhdr";
    case sl::MODEL::ZED_X_HDR_MINI: return "zedxhdrmini";
    case sl::MODEL::ZED_X_HDR_MAX: return "zedxhdrmax";
    case sl::MODEL::VIRTUAL_ZED_X: return "virtual";
    case sl::MODEL::ZED_XONE_GS: return "zedxonegs";
    case sl::MODEL::ZED_XONE_UHD: return "zedxone4k";
    case sl::MODEL::ZED_XONE_HDR: return "zedxonehdr";
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 55
    case sl::MODEL::ZED_XONE_CORE: return "zedxonecore";
#endif
    default: return "";
  }
}

bool findDeviceBySerial(
  const std::vector<sl::DeviceProperties> & devices, int serial,
  sl::MODEL & model)
{
  if (serial <= 0) {
    return false;
  }
  for (const auto & dev : devices) {
    if (dev.serial_number == static_cast<unsigned int>(serial)) {
      model = dev.camera_model;
      return true;
    }
  }
  return false;
}

bool isZEDXHDR(sl::MODEL camModel)
{
  return camModel == sl::MODEL::ZED_X_HDR ||
         camModel == sl::MODEL::ZED_X_HDR_MINI ||
         camModel == sl::MODEL::ZED_X_HDR_MAX;
}

bool isNeuralDepthMode(sl::DEPTH_MODE mode)
{
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
  if (mode == sl::DEPTH_MODE::NEURAL_MAX) {
    return true;
  }
#endif
  return mode == sl::DEPTH_MODE::NEURAL_LIGHT ||
         mode == sl::DEPTH_MODE::NEURAL ||
         mode == sl::DEPTH_MODE::NEURAL_PLUS;
}

bool fitExposureTime(int & value, int min, int max, int limit)
{
  if (value <= 0) {
    value = limit;
    return false;
  }
  const int fitted = std::clamp(value, min, max);
  const bool changed = fitted != value;
  value = fitted;
  return changed;
}

std::string checkExposureTime(const std::string & paramName, int value, int min, int max)
{
  if (min < 0 || value <= 0 || (value >= min && value <= max)) {
    return std::string();
  }
  return "'" + paramName + "' must be in [" + std::to_string(min) + ", " + std::to_string(max) +
         "] us, the exposure time range of the camera in its current video mode: " +
         std::to_string(value) + " is not applied";
}

bool isVideoSettingRejected(sl::ERROR_CODE err)
{
  // FAILURE: the camera refused the value (ZED SDK >= 5.6). Some cameras also
  // return it for a setting they do not support (e.g. AE_ANTIBANDING on a ZED X
  // Mini with JetPack 7.2). Older ZED SDK versions also return it for a
  // transient communication error, which must be retried.
#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 56
  if (err == sl::ERROR_CODE::FAILURE) {
    return true;
  }
#endif
  return err == sl::ERROR_CODE::INVALID_FUNCTION_PARAMETERS ||
         err == sl::ERROR_CODE::INVALID_FUNCTION_CALL;
}

bool isObjDetAvailable(sl::MODEL camModel)
{
  if (camModel != sl::MODEL::ZED) {
    return true;
  }
  return false;
}

std::string seconds2str(double sec)
{
  int days = sec / 86400;
  sec -= days * 86400;
  int hours = sec / 3600;
  sec -= hours * 3600;
  int minutes = sec / 60;
  sec -= minutes * 60;

  std::stringstream ss;
  ss << days << " days, " << hours << " hours, " << minutes << " min, " << sec << " sec";

  return ss.str();
}

StopWatch::StopWatch(rclcpp::Clock::SharedPtr clock)
: mStartTime(0, 0, RCL_ROS_TIME),
  mClockPtr(clock)
{
  tic();  // Start the timer at creation
}

void StopWatch::tic()
{
  mStartTime = mClockPtr->now();  // Reset the start time point
}

double StopWatch::toc(std::string func_name)
{
  auto now = mClockPtr->now();

  double elapsed_nsec = (now - mStartTime).nanoseconds();
  if (!func_name.empty()) {
    std::cerr << func_name << " -> toc elapsed_sec: " << elapsed_nsec / 1e9 << std::endl <<
      std::flush;
  }

  return elapsed_nsec / 1e9;  // Returns elapsed time in seconds
}

bool CameraDisconnection::start()
{
  if (mActive) {
    return false;
  }
  mStartNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  mCount++;
  mActive = true;
  return true;
}

bool CameraDisconnection::stop()
{
  if (!mActive) {
    return false;
  }
  mLastReconnSec = std::chrono::duration_cast<std::chrono::seconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  mActive = false;
  return true;
}

double CameraDisconnection::elapsedSec() const
{
  if (!mActive) {
    return 0.0;
  }
  const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  return static_cast<double>(now_ns - mStartNs) / 1e9;
}

std::string CameraDisconnection::lastReconnection() const
{
  const std::time_t t = static_cast<std::time_t>(mLastReconnSec.load());
  if (t == 0) {
    return std::string();
  }
  std::tm tm_local;
  localtime_r(&t, &tm_local);
  std::stringstream ss;
  ss << std::put_time(&tm_local, "%Y-%m-%d %H:%M:%S");
  return ss.str();
}

void CameraReboot::start()
{
  mStartNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  mCount++;
  mActive = true;
}

void CameraReboot::stop(const std::string & result)
{
  const std::time_t t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm tm_local;
  localtime_r(&t, &tm_local);
  std::stringstream ss;
  ss << std::put_time(&tm_local, "%Y-%m-%d %H:%M:%S") << ", " << result;
  {
    std::lock_guard<std::mutex> lock(mLastMutex);
    mLast = ss.str();
  }
  mActive = false;
}

double CameraReboot::elapsedSec() const
{
  if (!mActive) {
    return 0.0;
  }
  const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  return static_cast<double>(now_ns - mStartNs) / 1e9;
}

std::string CameraReboot::last() const
{
  std::lock_guard<std::mutex> lock(mLastMutex);
  return mLast;
}

void fillCamInfoDistortion(
  const sl::CameraParameters & zed_params,
  sensor_msgs::msg::CameraInfo & cam_info)
{
  // ZED SDK layout: [k1, k2, p1, p2, k3, k4, k5, k6, s1, s2, s3, s4]
  // Radial (k1, k2, k3, k4, k5, k6), tangential (p1, p2) and prism (s1..s4)
  // distortion. The prism terms are not used.
  const double * disto = zed_params.disto;

#if (ZED_SDK_MAJOR_VERSION * 10 + ZED_SDK_MINOR_VERSION) >= 54
  const bool fisheye =
    (zed_params.lens_distortion_model == sl::LENS_DISTORTION_MODEL::FISHEYE);
  const bool pinhole =
    (zed_params.lens_distortion_model == sl::LENS_DISTORTION_MODEL::PINHOLE);
#else
  // Before ZED SDK 5.4 the model is not reported: a fisheye calibration is the
  // only one filling k4 while leaving the tangential terms empty.
  const bool fisheye = (disto[5] != 0.0 && disto[2] == 0.0 && disto[3] == 0.0);
  const bool pinhole = false;
#endif

  if (fisheye) {
    // Kannala-Brandt: the four coefficients live at 0, 1, 4 and 5, since
    // indices 2 and 3 hold the tangential terms this model does not use.
    cam_info.distortion_model = sensor_msgs::distortion_models::EQUIDISTANT;
    cam_info.d.resize(4);
    cam_info.d[0] = disto[0];  // k1
    cam_info.d[1] = disto[1];  // k2
    cam_info.d[2] = disto[4];  // k3
    cam_info.d[3] = disto[5];  // k4
    return;
  }

  if (pinhole) {
    // Rectified parameters: there is no distortion left to model.
    cam_info.distortion_model = sensor_msgs::distortion_models::PLUMB_BOB;
    cam_info.d.assign(5, 0.0);
    return;
  }

  // Radial-tangential (Brown-Conrady). The ZED SDK order matches the OpenCV one,
  // so the coefficients are copied as they are. The 8-coefficient model is only
  // advertised when the higher order radial terms are actually used.
  if (disto[5] != 0.0 || disto[6] != 0.0 || disto[7] != 0.0) {
    cam_info.distortion_model =
      sensor_msgs::distortion_models::RATIONAL_POLYNOMIAL;
    cam_info.d.resize(8);
    for (size_t i = 0; i < 8; ++i) {
      cam_info.d[i] = disto[i];
    }
  } else {
    cam_info.distortion_model = sensor_msgs::distortion_models::PLUMB_BOB;
    cam_info.d.resize(5);
    for (size_t i = 0; i < 5; ++i) {
      cam_info.d[i] = disto[i];
    }
  }
}

void stopProcessWithFailure()
{
  static std::once_flag registered;
  std::call_once(
    registered, []() {
      // Registered last, so it runs first when the process ends: after the
      // container has destroyed its nodes (or when it unloads this library,
      // which happens after its nodes are destroyed as well), and before the
      // static destructors of the libraries. It replaces the status of
      // `main` and skips those destructors, which are not needed to end the
      // process.
      std::atexit(
        []() {
          std::fflush(nullptr);
          std::_Exit(EXIT_FAILURE);
        });
    });

  // From another thread: `rclcpp::shutdown` runs the pre-shutdown callbacks
  // of every node of the process, which must not run inside the executor
  // thread of the failing node
  std::thread([]() {rclcpp::shutdown();}).detach();
}

}  // namespace sl_tools
