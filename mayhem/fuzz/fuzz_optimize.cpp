// Fuzz robot_calibration::Optimizer::optimize on deserialized robot_calibration_msgs/CalibrationData, the
// path `calibrate --from-bag` takes (src/nodes/calibrate.cpp: load_bag() hands each bag message's CDR
// payload to rclcpp::Serialization<CalibrationData>::deserialize_message, then Optimizer::optimize runs
// the models (src/models.cpp: Chain3d/Camera3d/Camera2d project) and every cost function
// (cost_functions/*.hpp) over the data, and Ceres solves).
//
// The robot (URDF) and the optimization params are fixed (optimize_fixture.hpp, copied from upstream's
// error_block_tests): they are operator configuration, while the CalibrationData messages are the
// recorded data. A fresh Optimizer and params are built per input, so nothing carries over.
//
// Input: one or more records <u32 little-endian length><CDR-serialized CalibrationData of that length>
// (the bytes rosbag2 stores per message). A truncated last record takes the rest of the input.
#include <cstdint>
#include <cstring>
#include <exception>
#include <string>
#include <vector>
#include <rcutils/logging.h>
#include <rclcpp/logger.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <robot_calibration/optimization/ceres_optimizer.hpp>
#include <robot_calibration_msgs/msg/calibration_data.hpp>
#include "optimize_fixture.hpp"

static constexpr size_t kMaxMessages = 8;

extern "C" int LLVMFuzzerInitialize(int*, char***)
{
  // optimize() logs every model it creates through rclcpp; keep stdout quiet. Set once here, never
  // changed afterwards (not input dependent).
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
  rclcpp::Serialization<robot_calibration_msgs::msg::CalibrationData> serializer;
  std::vector<robot_calibration_msgs::msg::CalibrationData> messages;

  size_t off = 0;
  while (off + 4 <= size && messages.size() < kMaxMessages)
  {
    uint32_t len;
    memcpy(&len, data + off, 4);
    off += 4;
    size_t n = len < size - off ? len : size - off;

    rclcpp::SerializedMessage serialized(n);
    auto& raw = serialized.get_rcl_serialized_message();
    if (n)
      memcpy(raw.buffer, data + off, n);
    raw.buffer_length = n;
    off += n;

    robot_calibration_msgs::msg::CalibrationData msg;
    try
    {
      // Throws rclcpp::exceptions::RCLError when the CDR payload is malformed (load_bag would too).
      serializer.deserialize_message(&serialized, &msg);
    }
    catch (const std::exception&)
    {
      return -1;
    }
    messages.push_back(std::move(msg));
  }
  if (messages.empty())
    return -1;

  robot_calibration::OptimizationParams params = fuzz::makeParams();
  robot_calibration::Optimizer optimizer(fuzz::kMaxwellURDF);
  rclcpp::Logger logger = rclcpp::get_logger("fuzz_optimize");
  optimizer.optimize(params, messages, logger, false);
  return 0;
}
