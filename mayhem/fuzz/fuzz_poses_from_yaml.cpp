// Fuzz robot_calibration::getPosesFromYaml, which `calibrate` uses to read the capture-poses file
// given as its first argument (src/nodes/calibrate.cpp). yaml-cpp reports malformed YAML and type
// mismatches by throwing YAML::Exception (its documented API), which is caught here.
#include <cstdint>
#include <string>
#include <vector>
#include <unistd.h>
#include <yaml-cpp/yaml.h>
#include <rclcpp/logging.hpp>
#include <robot_calibration/util/poses_from_yaml.hpp>
#include "fuzz_common.hpp"

extern "C" int LLVMFuzzerInitialize(int*, char***)
{
  // The function logs one line per pose through rclcpp; keep the fuzzer output readable.
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
  std::string path = fuzz::write_temp(data, size, ".yaml");
  if (path.empty())
    return 0;
  std::vector<robot_calibration_msgs::msg::CaptureConfig> poses;
  try
  {
    robot_calibration::getPosesFromYaml(path, poses);
  }
  catch (const YAML::Exception&)
  {
  }
  unlink(path.c_str());
  return 0;
}
