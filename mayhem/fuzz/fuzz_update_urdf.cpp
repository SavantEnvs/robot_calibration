// Fuzz OptimizationOffsets::loadOffsetYAML + OptimizationOffsets::updateURDF, the path the `calibrate`
// node takes when it writes the calibrated URDF (src/nodes/calibrate.cpp): the URDF is first validated
// by urdf::Model::initString (calibrate aborts the run otherwise; for XML that is urdfdom's
// urdf::parseURDF, called here directly), every joint becomes a free
// parameter and a free frame, the offsets file is loaded, and updateURDF rewrites the joint
// <calibration rising> and <origin xyz/rpy> attributes (the xyz/rpy splitting is what upstream
// f492faf5da fixed).
//
// Input: <offsets file text> "\n---\n" <URDF XML>. Without the separator the whole input is the URDF.
#include <cstdint>
#include <cstring>
#include <string>
#include <unistd.h>
#include <console_bridge/console.h>
#include <urdf_parser/urdf_parser.h>
#include <robot_calibration/optimization/offsets.hpp>
#include "fuzz_common.hpp"

extern "C" int LLVMFuzzerInitialize(int*, char***)
{
  // urdfdom reports parse errors through console_bridge with input-derived text as the printf format
  // (a urdfdom bug outside this project that crashes within seconds). With logging off, console_bridge
  // returns before formatting. Set once here; nothing changes it afterwards.
  console_bridge::setLogLevel(console_bridge::CONSOLE_BRIDGE_LOG_NONE);
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
  std::string input(reinterpret_cast<const char*>(data), size);
  std::string offsets_text, urdf;
  const std::string sep = "\n---\n";
  size_t pos = input.find(sep);
  if (pos == std::string::npos)
    urdf = input;
  else
  {
    offsets_text = input.substr(0, pos);
    urdf = input.substr(pos + sep.size());
  }

  // calibrate.cpp: "if (!model.initString(description_msg_)) { ... return -1; }". initString hands
  // XML to urdf_xml_parser, whose might_handle() dereferences the root element of any document without
  // one (a ROS urdf bug, not robot_calibration code, that would stop the fuzzer within seconds), then
  // to urdf::parseURDF. Validate with parseURDF directly: same acceptance, without the ROS shim.
  urdf::ModelInterfaceSharedPtr model = urdf::parseURDF(urdf);
  if (!model)
    return -1;

  robot_calibration::OptimizationOffsets offsets;
  for (const auto& joint : model->joints_)
  {
    offsets.add(joint.first);
    offsets.addFrame(joint.first, true, true, true, true, true, true);
  }

  std::string path = fuzz::write_temp(reinterpret_cast<const uint8_t*>(offsets_text.data()),
                                      offsets_text.size(), ".yaml");
  if (path.empty())
    return 0;
  offsets.loadOffsetYAML(path);
  unlink(path.c_str());

  std::string updated = offsets.updateURDF(urdf);
  // The rewritten URDF is what calibrate saves; it is parsed again on the next calibration run.
  urdf::parseURDF(updated);
  offsets.getOffsetYAML();
  return 0;
}
