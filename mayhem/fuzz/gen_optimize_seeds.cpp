// Seed generator for fuzz_optimize (not a fuzz target): writes the three CalibrationData samples of
// upstream test/error_block_tests.cpp, extended with a camera2d observation, in the harness's framing
// (<u32 LE length><CDR bytes> per message). Usage: gen_optimize_seeds <output dir>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <robot_calibration_msgs/msg/calibration_data.hpp>

using robot_calibration_msgs::msg::CalibrationData;

static std::vector<CalibrationData> samples()
{
  std::vector<CalibrationData> data;
  CalibrationData msg;
  const char* names[] = {"arm_lift_joint", "arm_shoulder_pan_joint", "arm_shoulder_lift_joint",
                         "arm_upperarm_roll_joint", "arm_elbow_flex_joint", "arm_wrist_flex_joint",
                         "arm_wrist_roll_joint", "head_pan_joint", "head_tilt_joint", "arm_lift_joint"};
  const double pos[] = {0.0, -0.814830, -0.00022290000000002586, 0.0, -0.7087341, 0.0, 0.0,
                        -0.8280187999999999, 0.6358500000000002, 0.0};
  for (int i = 0; i < 10; ++i)
  {
    msg.joint_states.name.push_back(names[i]);
    msg.joint_states.position.push_back(pos[i]);
  }
  msg.observations.resize(3);
  msg.observations[0].sensor_name = "camera";
  msg.observations[1].sensor_name = "arm";
  msg.observations[2].sensor_name = "camera2d";
  msg.observations[0].features.resize(1);
  msg.observations[0].features[0].header.frame_id = "head_camera_rgb_optical_frame";
  msg.observations[0].features[0].point.x = -0.0143163670728;
  msg.observations[0].features[0].point.y = 0.111304592065;
  msg.observations[0].features[0].point.z = 0.522079317365;
  for (auto* o : {&msg.observations[0], &msg.observations[2]})
  {
    o->ext_camera_info.camera_info.p[0] = 100.0;
    o->ext_camera_info.camera_info.p[5] = 100.0;
    o->ext_camera_info.camera_info.p[2] = 320.0;
    o->ext_camera_info.camera_info.p[6] = 240.0;
  }
  msg.observations[0].ext_camera_info.parameters.resize(2);
  msg.observations[0].ext_camera_info.parameters[0].name = "z_offset";
  msg.observations[0].ext_camera_info.parameters[0].value = 0.0;
  msg.observations[0].ext_camera_info.parameters[1].name = "z_scaling";
  msg.observations[0].ext_camera_info.parameters[1].value = 1.0;
  msg.observations[1].features.resize(1);
  msg.observations[1].features[0].header.frame_id = "gripper_led_frame";
  msg.observations[2].features.resize(1);
  msg.observations[2].features[0].header.frame_id = "head_camera_rgb_optical_frame";
  msg.observations[2].features[0].point.x = 300.0;
  msg.observations[2].features[0].point.y = 260.0;
  data.push_back(msg);

  msg.joint_states.position[1] = -0.019781999999999966;
  msg.joint_states.position[7] = 0.0;
  msg.observations[0].features[0].point.x = 0.0365330705881;
  msg.observations[0].features[0].point.y = 0.102609552493;
  msg.observations[0].features[0].point.z = 0.536061220027;
  data.push_back(msg);

  msg.joint_states.position[1] = 0.883596;
  msg.joint_states.position[7] = 0.9442135999999999;
  msg.observations[0].features[0].point.x = 0.0942445346646;
  msg.observations[0].features[0].point.y = 0.11409172323;
  msg.observations[0].features[0].point.z = 0.517497963716;
  data.push_back(msg);
  return data;
}

static void append(std::string& out, const CalibrationData& msg)
{
  rclcpp::Serialization<CalibrationData> ser;
  rclcpp::SerializedMessage s;
  ser.serialize_message(&msg, &s);
  const auto& raw = s.get_rcl_serialized_message();
  uint32_t len = static_cast<uint32_t>(raw.buffer_length);
  out.append(reinterpret_cast<const char*>(&len), 4);
  out.append(reinterpret_cast<const char*>(raw.buffer), raw.buffer_length);
}

static void write(const std::string& dir, const std::string& name, const std::string& bytes)
{
  FILE* f = fopen((dir + "/" + name).c_str(), "wb");
  if (!f)
    return;
  fwrite(bytes.data(), 1, bytes.size(), f);
  fclose(f);
}

int main(int argc, char** argv)
{
  if (argc != 2)
    return 2;
  auto data = samples();
  std::string all, one;
  for (const auto& m : data)
    append(all, m);
  append(one, data[0]);
  write(argv[1], "error_block_tests-3.bin", all);
  write(argv[1], "error_block_tests-1.bin", one);
  return 0;
}
