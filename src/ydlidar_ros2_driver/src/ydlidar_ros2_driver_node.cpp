/*
 *  YDLIDAR SYSTEM
 *  YDLIDAR ROS 2 Node (Humble-compatible)
 *
 *  Original Copyright 2017 - 2020 EAI TEAM
 *  http://www.eaibot.com
 *
 *  This file has been adapted for ROS 2 Humble:
 *   - declare_parameter(...) now includes default values
 *   - create_publisher/create_service signatures aligned with Humble
 *   - timestamp set via node->now() for simplicity/stability
 */

#ifdef _MSC_VER
#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif
#endif

#include "src/CYdLidar.h"

#include <cmath>
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include <signal.h>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_srvs/srv/empty.hpp"

#define ROS2Verision "1.0.1"

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);

  auto node = rclcpp::Node::make_shared("ydlidar_ros2_driver_node");
  RCLCPP_INFO(node->get_logger(),
              "[YDLIDAR INFO] Current ROS Driver Version: %s",
              ROS2Verision);

  CYdLidar laser;

  // ===================== Parameter declarations (with defaults) =====================
  // Strings
  std::string port = "/dev/ttyUSB0";
  node->declare_parameter<std::string>("port", port);
  node->get_parameter("port", port);

  std::string ignore_array = "";
  node->declare_parameter<std::string>("ignore_array", ignore_array);
  node->get_parameter("ignore_array", ignore_array);

  std::string frame_id = "laser_frame";
  node->declare_parameter<std::string>("frame_id", frame_id);
  node->get_parameter("frame_id", frame_id);

  // Integers
  int baudrate = 128000;                // X4 Pro typical baud
  node->declare_parameter<int>("baudrate", baudrate);
  node->get_parameter("baudrate", baudrate);

  int lidar_type = TYPE_TRIANGLE;       // default from original
  node->declare_parameter<int>("lidar_type", lidar_type);
  node->get_parameter("lidar_type", lidar_type);

  int device_type = YDLIDAR_TYPE_SERIAL;
  node->declare_parameter<int>("device_type", device_type);
  node->get_parameter("device_type", device_type);

  int sample_rate = 9;
  node->declare_parameter<int>("sample_rate", sample_rate);
  node->get_parameter("sample_rate", sample_rate);

  int abnormal_check_count = 4;
  node->declare_parameter<int>("abnormal_check_count", abnormal_check_count);
  node->get_parameter("abnormal_check_count", abnormal_check_count);

  int intensity_bit = 0;
  node->declare_parameter<int>("intensity_bit", intensity_bit);
  node->get_parameter("intensity_bit", intensity_bit);

  // Booleans
  bool fixed_resolution = false;
  node->declare_parameter<bool>("fixed_resolution", fixed_resolution);
  node->get_parameter("fixed_resolution", fixed_resolution);

  bool reversion = true;
  node->declare_parameter<bool>("reversion", reversion);
  node->get_parameter("reversion", reversion);

  bool inverted = true;
  node->declare_parameter<bool>("inverted", inverted);
  node->get_parameter("inverted", inverted);

  bool auto_reconnect = true;
  node->declare_parameter<bool>("auto_reconnect", auto_reconnect);
  node->get_parameter("auto_reconnect", auto_reconnect);

  bool is_single_channel = false;
  node->declare_parameter<bool>("isSingleChannel", is_single_channel);
  node->get_parameter("isSingleChannel", is_single_channel);

  bool intensity = false;
  node->declare_parameter<bool>("intensity", intensity);
  node->get_parameter("intensity", intensity);

  bool support_motor_dtr = false;
  node->declare_parameter<bool>("support_motor_dtr", support_motor_dtr);
  node->get_parameter("support_motor_dtr", support_motor_dtr);

  bool debug_enable = false;
  node->declare_parameter<bool>("debug", debug_enable);
  node->get_parameter("debug", debug_enable);

  bool invalid_range_is_inf = false;
  node->declare_parameter<bool>("invalid_range_is_inf", invalid_range_is_inf);
  node->get_parameter("invalid_range_is_inf", invalid_range_is_inf);

  // Floats
  float angle_max = 180.0f;
  node->declare_parameter<float>("angle_max", angle_max);
  node->get_parameter("angle_max", angle_max);

  float angle_min = -180.0f;
  node->declare_parameter<float>("angle_min", angle_min);
  node->get_parameter("angle_min", angle_min);

  float range_max = 64.0f;
  node->declare_parameter<float>("range_max", range_max);
  node->get_parameter("range_max", range_max);

  float range_min = 0.10f;
  node->declare_parameter<float>("range_min", range_min);
  node->get_parameter("range_min", range_min);

  float frequency = 10.0f;
  node->declare_parameter<float>("frequency", frequency);
  node->get_parameter("frequency", frequency);

  // Optional GS work mode params
  int m1_mode = 0, m2_mode = 0, m3_mode = 1;
  node->declare_parameter<int>("m1_mode", m1_mode);
  node->declare_parameter<int>("m2_mode", m2_mode);
  node->declare_parameter<int>("m3_mode", m3_mode);
  node->get_parameter("m1_mode", m1_mode);
  node->get_parameter("m2_mode", m2_mode);
  node->get_parameter("m3_mode", m3_mode);

  // ===================== Apply to SDK =====================
  laser.setEnableDebug(debug_enable);

  // String options
  laser.setlidaropt(LidarPropSerialPort, port.c_str(), static_cast<int>(port.size()));
  laser.setlidaropt(LidarPropIgnoreArray, ignore_array.c_str(), static_cast<int>(ignore_array.size()));

  // Integer options
  laser.setlidaropt(LidarPropSerialBaudrate, &baudrate, sizeof(int));
  laser.setlidaropt(LidarPropLidarType, &lidar_type, sizeof(int));
  laser.setlidaropt(LidarPropDeviceType, &device_type, sizeof(int));
  laser.setlidaropt(LidarPropSampleRate, &sample_rate, sizeof(int));
  laser.setlidaropt(LidarPropAbnormalCheckCount, &abnormal_check_count, sizeof(int));
  laser.setlidaropt(LidarPropIntenstiyBit, &intensity_bit, sizeof(int));

  // Boolean options
  laser.setlidaropt(LidarPropFixedResolution, &fixed_resolution, sizeof(bool));
  laser.setlidaropt(LidarPropReversion, &reversion, sizeof(bool));
  laser.setlidaropt(LidarPropInverted, &inverted, sizeof(bool));
  laser.setlidaropt(LidarPropAutoReconnect, &auto_reconnect, sizeof(bool));
  laser.setlidaropt(LidarPropSingleChannel, &is_single_channel, sizeof(bool));
  laser.setlidaropt(LidarPropIntenstiy, &intensity, sizeof(bool));
  laser.setlidaropt(LidarPropSupportMotorDtrCtrl, &support_motor_dtr, sizeof(bool));

  // Float options
  laser.setlidaropt(LidarPropMaxAngle, &angle_max, sizeof(float));
  laser.setlidaropt(LidarPropMinAngle, &angle_min, sizeof(float));
  laser.setlidaropt(LidarPropMaxRange, &range_max, sizeof(float));
  laser.setlidaropt(LidarPropMinRange, &range_min, sizeof(float));
  laser.setlidaropt(LidarPropScanFrequency, &frequency, sizeof(float));

  // ===================== Initialize & start =====================
  bool ret = laser.initialize();
  if (ret) {
    // Set GS work modes (ignored by non-GS lidars)
    laser.setWorkMode(m1_mode, 0x01);
    laser.setWorkMode(m2_mode, 0x02);
    laser.setWorkMode(m3_mode, 0x04);

    ret = laser.turnOn();
  } else {
    RCLCPP_ERROR(node->get_logger(), "%s", laser.DescribeError());
  }

  auto qos = rclcpp::SensorDataQoS();  // good default for Lidar scans
  auto laser_pub = node->create_publisher<sensor_msgs::msg::LaserScan>("scan", qos);

  // Services: start/stop scan
  auto stop_service = node->create_service<std_srvs::srv::Empty>(
    "stop_scan",
    [&laser](const std::shared_ptr<rmw_request_id_t> /*request_header*/,
             const std::shared_ptr<std_srvs::srv::Empty::Request> /*req*/,
             std::shared_ptr<std_srvs::srv::Empty::Response> /*res*/) -> bool {
      return laser.turnOff();
    });

  auto start_service = node->create_service<std_srvs::srv::Empty>(
    "start_scan",
    [&laser](const std::shared_ptr<rmw_request_id_t> /*request_header*/,
             const std::shared_ptr<std_srvs::srv::Empty::Request> /*req*/,
             std::shared_ptr<std_srvs::srv::Empty::Response> /*res*/) -> bool {
      return laser.turnOn();
    });

  rclcpp::WallRate loop_rate(20);  // 20 Hz main loop

  while (ret && rclcpp::ok()) {
    LaserScan scan;
    if (laser.doProcessSimple(scan)) {
      const int size = static_cast<int>(
        std::ceil((scan.config.max_angle - scan.config.min_angle) / scan.config.angle_increment));

      auto msg = std::make_shared<sensor_msgs::msg::LaserScan>();
      msg->header.stamp = node->now();
      msg->header.frame_id = frame_id;

      msg->angle_min = scan.config.min_angle;
      msg->angle_max = scan.config.max_angle;
      msg->angle_increment = scan.config.angle_increment;
      msg->scan_time = scan.config.scan_time;
      msg->time_increment = scan.config.time_increment;
      msg->range_min = scan.config.min_range;
      msg->range_max = scan.config.max_range;

      msg->ranges.assign(size, invalid_range_is_inf ? std::numeric_limits<float>::infinity() : 0.0f);
      msg->intensities.assign(size, 0.0f);

      for (size_t i = 0; i < scan.points.size(); ++i) {
        const auto &p = scan.points[i];
        int index = static_cast<int>(
          std::ceil((p.angle - scan.config.min_angle) / scan.config.angle_increment));
        if (index >= 0 && index < size) {
          msg->ranges[index] = p.range;
          msg->intensities[index] = p.intensity;
        }
      }

      laser_pub->publish(*msg);
    } else {
      RCLCPP_ERROR_THROTTLE(node->get_logger(), *node->get_clock(), 2000 /*ms*/,
                            "Failed to get scan");
    }

    if (!rclcpp::ok()) break;
    rclcpp::spin_some(node);
    loop_rate.sleep();
  }

  RCLCPP_INFO(node->get_logger(), "[YDLIDAR INFO] Now YDLIDAR is stopping ...");
  laser.turnOff();
  laser.disconnecting();
  rclcpp::shutdown();
  return 0;
}

