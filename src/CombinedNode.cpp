#include <class_loader/class_loader.hpp>
#include <dlfcn.h>
#include <iostream>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{
std::shared_ptr<rclcpp_components::NodeFactory> factory(class_loader::ClassLoader &loader)
{
  auto classes = loader.getAvailableClasses<rclcpp_components::NodeFactory>();
  if (classes.size() != 1)
    throw std::runtime_error("expected one camera component factory per library");
  return loader.createInstance<rclcpp_components::NodeFactory>(classes.front());
}

rclcpp::NodeOptions options(const std::string &name, const std::string &space,
                            const std::vector<std::string> &parameters)
{
  std::vector<std::string> arguments{"--ros-args", "-r", "__node:=" + name,
                                     "-r", "__ns:=" + space};
  for (const auto &parameter : parameters) {
    arguments.push_back("-p");
    arguments.push_back(parameter);
  }
  return rclcpp::NodeOptions().arguments(arguments);
}
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try {
    using ManagerBridge = void *(*)();
    auto bridge = reinterpret_cast<ManagerBridge>(dlsym(RTLD_DEFAULT, "libcamera_v4l2_camera_manager"));
    if (!bridge || !bridge())
      throw std::runtime_error("combined capture requires the matching V4L2 manager bridge preload");

    class_loader::ClassLoader camera_loader("libcamera_component.so");
    class_loader::ClassLoader realsense_loader("librealsense2_camera.so");
    auto camera_factory = factory(camera_loader);
    auto realsense_factory = factory(realsense_loader);
    rclcpp::executors::MultiThreadedExecutor executor;
    const char *mode = std::getenv("CAMERA_COMBINED_MODE");
    const bool d457PairOnly = mode && std::string(mode) == "d457-pair";
    const bool camerasOnly = mode && std::string(mode) == "cameras-only";
    if (mode && !d457PairOnly && !camerasOnly && std::string(mode) != "all")
      throw std::runtime_error("CAMERA_COMBINED_MODE must be 'all', 'd457-pair', or 'cameras-only'");

    std::optional<rclcpp_components::NodeInstanceWrapper> raw;
    std::optional<rclcpp_components::NodeInstanceWrapper> raw2;
    std::optional<rclcpp_components::NodeInstanceWrapper> yuv;
    std::optional<rclcpp_components::NodeInstanceWrapper> yuv2;
    if (!d457PairOnly) {
      raw.emplace(camera_factory->create_node_instance(options("ar0234", "/raw", {
        "camera:=ar0234:\\_SB_.PC00.DES0.CH00.SER0.CAM0", "format:=NV12",
        "width:=1920", "height:=1200"})));
      executor.add_node(raw->get_node_base_interface());

      raw2.emplace(camera_factory->create_node_instance(options("ar0234_1", "/raw", {
        "camera:=ar0234:\\_SB_.PC00.DES0.CH01.SER1.CAM1", "format:=NV12",
        "width:=1920", "height:=1200"})));
      executor.add_node(raw2->get_node_base_interface());

      yuv.emplace(camera_factory->create_node_instance(options("isx031", "/yuv", {
        "camera:=\\_SB_.PC00.DES0.CH02.SER2.CAM2", "format:=UYVY",
        "width:=1920", "height:=1536"})));
      executor.add_node(yuv->get_node_base_interface());

      yuv2.emplace(camera_factory->create_node_instance(options("isx031_1", "/yuv", {
        "camera:=\\_SB_.PC00.DES0.CH03.SER3.CAM3", "format:=UYVY",
        "width:=1920", "height:=1536"})));
      executor.add_node(yuv2->get_node_base_interface());
    }

    std::optional<rclcpp_components::NodeInstanceWrapper> depth2;
    std::optional<rclcpp_components::NodeInstanceWrapper> depth;
    if (!camerasOnly) {
      depth2.emplace(realsense_factory->create_node_instance(options("d457_1", "/camera", {
        "camera_name:=d457_1", "serial_no:=_254922306503", "enable_color:=true",
        "enable_depth:=true", "enable_infra1:=false", "enable_infra2:=false",
        "enable_gyro:=false", "enable_accel:=false", "depth_module.depth_profile:=1280x720x30",
        "rgb_camera.color_profile:=1280x800x30", "pointcloud.enable:=true"})));
      executor.add_node(depth2->get_node_base_interface());

      depth.emplace(realsense_factory->create_node_instance(options("d457_0", "/camera", {
        "camera_name:=d457_0", "serial_no:=_261122301254", "enable_color:=true",
        "enable_depth:=true", "enable_infra1:=false", "enable_infra2:=false",
        "enable_gyro:=false", "enable_accel:=false", "depth_module.depth_profile:=1280x720x30",
        "rgb_camera.color_profile:=1280x800x30", "pointcloud.enable:=true"})));
      executor.add_node(depth->get_node_base_interface());
    }
    std::cout << (d457PairOnly
      ? "Combined ROS capture: both D457 modules using one camera manager"
      : camerasOnly ? "Combined ROS capture: both AR0234s and both ISX031s using one camera manager"
                    : "Combined ROS capture: both AR0234s, both ISX031s and both D457 modules using one camera manager")
      << std::endl;
    executor.spin();
    executor.cancel();
    if (depth)
      executor.remove_node(depth->get_node_base_interface());
    if (depth2)
      executor.remove_node(depth2->get_node_base_interface());
    if (yuv2)
      executor.remove_node(yuv2->get_node_base_interface());
    if (yuv)
      executor.remove_node(yuv->get_node_base_interface());
    if (raw2)
      executor.remove_node(raw2->get_node_base_interface());
    if (raw)
      executor.remove_node(raw->get_node_base_interface());
    depth.reset();
    depth2.reset();
    std::vector<std::thread> cameraStopThreads;
    auto stopCameraNode = [&cameraStopThreads](auto &node) {
      if (node)
        cameraStopThreads.emplace_back([instance = std::move(node)]() mutable {
          instance.reset();
        });
    };
    stopCameraNode(raw);
    stopCameraNode(raw2);
    stopCameraNode(yuv);
    stopCameraNode(yuv2);
    for (std::thread &thread : cameraStopThreads)
      thread.join();
  }
  catch (const std::exception &error) {
    std::cerr << "Combined capture failed: " << error.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}