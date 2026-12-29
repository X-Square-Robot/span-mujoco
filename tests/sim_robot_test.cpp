// 文件名: sim_robot_test.cpp
// 日期: 2026-11-17
// 描述: 验证仿真选择、启动前命令及停止后的时间稳定性。
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <thread>
#include <gtest/gtest.h>
#include "span_mujoco/sim_robot.h"
#ifdef SPAN_TEST_NATIVE_VIEWER
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#endif

namespace span_mujoco {
  TEST(SimRobot, RejectsHardwareAndBadModel)
  {
    SimulationConfig config;
    EXPECT_FALSE(config.sim);
    config.viewer = false;
    config.model_path = SPAN_MODEL_PATH;
    std::string error;
    EXPECT_EQ(SimRobot::Create(config, error), nullptr);
    EXPECT_NE(error.find("sim=true"), std::string::npos);
    config.sim = true;
    config.model_path = "/nonexistent/arm.xml";
    EXPECT_EQ(SimRobot::Create(config, error), nullptr);
    EXPECT_FALSE(error.empty());
  }

  TEST(SimRobot, RelativeModelPathLoadsNestedGripper)
  {
    SimulationConfig config;
    config.sim = true;
    config.viewer = false;
    config.model_path = std::filesystem::relative(SPAN_MODEL_PATH).string();
    std::string error;
    auto robot = SimRobot::Create(config, error);
    ASSERT_NE(robot, nullptr) << error;
    EXPECT_EQ(robot->ReadState().joints.size(), 7u);
  }

  TEST(SimRobot, OnlyRunningPhysicsAdvancesTimeAndCanResume)
  {
    const SimulationConfig config{true, false, SPAN_MODEL_PATH};
    std::string error;
    auto robot = SimRobot::Create(config, error);
    ASSERT_NE(robot, nullptr) << error;
    std::vector<MitCommand> commands;
    constexpr double kKp = 150;
    constexpr double kKd = 12;
    for (const auto& joint : robot->ReadState().joints)
    {
      commands.push_back({joint.joint_name, joint.position, 0, kKp, kKd, 0});
    }
    ASSERT_TRUE(robot->Submit(commands));
    EXPECT_DOUBLE_EQ(robot->ReadState().time, 0);
    constexpr auto kPoll = std::chrono::milliseconds(2);
    constexpr auto kTimeout = std::chrono::seconds(2);
    constexpr double kMinimumProgress = 0.01;
    for (int round = 0; round < 2; ++round)
    {
      const double before = robot->ReadState().time;
      robot->Start();
      robot->Start();
      const auto deadline = std::chrono::steady_clock::now() + kTimeout;
      while (robot->ReadState().time < before + kMinimumProgress && std::chrono::steady_clock::now() < deadline)
      {
        std::this_thread::sleep_for(kPoll);
      }
      robot->Stop();
      EXPECT_FALSE(robot->IsRunning());
      const auto stopped = robot->ReadState();
      EXPECT_GE(stopped.time, before + kMinimumProgress);
      std::this_thread::sleep_for(kPoll);
      EXPECT_DOUBLE_EQ(robot->ReadState().time, stopped.time);
      EXPECT_FALSE(robot->Submit({}));
    }
  }

#ifdef SPAN_TEST_NATIVE_VIEWER
  TEST(SimRobot, ReportsUnexpectedViewerExitAfterReadiness)
  {
    SimulationConfig config{true, true, SPAN_MODEL_PATH};
    config.auto_viewer = true;
    config.viewer_executable = DISCONNECT_VIEWER_PATH;
    std::string error;
    auto robot = SimRobot::Create(config, error);
    ASSERT_NE(robot, nullptr) << error;
    robot->Start();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (robot->IsRunning() && std::chrono::steady_clock::now() < deadline)
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    EXPECT_FALSE(robot->IsRunning());
    EXPECT_TRUE(robot->ViewerFailed());
  }

  TEST(SimRobot, ReopensClosedWindowAndResumesMotion)
  {
#ifdef __linux__
    if (!std::getenv("DISPLAY") && !std::getenv("WAYLAND_DISPLAY")) GTEST_SKIP() << "No desktop session";
#endif
    SimulationConfig config{true, true, SPAN_MODEL_PATH};
    std::string error;
    auto robot = SimRobot::Create(config, error);
    ASSERT_NE(robot, nullptr) << error;
    robot->Start();
    auto* window = glfwGetCurrentContext();
    ASSERT_NE(window, nullptr);
    glfwSetWindowShouldClose(window, GLFW_TRUE);
    robot->ShowWindow();
    ASSERT_FALSE(robot->IsRunning());

    const auto stopped = robot->ReadState();
    std::vector<MitCommand> commands;
    for (const auto& joint : stopped.joints) commands.push_back({joint.joint_name, joint.position, 0, 150, 12, 0});
    ASSERT_EQ(stopped.joints.front().joint_name, "left_arm_joint1");
    commands.front().position += 0.2;
    ASSERT_TRUE(robot->Submit(commands));
    robot->Start();
    ASSERT_NE(glfwGetCurrentContext(), nullptr);
    EXPECT_FALSE(glfwWindowShouldClose(glfwGetCurrentContext()));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (robot->IsRunning() && robot->ReadState().time < stopped.time + 0.3 &&
           std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    const auto resumed = robot->ReadState();
    EXPECT_TRUE(robot->IsRunning());
    EXPECT_GT(resumed.time, stopped.time);
    EXPECT_GT(resumed.joints.front().position, stopped.joints.front().position + 0.1);
  }
#endif

#ifdef __linux__
  TEST(SimRobot, AutoViewerMustAcknowledgeStartup)
  {
    SimulationConfig config{true, true, SPAN_MODEL_PATH};
    config.auto_viewer = true;
    config.viewer_executable = "/bin/true";  // 可执行，但在发送就绪信号之前退出。
    std::string error;
    auto robot = SimRobot::Create(config, error);
    if (!robot && error.find("SPAN_BUILD_VIEWER") != std::string::npos) GTEST_SKIP();
    ASSERT_NE(robot, nullptr) << error;
    robot->Start();
    EXPECT_FALSE(robot->IsRunning());
    robot->Stop();
  }
#endif

  TEST(SimRobot, AutoViewerRejectsMissingExecutable)
  {
    SimulationConfig config;
    config.sim = true;
    config.viewer = true;
    config.auto_viewer = true;
    config.model_path = SPAN_MODEL_PATH;
    config.viewer_executable = "/nonexistent/span_mujoco_viewer_process";
    std::string error;
    EXPECT_EQ(SimRobot::Create(config, error), nullptr);
    EXPECT_FALSE(error.empty());
  }

  TEST(SimRobot, RejectsUnknownCameraWithoutRendering)
  {
    std::string error;
    auto robot = SimRobot::Create({true, false, SPAN_DUAL_MODEL_PATH}, error);
    ASSERT_NE(robot, nullptr) << error;
    EXPECT_EQ(robot->CameraNames().size(), 3U);
    SimRobot::CameraImage image;
    EXPECT_FALSE(robot->RenderCamera("nonexistent_cam", 160, 120, image, error));
    EXPECT_NE(error.find("nonexistent_cam"), std::string::npos);
  }
}  // namespace span_mujoco
