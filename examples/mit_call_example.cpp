// 文件名: mit_call_example.cpp
// 日期: 2026-11-17
// 描述: 直接向 SimRobot 提交 MIT 关节命令，并打印单臂或双臂仿真的实际反馈。
#include <algorithm>
#include <chrono>
#include <iostream>
#include <string>
#include <thread>
#include "span_mujoco/sim_robot.h"

/**
 * @brief 在原生窗口中向单臂或双臂场景提交关节命令并打印反馈。
 * @param argc 参数数量，含程序名通常为 3 项。
 * @param argv 依次为程序名、场景 XML 路径和必需的 --sim。
 * @return 正常结束返回 0，参数错误、仿真创建失败或命令被拒绝返回 1。
 */
int main(int argc, char** argv)
{
  constexpr int kRequiredArgs = 2;
  if (argc < kRequiredArgs)
  {
    std::cerr << "Usage: " << argv[0] << " <scene.xml> --sim\n";
    return 1;
  }
  span_mujoco::SimulationConfig config;
  config.model_path = argv[1];
  for (int index = kRequiredArgs; index < argc; ++index)
  {
    const std::string argument = argv[index];
    if (argument == "--sim")
    {
      config.sim = true;
    }
    else
    {
      std::cerr << "Unknown argument: " << argument << '\n';
      return 1;
    }
  }
  std::string error;
  auto robot = span_mujoco::SimRobot::Create(config, error);
  if (!robot)
  {
    std::cerr << error << '\n';
    return 1;
  }

  // 用启动位置初始化每个受控关节，再给左臂第一轴叠加位置偏移。
  constexpr double kKp = 150;
  constexpr double kKd = 12;
  constexpr double kOffset = 0.5;  // 第一轴转动约 29 度，便于观察。
  constexpr auto kHold = std::chrono::seconds(2);
  std::vector<span_mujoco::MitCommand> commands;
  for (const auto& joint : robot->ReadState().joints)
  {
    // 零前馈，不做重力补偿，因此承重关节允许存在静态跟踪误差。
    span_mujoco::MitCommand command;
    command.joint_name = joint.joint_name;
    command.position = joint.position;
    command.velocity = 0;
    command.kp = kKp;
    command.kd = kKd;
    command.torque = 0;
    commands.push_back(command);
  }
  // 单臂模型使用下划线前缀，双臂装配使用左右命名空间。只改变左臂第一轴。
  const auto first_axis = std::find_if(commands.begin(), commands.end(), [](const auto& command)
  {
    return command.joint_name == "left_arm_joint1" || command.joint_name == "left/arm_joint1";
  });
  if (first_axis == commands.end())
  {
    std::cerr << "Scene has no left arm joint 1.\n";
    return 1;
  }
  if (!robot->Submit(commands))
  {
    return 1;
  }
  robot->Start();  // 内部物理线程执行命令，调用方不用调用 mj_step。
  bool success = true;
  std::thread caller([&]()  // 留主线程给原生 MuJoCo 窗口。
  {
    std::this_thread::sleep_for(kHold);
    first_axis->position += kOffset;
    std::cout << "Moving " << first_axis->joint_name << " by " << kOffset << " rad.\n" << std::flush;
    success = robot->Submit(commands);
    std::this_thread::sleep_for(kHold);
    const auto state = robot->ReadState();
    std::cout << "sim_time=" << state.time << " s; actual feedback:\n";
    for (const auto& joint : state.joints)
    {
      std::cout << joint.joint_name << ": q=" << joint.position << ", dq=" << joint.velocity
                << ", torque=" << joint.torque << '\n';
    }
    std::cout << "Holding the target. Close the MuJoCo window to exit.\n" << std::flush;
  });
  robot->ShowWindow();  // 原生窗口只显示实际状态，不运行本地逆解。
  caller.join();
  robot->Stop();  // 停止并等待物理线程结束；析构释放窗口、模型和数据。
  return success ? 0 : 1;
}
