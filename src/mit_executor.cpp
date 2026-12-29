// 文件名: mit_executor.cpp
// 日期: 2026-11-17
// 描述: 根据实际状态执行 MIT 参数，只有 Step 推进时间。
#include "span_mujoco/mit_executor.h"

#include <algorithm>
#include <cmath>
#include <set>

namespace span_mujoco {
  MitExecutor::MitExecutor(const mjModel& model, mjData& data, std::recursive_mutex& mutex)
      : model_(model), data_(data), mutex_(mutex)
  {
  }

  std::unique_ptr<MitExecutor> MitExecutor::Create(
      const mjModel& model, mjData& data, std::recursive_mutex& mutex)
  {
    const std::lock_guard<std::recursive_mutex> lock(mutex);
    if (model.nu == 0 || model.opt.integrator == mjINT_RK4)
    {
      return nullptr;
    }
    auto executor = std::unique_ptr<MitExecutor>(new MitExecutor(model, data, mutex));
    std::set<int> controlled;
    for (int actuator = 0; actuator < model.nu; ++actuator)
    {
      const int joint = model.actuator_trnid[2 * actuator];
      if (model.actuator_trntype[actuator] != mjTRN_JOINT || joint < 0 ||
          (model.jnt_type[joint] != mjJNT_HINGE && model.jnt_type[joint] != mjJNT_SLIDE) ||
          model.actuator_dyntype[actuator] != mjDYN_NONE ||
          model.actuator_gaintype[actuator] != mjGAIN_FIXED ||
          model.actuator_gainprm[mjNGAIN * actuator] != 1 ||
          model.actuator_biastype[actuator] != mjBIAS_NONE ||
          !std::isfinite(model.actuator_gear[6 * actuator]) || model.actuator_gear[6 * actuator] == 0 ||
          !controlled.insert(joint).second || !mj_id2name(&model, mjOBJ_JOINT, joint))
      {
        return nullptr;
      }
      executor->joints_.push_back(joint);
      executor->commands_.push_back({mj_id2name(&model, mjOBJ_JOINT, joint)});
    }
    executor->Refresh();
    return executor;
  }

  bool MitExecutor::Submit(const std::vector<MitCommand>& commands)
  {
    return commands.size() == joints_.size() && SubmitGroup(commands);
  }

  bool MitExecutor::SubmitGroup(const std::vector<MitCommand>& commands)
  {
    const std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (commands.empty() || commands.size() > commands_.size())
    {
      return false;
    }
    auto next = commands_;
    std::set<std::string> received;
    for (const auto& command : commands)
    {
      auto slot = std::find_if(next.begin(), next.end(), [&](const MitCommand& value)
      {
        return value.joint_name == command.joint_name;
      });
      if (slot == next.end() || !received.insert(command.joint_name).second ||
          !std::isfinite(command.position) || !std::isfinite(command.velocity) ||
          !std::isfinite(command.kp) || !std::isfinite(command.kd) || !std::isfinite(command.torque) ||
          command.kp < 0 || command.kd < 0)
      {
        return false;
      }
      *slot = command;
    }
    commands_ = std::move(next);
    return true;
  }

  void MitExecutor::ApplyCommands()
  {
    for (int actuator = 0; actuator < model_.nu; ++actuator)
    {
      const int joint = joints_[actuator];
      const auto& command = commands_[actuator];
      mjtNum torque = command.kp * (command.position - data_.qpos[model_.jnt_qposadr[joint]]) +
                      command.kd * (command.velocity - data_.qvel[model_.jnt_dofadr[joint]]) + command.torque;
      if (model_.jnt_actfrclimited[joint])
      {
        const mjtNum* range = model_.jnt_actfrcrange + 2 * joint;
        torque = std::clamp(torque, range[0], range[1]);
      }
      mjtNum input = torque / model_.actuator_gear[6 * actuator];
      if (model_.actuator_forcelimited[actuator])
      {
        const mjtNum* range = model_.actuator_forcerange + 2 * actuator;
        input = std::clamp(input, range[0], range[1]);
      }
      if (model_.actuator_ctrllimited[actuator])
      {
        const mjtNum* range = model_.actuator_ctrlrange + 2 * actuator;
        input = std::clamp(input, range[0], range[1]);
      }
      data_.ctrl[actuator] = input;
    }
  }

  void MitExecutor::Refresh()
  {
    ApplyCommands();
    mj_forward(&model_, &data_);
  }

  void MitExecutor::Step()
  {
    const std::lock_guard<std::recursive_mutex> lock(mutex_);
    mj_step1(&model_, &data_);
    ApplyCommands();
    mj_step2(&model_, &data_);
    Refresh();
  }

  SimulationState MitExecutor::ReadState()
  {
    const std::lock_guard<std::recursive_mutex> lock(mutex_);
    Refresh();
    SimulationState state{data_.time, {}};
    for (size_t index = 0; index < joints_.size(); ++index)
    {
      const int joint = joints_[index];
      const int dof = model_.jnt_dofadr[joint];
      state.joints.push_back({commands_[index].joint_name, data_.qpos[model_.jnt_qposadr[joint]],
                              data_.qvel[dof], data_.qfrc_actuator[dof], data_.qfrc_bias[dof]});
    }
    return state;
  }

  void MitExecutor::Reset(int keyframe)
  {
    const std::lock_guard<std::recursive_mutex> lock(mutex_);
    mj_resetDataKeyframe(&model_, &data_, keyframe);
    for (auto& command : commands_)
    {
      command = MitCommand{command.joint_name};
    }
    Refresh();
  }
}  // namespace span_mujoco
