// 文件名: end_effector_control.cpp
// 日期: 2026-11-13
// 描述: 通过限位内的逆运动学和执行器力矩跟随末端引导球。

#include "span_mujoco/end_effector_control.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace span_mujoco {
  namespace {
    constexpr int kSpatialDimensions = 3;
    constexpr int kQuaternionSize = 4;
    constexpr int kRotationMatrixSize = 9;
    constexpr int kPoseDimensions = 6;
    constexpr int kMaxIterations = 120;
    constexpr mjtNum kPositionTolerance = 0.001;
    constexpr mjtNum kRotationTolerance = 0.008;
    constexpr mjtNum kRotationWeight = 0.25;
    constexpr mjtNum kDampingSquared = 0.000025;
    constexpr mjtNum kMaxJointIncrement = 0.18;
    constexpr mjtNum kMinLineSearchScale = 0.0625;

    /** @brief 计算世界坐标系下的位姿误差，旋转分量乘以长度权重。 */
    std::array<mjtNum, kPoseDimensions> PoseError(
        const mjData& data, int site_id, const mjtNum* position, const mjtNum* orientation)
    {
      std::array<mjtNum, kPoseDimensions> error{};
      mju_sub3(error.data(), position, data.site_xpos + kSpatialDimensions * site_id);
      std::array<mjtNum, kQuaternionSize> current{};
      std::array<mjtNum, kSpatialDimensions> local_rotation{};
      mju_mat2Quat(current.data(), data.site_xmat + kRotationMatrixSize * site_id);
      mju_subQuat(local_rotation.data(), orientation, current.data());
      mjtNum* world_rotation = error.data() + kSpatialDimensions;
      mju_rotVecQuat(world_rotation, local_rotation.data(), current.data());
      mju_scl3(world_rotation, world_rotation, kRotationWeight);
      return error;
    }
  }  // namespace

  EndEffectorControl::EndEffectorControl(const mjModel& model, mjData& data)
      : model_(model), data_(data), ik_data_(mj_makeData(&model), mj_deleteData),
        jacobian_position_(kSpatialDimensions * model.nv), jacobian_rotation_(kSpatialDimensions * model.nv)
  {
  }

  std::unique_ptr<EndEffectorControl> EndEffectorControl::Create(const mjModel& model, mjData& data)
  {
    int site = mj_name2id(&model, mjOBJ_SITE, "end_effector");
    if (site < 0) site = mj_name2id(&model, mjOBJ_SITE, "left_end_effector");
    const int guide = mj_name2id(&model, mjOBJ_BODY, "end_effector_target");
    if (site < 0 || guide < 0 || model.body_mocapid[guide] < 0)
    {
      return nullptr;
    }

    auto control = std::unique_ptr<EndEffectorControl>(new EndEffectorControl(model, data));
    if (!control->ik_data_)
    {
      return nullptr;
    }

    control->site_id_ = site;
    control->mocap_id_ = model.body_mocapid[guide];
    for (int axis = 0; axis < kArmAxes; ++axis)
    {
      const std::string name = "left_arm_joint" + std::to_string(axis + 1);
      const int joint = mj_name2id(&model, mjOBJ_JOINT, name.c_str());
      const int actuator = mj_name2id(&model, mjOBJ_ACTUATOR, ("act_" + name).c_str());
      if (joint < 0 || actuator < 0 || model.jnt_type[joint] != mjJNT_HINGE ||
          !model.jnt_limited[joint] || model.actuator_trntype[actuator] != mjTRN_JOINT ||
          model.actuator_trnid[2 * actuator] != joint)
      {
        return nullptr;
      }
      control->joints_[axis] = joint;
      control->actuators_[axis] = actuator;
    }

    control->AlignTarget();
    return control;
  }

  void EndEffectorControl::AlignTarget()
  {
    mj_kinematics(&model_, &data_);
    const mjtNum* position = data_.site_xpos + kSpatialDimensions * site_id_;
    std::copy_n(position, kSpatialDimensions, last_request_.begin());
    mju_mat2Quat(last_request_.data() + kSpatialDimensions, data_.site_xmat + kRotationMatrixSize * site_id_);
    mju_copy3(data_.mocap_pos + kSpatialDimensions * mocap_id_, last_request_.data());
    mju_copy4(data_.mocap_quat + kQuaternionSize * mocap_id_, last_request_.data() + kSpatialDimensions);
    for (int axis = 0; axis < kArmAxes; ++axis)
    {
      joint_target_[axis] = data_.qpos[model_.jnt_qposadr[joints_[axis]]];
    }
  }

  void EndEffectorControl::UpdateTarget()
  {
    const mjtNum* position = data_.mocap_pos + kSpatialDimensions * mocap_id_;
    const mjtNum* orientation = data_.mocap_quat + kQuaternionSize * mocap_id_;
    const auto last_orientation = last_request_.begin() + kSpatialDimensions;
    if (std::equal(position, position + kSpatialDimensions, last_request_.begin()) &&
        std::equal(orientation, orientation + kQuaternionSize, last_orientation))
    {
      return;
    }
    std::copy_n(position, kSpatialDimensions, last_request_.begin());
    std::copy_n(orientation, kQuaternionSize, last_orientation);

    auto candidate = joint_target_;
    mju_copy(ik_data_->qpos, data_.qpos, model_.nq);
    const auto evaluate = [&](const std::array<mjtNum, kArmAxes>& angles)
    {
      for (int axis = 0; axis < kArmAxes; ++axis)
      {
        ik_data_->qpos[model_.jnt_qposadr[joints_[axis]]] = angles[axis];
      }
      mj_kinematics(&model_, ik_data_.get());
      return PoseError(*ik_data_, site_id_, position, orientation);
    };
    auto error = evaluate(candidate);

    for (int iteration = 0; iteration < kMaxIterations; ++iteration)
    {
      if (mju_norm3(error.data()) <= kPositionTolerance &&
          mju_norm3(error.data() + kSpatialDimensions) <= kRotationTolerance * kRotationWeight)
      {
        joint_target_ = candidate;
        return;
      }

      mj_comPos(&model_, ik_data_.get());
      mj_jacSite(&model_, ik_data_.get(), jacobian_position_.data(), jacobian_rotation_.data(), site_id_);
      std::array<mjtNum, kPoseDimensions * kArmAxes> jacobian{};
      for (int row = 0; row < kSpatialDimensions; ++row)
      {
        for (int axis = 0; axis < kArmAxes; ++axis)
        {
          const int column = model_.jnt_dofadr[joints_[axis]];
          jacobian[row * kArmAxes + axis] = jacobian_position_[row * model_.nv + column];
          jacobian[(row + kSpatialDimensions) * kArmAxes + axis] =
              kRotationWeight * jacobian_rotation_[row * model_.nv + column];
        }
      }

      std::array<mjtNum, kArmAxes * kArmAxes> normal{};
      std::array<mjtNum, kArmAxes> gradient{};
      std::array<mjtNum, kArmAxes> increment{};
      mju_mulMatTMat(normal.data(), jacobian.data(), jacobian.data(), kPoseDimensions, kArmAxes, kArmAxes);
      mju_mulMatTVec(gradient.data(), jacobian.data(), error.data(), kPoseDimensions, kArmAxes);
      for (int axis = 0; axis < kArmAxes; ++axis)
      {
        normal[axis * kArmAxes + axis] += kDampingSquared;
      }
      mju_cholFactor(normal.data(), kArmAxes, 0);
      mju_cholSolve(increment.data(), normal.data(), gradient.data(), kArmAxes);
      const mjtNum length = mju_norm(increment.data(), kArmAxes);
      if (length > kMaxJointIncrement)
      {
        mju_scl(increment.data(), increment.data(), kMaxJointIncrement / length, kArmAxes);
      }

      const mjtNum previous_error = mju_norm(error.data(), kPoseDimensions);
      bool improved = false;
      for (mjtNum scale = 1; scale >= kMinLineSearchScale; scale *= 0.5)
      {
        auto next = candidate;
        for (int axis = 0; axis < kArmAxes; ++axis)
        {
          const mjtNum* range = model_.jnt_range + 2 * joints_[axis];
          next[axis] = std::clamp(candidate[axis] + scale * increment[axis], range[0], range[1]);
        }
        auto next_error = evaluate(next);
        if (mju_norm(next_error.data(), kPoseDimensions) < previous_error)
        {
          candidate = next;
          error = next_error;
          improved = true;
          break;
        }
      }
      if (!improved)
      {
        return;
      }
    }
  }

  std::vector<MitCommand> EndEffectorControl::GenerateCommands()
  {
    if (data_.time < last_time_)
    {
      AlignTarget();
    }
    last_time_ = data_.time;
    UpdateTarget();
    constexpr std::array<mjtNum, kArmAxes> kPositionGain{150, 240, 190, 90, 55, 42};
    constexpr std::array<mjtNum, kArmAxes> kVelocityGain{12, 18, 14, 8, 4, 3};
    // Refresh compensation without advancing physical time.
    mj_forward(&model_, &data_);
    std::vector<MitCommand> commands;
    for (int actuator = 0; actuator < model_.nu; ++actuator)
    {
      const int joint = model_.actuator_trnid[2 * actuator];
      // Preserve the existing native gripper motor input as feedforward torque.
      commands.push_back({mj_id2name(&model_, mjOBJ_JOINT, joint), 0, 0, 0, 0,
                         data_.ctrl[actuator] * model_.actuator_gear[6 * actuator]});
    }
    for (int axis = 0; axis < kArmAxes; ++axis)
    {
      auto& command = commands[actuators_[axis]];
      command.position = joint_target_[axis];
      command.velocity = 0;
      command.kp = kPositionGain[axis];
      command.kd = kVelocityGain[axis];
      command.torque = data_.qfrc_bias[model_.jnt_dofadr[joints_[axis]]];
    }
    return commands;
  }
}  // namespace span_mujoco
