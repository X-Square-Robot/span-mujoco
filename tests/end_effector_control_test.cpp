// 文件名: end_effector_control_test.cpp
// 日期: 2026-11-13
// 描述: 用真实 SpanV2 模型验证末端目标跟随。

#include <array>
#include <memory>
#include <string>

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include "span_mujoco/end_effector_control.h"

namespace span_mujoco {
  namespace {
    constexpr int kStepsToSettle = 1250;
    constexpr int kPositionSize = 3;
    constexpr int kQuaternionSize = 4;
    constexpr int kMatrixSize = 9;
    constexpr mjtNum kPositionTolerance = 0.006;
    constexpr mjtNum kOrientationTolerance = 0.04;
    using ArmJoints = std::array<mjtNum, 6>;
    constexpr ArmJoints kFirstTarget{0.24, 0.35, -0.42, 0.3, 0.15, 0.20};
    constexpr ArmJoints kSecondTarget{0.15, 0.40, -0.51, 0.35, 0.08, -0.12};

    /** @brief 加载真实模型并通过末端引导球输入目标。 */
    class SpanV2EndEffectorTest : public ::testing::Test
    {
     protected:
      void SetUp() override
      {
        std::array<char, 1024> error{};
        model_.reset(mj_loadXML(SPAN_MODEL_PATH, nullptr, error.data(), error.size()));
        ASSERT_NE(model_, nullptr) << error.data();
        actual_.reset(mj_makeData(model_.get()));
        reference_.reset(mj_makeData(model_.get()));
        ASSERT_NE(actual_, nullptr);
        ASSERT_NE(reference_, nullptr);
        const int startup = mj_name2id(model_.get(), mjOBJ_KEY, "startup");
        ASSERT_GE(startup, 0);
        mj_resetDataKeyframe(model_.get(), actual_.get(), startup);
        executor_ = MitExecutor::Create(*model_, *actual_, mutex_);
        ASSERT_NE(executor_, nullptr);
        control_ = EndEffectorControl::Create(*model_, *actual_);
        ASSERT_NE(control_, nullptr);

        site_ = mj_name2id(model_.get(), mjOBJ_SITE, "end_effector");
        if (site_ < 0) site_ = mj_name2id(model_.get(), mjOBJ_SITE, "left_end_effector");
        const int guide_body = mj_name2id(model_.get(), mjOBJ_BODY, "end_effector_target");
        ASSERT_GE(site_, 0);
        ASSERT_GE(guide_body, 0);
        guide_ = model_->body_mocapid[guide_body];
        ASSERT_GE(guide_, 0);
      }

      /** @brief 用独立的正运动学生成已知可达的目标位姿。 */
      void SetReachableTarget(const ArmJoints& angles)
      {
        for (size_t axis = 0; axis < angles.size(); ++axis)
        {
          const std::string name = "left_arm_joint" + std::to_string(axis + 1);
          const int joint = mj_name2id(model_.get(), mjOBJ_JOINT, name.c_str());
          ASSERT_GE(joint, 0);
          reference_->qpos[model_->jnt_qposadr[joint]] = angles[axis];
        }
        mj_forward(model_.get(), reference_.get());
        mju_copy3(actual_->mocap_pos + kPositionSize * guide_, reference_->site_xpos + kPositionSize * site_);
        mju_mat2Quat(actual_->mocap_quat + kQuaternionSize * guide_, reference_->site_xmat + kMatrixSize * site_);
      }

      /** @brief 运行真实物理步进，检查末端和固定基座。 */
      void ExpectArmToReachReference()
      {
        for (int step = 0; step < kStepsToSettle; ++step)
        {
          ASSERT_TRUE(executor_->Submit(control_->GenerateCommands()));
          executor_->Step();
        }
        mj_kinematics(model_.get(), actual_.get());

        std::array<mjtNum, kPositionSize> rotation_error{};
        std::array<mjtNum, kQuaternionSize> actual_orientation{};
        std::array<mjtNum, kQuaternionSize> reference_orientation{};
        mju_mat2Quat(actual_orientation.data(), actual_->site_xmat + kMatrixSize * site_);
        mju_mat2Quat(reference_orientation.data(), reference_->site_xmat + kMatrixSize * site_);
        mju_subQuat(rotation_error.data(), reference_orientation.data(), actual_orientation.data());
        EXPECT_LT(mju_dist3(reference_->site_xpos + kPositionSize * site_,
                            actual_->site_xpos + kPositionSize * site_), kPositionTolerance);
        EXPECT_LT(mju_norm3(rotation_error.data()), kOrientationTolerance);

        const int base = mj_name2id(model_.get(), mjOBJ_BODY, "left_arm_base_link");
        ASSERT_GE(base, 0);
        EXPECT_EQ(mju_dist3(model_->body_pos + kPositionSize * base, actual_->xpos + kPositionSize * base), 0);
      }

      std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};  // SpanV2 模型。
      std::unique_ptr<mjData, decltype(&mj_deleteData)> actual_{nullptr, mj_deleteData};  // 物理状态。
      std::unique_ptr<mjData, decltype(&mj_deleteData)> reference_{nullptr, mj_deleteData};  // 目标参考位姿。
      std::unique_ptr<EndEffectorControl> control_;  // 与原生窗口共用的控制模块。
      std::recursive_mutex mutex_;  // 共享状态锁。
      std::unique_ptr<MitExecutor> executor_;  // 唯一物理执行入口。
      int site_ = -1;  // 末端坐标系 ID。
      int guide_ = -1;  // 引导球 mocap ID。
    };
  }  // namespace

  TEST_F(SpanV2EndEffectorTest, FollowsReachablePositionAndOrientation)
  {
    SetReachableTarget(kFirstTarget);
    ExpectArmToReachReference();
  }

  TEST_F(SpanV2EndEffectorTest, HoldsLastReachablePoseAndRecovers)
  {
    SetReachableTarget(kFirstTarget);
    ASSERT_NO_FATAL_FAILURE(ExpectArmToReachReference());

    constexpr mjtNum kUnreachableX = 2;
    actual_->mocap_pos[kPositionSize * guide_] = kUnreachableX;
    ExpectArmToReachReference();
    EXPECT_EQ(actual_->mocap_pos[kPositionSize * guide_], kUnreachableX);

    SetReachableTarget(kSecondTarget);
    ExpectArmToReachReference();
  }
  TEST_F(SpanV2EndEffectorTest, GeneratesCompensationOnceAndResetAlignsWithoutStepping)
  {
    const auto commands = control_->GenerateCommands();
    ASSERT_EQ(commands.size(), 7);
    EXPECT_DOUBLE_EQ(actual_->time, 0);
    ASSERT_TRUE(executor_->Submit(commands));
    const auto state = executor_->ReadState();
    for (size_t axis = 0; axis < kFirstTarget.size(); ++axis)
    {
      const int joint = mj_name2id(model_.get(), mjOBJ_JOINT, commands[axis].joint_name.c_str());
      const int dof = model_->jnt_dofadr[joint];
      EXPECT_DOUBLE_EQ(commands[axis].velocity, 0);
      EXPECT_NEAR(commands[axis].torque, actual_->qfrc_bias[dof], 1e-12);
      EXPECT_NEAR(state.joints[axis].torque, commands[axis].torque, 1e-12);
    }
    EXPECT_EQ(commands.back().joint_name, "left_arm_gripper");
    EXPECT_DOUBLE_EQ(commands.back().kp, 0);
    SetReachableTarget(kFirstTarget);
    ExpectArmToReachReference();

    const int startup = mj_name2id(model_.get(), mjOBJ_KEY, "startup");
    executor_->Reset(startup);
    control_->AlignTarget();
    EXPECT_DOUBLE_EQ(actual_->time, 0);
    EXPECT_DOUBLE_EQ(mju_dist3(actual_->mocap_pos, actual_->site_xpos + kPositionSize * site_), 0);
    ASSERT_TRUE(executor_->Submit(control_->GenerateCommands()));
    const auto reset = executor_->ReadState();
    EXPECT_DOUBLE_EQ(reset.time, 0);
    for (size_t axis = 0; axis < kFirstTarget.size(); ++axis)
    {
      const int joint = mj_name2id(model_.get(), mjOBJ_JOINT, reset.joints[axis].joint_name.c_str());
      EXPECT_DOUBLE_EQ(reset.joints[axis].position, model_->key_qpos[startup * model_->nq +
                                                                  model_->jnt_qposadr[joint]]);
    }
  }
}  // namespace span_mujoco
