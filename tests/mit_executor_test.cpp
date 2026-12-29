// 文件名: mit_executor_test.cpp
// 日期: 2026-11-17
// 描述: 用真实 MuJoCo 执行验证 MIT 命令、传动、反馈与时钟。
#include <array>
#include <atomic>
#include <limits>
#include <thread>
#include <gtest/gtest.h>
#include "span_mujoco/mit_executor.h"

namespace span_mujoco {
  class MitExecutorTest : public ::testing::Test
  {
   protected:
    void SetUp() override
    {
      // Reverse actuator order and use signed gear ratios to exercise name mapping.
      constexpr auto kXml = R"(
      <mujoco>
        <option timestep="0.002" gravity="0 0 0"/>
        <worldbody>
          <body><joint name="arm" type="slide" axis="1 0 0" actuatorfrcrange="-4 4"/>
            <geom type="sphere" size=".1" mass="1" contype="0" conaffinity="0"/></body>
          <body pos="0 1 0"><joint name="gripper" type="slide" axis="1 0 0"/>
            <geom type="sphere" size=".1" mass="1" contype="0" conaffinity="0"/>
            <body><joint name="finger" type="slide" axis="1 0 0"/>
              <geom type="sphere" size=".01" mass=".01" contype="0" conaffinity="0"/></body>
          </body>
        </worldbody>
        <actuator>
          <motor name="gripper_motor" joint="gripper" gear="-2" ctrlrange="-3 3" forcerange="-2 2"/>
          <motor name="arm_motor" joint="arm" gear="2" ctrlrange="-10 10" forcerange="-5 5"/>
        </actuator>
      </mujoco>)";
      std::array<char, 1024> error{};
      const std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
          mj_parseXMLString(kXml, nullptr, error.data(), error.size()), mj_deleteSpec);
      ASSERT_NE(spec, nullptr) << error.data();
      model_.reset(mj_compile(spec.get(), nullptr));
      ASSERT_NE(model_, nullptr);
      data_.reset(mj_makeData(model_.get()));
      executor_ = MitExecutor::Create(*model_, *data_, mutex_);
      ASSERT_NE(executor_, nullptr);
    }

    std::recursive_mutex mutex_;  // 与使用者共享的状态锁。
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};  // 两驱动模型。
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};  // 实际状态。
    std::unique_ptr<MitExecutor> executor_;  // 命令执行入口。
  };

  TEST_F(MitExecutorTest, GroupUpdatesKeepOtherTargetsAndRejectInvalidBatchAtomically)
  {
    ASSERT_TRUE(executor_->Submit({{"arm", 0, 0, 0, 0, 1}, {"gripper", 0, 0, 0, 0, 2}}));
    EXPECT_FALSE(executor_->Submit({{"arm", 0, 0, 0, 0, 3}}));
    ASSERT_TRUE(executor_->SubmitGroup({{"arm", 0, 0, 0, 0, 3}}));
    EXPECT_FALSE(executor_->SubmitGroup({{"arm", 0, 0, 0, 0, -1}, {"missing"}}));
    EXPECT_FALSE(executor_->SubmitGroup({{"gripper"}, {"gripper"}}));
    EXPECT_FALSE(executor_->SubmitGroup({}));
    const auto state = executor_->ReadState();
    EXPECT_DOUBLE_EQ(state.joints[0].torque, 2);
    EXPECT_DOUBLE_EQ(state.joints[1].torque, 3);
  }

  TEST_F(MitExecutorTest, MapsNamesAndReportsLimitedJointTorqueWithoutAdvancingTime)
  {
    ASSERT_TRUE(executor_->Submit({{"arm", 0, 0, 0, 0, 9}, {"gripper", 0, 0, 0, 0, 9}}));
    const auto state = executor_->ReadState();
    EXPECT_EQ(state.time, 0);
    ASSERT_EQ(state.joints.size(), 2);
    EXPECT_EQ(state.joints[0].joint_name, "gripper");
    EXPECT_EQ(state.joints[1].joint_name, "arm");
    EXPECT_DOUBLE_EQ(state.joints[0].torque, 4);
    EXPECT_DOUBLE_EQ(state.joints[1].torque, 4);
    EXPECT_DOUBLE_EQ(data_->ctrl[0], -2);
    EXPECT_DOUBLE_EQ(data_->ctrl[1], 2);
    EXPECT_DOUBLE_EQ(state.joints[1].position, 0);
  }

  TEST_F(MitExecutorTest, HoldsParametersAndRecomputesFromActualState)
  {
    ASSERT_TRUE(executor_->Submit({{"arm", 0.1, 0.2, 10, 2, 0.5}, {"gripper"}}));
    EXPECT_DOUBLE_EQ(executor_->ReadState().joints[1].torque, 1.9);
    executor_->Step();
    const auto state = executor_->ReadState();
    EXPECT_DOUBLE_EQ(state.time, model_->opt.timestep);
    EXPECT_GT(state.joints[1].position, 0);
    EXPECT_LT(state.joints[1].position, 0.1);
    EXPECT_GT(state.joints[1].velocity, 0);
    EXPECT_LT(state.joints[1].torque, 1.9);
    EXPECT_NEAR(state.joints[1].torque, 1.9 - 10 * state.joints[1].position - 2 * state.joints[1].velocity, 1e-12);
    EXPECT_DOUBLE_EQ(executor_->ReadState().time, state.time);
    executor_->Step();
    EXPECT_DOUBLE_EQ(executor_->ReadState().time, 2 * model_->opt.timestep);
  }

  TEST_F(MitExecutorTest, RejectsInvalidBatchAtomicallyAndResetClearsTargets)
  {
    ASSERT_TRUE(executor_->Submit({{"arm", 0, 0, 0, 0, 1}, {"gripper"}}));
    EXPECT_FALSE(executor_->Submit({{"arm", 0, 0, 0, 0, 3}, {"finger"}}));
    EXPECT_FALSE(executor_->Submit({{"arm"}, {"arm"}}));
    EXPECT_FALSE(executor_->Submit({{"arm"}, {"gripper", 0, 0, -1}}));
    EXPECT_FALSE(executor_->Submit({{"arm"}, {"gripper", std::numeric_limits<double>::quiet_NaN()}}));
    EXPECT_DOUBLE_EQ(executor_->ReadState().joints[1].torque, 1);
    executor_->Step();
    executor_->Reset();
    const auto state = executor_->ReadState();
    EXPECT_DOUBLE_EQ(state.time, 0);
    EXPECT_DOUBLE_EQ(state.joints[1].position, 0);
    EXPECT_DOUBLE_EQ(state.joints[1].velocity, 0);
    EXPECT_DOUBLE_EQ(state.joints[1].torque, 0);
  }

  TEST_F(MitExecutorTest, ConcurrentReadsAndCommandsDoNotAdvanceTheClock)
  {
    std::atomic<bool> valid{true};
    std::thread writer([&]()
    {
      for (int i = 0; i < 200; ++i)
      {
        if (!executor_->Submit({{"arm", 0, 0, 0, 0, 1}, {"gripper"}}))
        {
          valid = false;
        }
      }
    });
    std::thread reader([&]()
    {
      double previous = 0;
      for (int i = 0; i < 200; ++i)
      {
        const auto state = executor_->ReadState();
        if (state.time < previous || state.joints.size() != 2)
        {
          valid = false;
        }
        previous = state.time;
      }
    });
    constexpr int kSteps = 100;
    for (int i = 0; i < kSteps; ++i)
    {
      executor_->Step();
    }
    writer.join();
    reader.join();
    EXPECT_TRUE(valid);
    EXPECT_NEAR(executor_->ReadState().time, kSteps * model_->opt.timestep, 1e-12);
  }
  TEST_F(MitExecutorTest, RespectsControlLimitAndRejectsUnsupportedTransmission)
  {
    model_->actuator_ctrlrange[1] = 0.5;
    model_->actuator_ctrlrange[0] = -0.5;
    ASSERT_TRUE(executor_->Submit({{"arm"}, {"gripper", 0, 0, 0, 0, 9}}));
    EXPECT_DOUBLE_EQ(executor_->ReadState().joints[0].torque, 1);
    model_->actuator_gear[0] = 0;
    EXPECT_EQ(MitExecutor::Create(*model_, *data_, mutex_), nullptr);
    model_->actuator_gear[0] = -2;
    model_->actuator_trnid[2] = model_->actuator_trnid[0];
    EXPECT_EQ(MitExecutor::Create(*model_, *data_, mutex_), nullptr);
  }
}  // namespace span_mujoco
