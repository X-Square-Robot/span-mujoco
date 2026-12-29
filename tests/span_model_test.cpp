// 文件名: span_model_test.cpp
// 日期: 2026-11-12
// 描述: 验证 SpanV2 的模型加载、双臂装配与动力学参数。

#include <array>
#include <string>
#include <memory>

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

namespace {
  constexpr int kWorldBodyId = 0;
  constexpr int kGripperJointCount = 3;
  constexpr int kGripperActuatorCount = 1;
  constexpr int kFingerCount = 2;
  constexpr std::array kArmJointNames{
      "left_arm_joint1", "left_arm_joint2", "left_arm_joint3",
      "left_arm_joint4", "left_arm_joint5", "left_arm_joint6"};

  /** @brief 从交付的 MJCF 加载一台带 G 夹爪的固定基座六轴单臂。 */
  TEST(SpanV2Model, LoadsOneFixedBaseArmWithGripper)
  {
    std::array<char, 1024> load_error{};
    const std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
        mj_loadXML(SPAN_MODEL_PATH, nullptr, load_error.data(), load_error.size()), mj_deleteModel);
    ASSERT_NE(model, nullptr) << load_error.data();

    const int base_id = mj_name2id(model.get(), mjOBJ_BODY, "left_arm_base_link");
    ASSERT_GE(base_id, 0);
    EXPECT_EQ(model->body_parentid[base_id], kWorldBodyId);
    EXPECT_EQ(model->body_jntnum[base_id], 0);
    EXPECT_EQ(model->njnt, kArmJointNames.size() + kGripperJointCount);
    EXPECT_EQ(model->nu, kArmJointNames.size() + kGripperActuatorCount);
    EXPECT_EQ(model->neq, kFingerCount);
    EXPECT_GT(model->nmesh, 0);

    const int floor = mj_name2id(model.get(), mjOBJ_GEOM, "display_floor");
    ASSERT_GE(floor, 0);
    EXPECT_EQ(model->geom_contype[floor], 0);
    EXPECT_EQ(model->geom_conaffinity[floor], 0);

    // 单臂组件按 left_ 挂载，相机和两个末端标记均跟随腕部刚体。
    const int wrist = mj_name2id(model.get(), mjOBJ_BODY, "left_arm_link6");
    ASSERT_GE(wrist, 0);
    for (const auto* name : {"left_flange", "left_end_effector"})
    {
      const int site = mj_name2id(model.get(), mjOBJ_SITE, name);
      ASSERT_GE(site, 0) << name;
      EXPECT_EQ(model->site_bodyid[site], wrist);
    }
    const int cam = mj_name2id(model.get(), mjOBJ_CAMERA, "left_wrist_cam");
    ASSERT_GE(cam, 0);
    EXPECT_EQ(model->cam_bodyid[cam], wrist);
    EXPECT_DOUBLE_EQ(model->cam_fovy[cam], 58);

    for (const auto* joint_name : kArmJointNames)
    {
      const int joint_id = mj_name2id(model.get(), mjOBJ_JOINT, joint_name);
      ASSERT_GE(joint_id, 0) << joint_name;
      EXPECT_EQ(model->jnt_type[joint_id], mjJNT_HINGE) << joint_name;
      EXPECT_TRUE(model->jnt_limited[joint_id]) << joint_name;
      EXPECT_EQ(model->jnt_group[joint_id], 3) << joint_name;
    }
  }
}  // namespace

namespace {
  // 使用场景世界坐标验证双臂安装间距、地面和主摄光轴。
  TEST(SpanV2Model, DualArmUsesBracketMountsAndFixedRgbCamera)
  {
    std::array<char, 1024> error{};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
        mj_loadXML(SPAN_DUAL_MODEL_PATH, nullptr, error.data(), error.size()), mj_deleteModel);
    ASSERT_NE(model, nullptr) << error.data();
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
    ASSERT_NE(data, nullptr);
    const int startup = mj_name2id(model.get(), mjOBJ_KEY, "startup");
    ASSERT_GE(startup, 0);
    mj_resetDataKeyframe(model.get(), data.get(), startup);
    mj_forward(model.get(), data.get());
    EXPECT_EQ(model->nu, 14);
    EXPECT_GE(mj_name2id(model.get(), mjOBJ_MESH, "head_base_plate"), 0);
    EXPECT_GE(mj_name2id(model.get(), mjOBJ_MESH, "head_bracket_v1"), 0);
    constexpr mjtNum kHalfSpacing = 0.266;
    constexpr mjtNum kPlateThickness = 0.015;
    for (const std::string side : {"left/", "right/"})
    {
      const int base = mj_name2id(model.get(), mjOBJ_BODY, (side + "arm_base_link").c_str());
      ASSERT_GE(base, 0);
      EXPECT_DOUBLE_EQ(data->xpos[3 * base], 0.5);
      EXPECT_NEAR(data->xpos[3 * base + 1], side == "left/" ? kHalfSpacing : -kHalfSpacing, 1e-6);
      EXPECT_DOUBLE_EQ(data->xpos[3 * base + 2], 0);
      for (int axis = 1; axis <= 7; ++axis)
      {
        const auto name = side + "arm_" + (axis == 7 ? "gripper" : "joint" + std::to_string(axis));
        const int joint = mj_name2id(model.get(), mjOBJ_JOINT, name.c_str());
        ASSERT_GE(joint, 0) << name;
        int matches = 0;
        for (int i = 0; i < model->nu; ++i) matches += model->actuator_trnid[2 * i] == joint;
        EXPECT_EQ(matches, 1) << name;
      }
    }
    const int floor = mj_name2id(model.get(), mjOBJ_GEOM, "floor");
    ASSERT_GE(floor, 0);
    EXPECT_NE(model->geom_contype[floor], 0);
    EXPECT_NE(model->geom_conaffinity[floor], 0);
    EXPECT_DOUBLE_EQ(data->geom_xpos[3 * floor + 2], -kPlateThickness);
    EXPECT_EQ(mj_name2id(model.get(), mjOBJ_GEOM, "tabletop"), -1);
    const int cam = mj_name2id(model.get(), mjOBJ_CAMERA, "head_cam");
    ASSERT_GE(cam, 0);
    EXPECT_EQ(model->vis.global.cameraid, -1);
    EXPECT_EQ(model->cam_mode[cam], mjCAMLIGHT_FIXED);
    EXPECT_DOUBLE_EQ(model->cam_fovy[cam], 55);
    EXPECT_EQ(model->cam_resolution[2 * cam], 1280);
    EXPECT_EQ(model->cam_resolution[2 * cam + 1], 720);
    constexpr mjtNum kPosition[] = {0.578968, 0, 0.521643};
    constexpr mjtNum kForward[] = {0.642788, 0, -0.766044};
    for (int axis = 0; axis < 3; ++axis)
    {
      EXPECT_NEAR(data->cam_xpos[3 * cam + axis], kPosition[axis], 1e-5);
      EXPECT_NEAR(-data->cam_xmat[9 * cam + 3 * axis + 2], kForward[axis], 1e-5);
    }
    EXPECT_GE(mj_name2id(model.get(), mjOBJ_CAMERA, "left/wrist_cam"), 0);
    EXPECT_GE(mj_name2id(model.get(), mjOBJ_CAMERA, "right/wrist_cam"), 0);
  }

  TEST(SpanV2Model, DualArmBodyHasNoKeyframesOrActuators)
  {
    std::array<char, 1024> error{};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
        mj_loadXML(SPAN_DUAL_ARM_MODEL_PATH, nullptr, error.data(), error.size()), mj_deleteModel);
    ASSERT_NE(model, nullptr) << error.data();
    EXPECT_EQ(model->nkey, 0);
    EXPECT_EQ(model->nu, 0);
    EXPECT_EQ(model->njnt, 18);
    EXPECT_GE(mj_name2id(model.get(), mjOBJ_CAMERA, "head_cam"), 0);
    EXPECT_GE(mj_name2id(model.get(), mjOBJ_CAMERA, "left/wrist_cam"), 0);
    EXPECT_GE(mj_name2id(model.get(), mjOBJ_CAMERA, "right/wrist_cam"), 0);
  }

  /** @brief 裸臂和夹爪的模型入口应能独立加载，仅包含组件自身的关节。 */
  TEST(ModelComponents, ArmAndGripperLoadIndependently)
  {
    for (const char* path : {"/arm/SpanV2/SpanV2.xml", "/gripper/ArtiXonGGripperV1/ArtiXonGGripperV1.xml"})
    {
      SCOPED_TRACE(path);
      const std::string file = std::string(SIM_MODEL_DIR) + path;
      std::array<char, 1024> error{};
      const std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
          mj_loadXML(file.c_str(), nullptr, error.data(), error.size()), mj_deleteModel);
      ASSERT_NE(model, nullptr) << error.data();
      const bool is_arm = std::string(path).find("/arm/") == 0;
      EXPECT_EQ(model->njnt, is_arm ? kArmJointNames.size() : kGripperJointCount);
      EXPECT_EQ(mj_name2id(model.get(), mjOBJ_JOINT, "arm_joint6") >= 0, is_arm);
      EXPECT_EQ(mj_name2id(model.get(), mjOBJ_JOINT, "gripper") >= 0, !is_arm);
    }
  }

  /** @brief 验证两个 SpanV2 场景都装入与 URDF 一致的臂段质量。 */
  TEST(SpanV2Model, UsesUrdfMassesOnEveryMountedArm)
  {
    constexpr std::array kLinkMasses{0.251032, 1.460759, 0.30805, 0.278524, 1.059053, 0.001336};
    for (const bool dual : {false, true})
    {
      const char* path = dual ? SPAN_DUAL_MODEL_PATH : SPAN_MODEL_PATH;
      std::array<char, 1024> error{};
      std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
          mj_loadXML(path, nullptr, error.data(), error.size()), mj_deleteModel);
      ASSERT_NE(model, nullptr) << error.data();
      for (int arm = 0; arm < (dual ? 2 : 1); ++arm)
      {
        const std::string prefix = dual ? (arm == 0 ? "left/" : "right/") : "left_";
        for (std::size_t i = 0; i < kLinkMasses.size(); ++i)
        {
          const std::string name = prefix + "arm_link" + std::to_string(i + 1);
          const int body = mj_name2id(model.get(), mjOBJ_BODY, name.c_str());
          ASSERT_GE(body, 0) << name;
          EXPECT_DOUBLE_EQ(model->body_mass[body], kLinkMasses[i]) << name;
        }
        EXPECT_GE(mj_name2id(model.get(), mjOBJ_CAMERA, (prefix + "wrist_cam").c_str()), 0);
        EXPECT_GE(mj_name2id(model.get(), mjOBJ_JOINT, (prefix + "arm_gripper").c_str()), 0);
      }
    }
  }
}  // namespace
