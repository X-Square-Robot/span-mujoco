// 文件名: end_effector_control.h
// 日期: 2026-11-13
// 描述: 根据末端引导球的目标位姿驱动 Span 六轴单臂。

#pragma once

#include <array>
#include <memory>
#include <vector>

#include <mujoco/mujoco.h>
#include "span_mujoco/mit_executor.h"

namespace span_mujoco {
  /** @brief 使用 MuJoCo 模型和仿真数据驱动单臂的六个执行器。 */
  class EndEffectorControl
  {
   public:
    /** @brief 绑定单臂模型并初始化末端引导球，映射无效时返回空指针。 */
    static std::unique_ptr<EndEffectorControl> Create(const mjModel& model, mjData& data);

    /** @brief 生成完整 MIT 命令，调用方持有共享锁，函数不推进时间。 */
    std::vector<MitCommand> GenerateCommands();
    /** @brief Reset 后同步引导球和局部逆解目标，调用方持有共享锁。 */
    void AlignTarget();

   private:
    static constexpr int kArmAxes = 6;

    EndEffectorControl(const mjModel& model, mjData& data);

    const mjModel& model_;  // 由调用方持有的单臂模型。
    mjData& data_;  // 由调用方持有的物理状态和引导球目标。
    std::unique_ptr<mjData, decltype(&mj_deleteData)> ik_data_;  // 隔离逆运动学和物理状态。
    int site_id_ = -1;  // 末端坐标系。
    int mocap_id_ = -1;  // 引导球。
    std::array<int, kArmAxes> joints_{};  // 从基座到末端的关节 ID。
    std::array<int, kArmAxes> actuators_{};  // 对应的力矩执行器。
    std::array<mjtNum, kArmAxes> joint_target_{};  // 已接受的关节目标。
    std::array<mjtNum, 7> last_request_{};  // 上次尝试求解的位姿。
    mjtNum last_time_ = 0;  // 用于检测仿真时间回退。
    std::vector<mjtNum> jacobian_position_;  // 末端位置雅可比工作区。
    std::vector<mjtNum> jacobian_rotation_;  // 末端旋转雅可比工作区。


    /** @brief 求解引导球位姿，找到解时更新关节目标。 */
    void UpdateTarget();
  };
}  // namespace span_mujoco
