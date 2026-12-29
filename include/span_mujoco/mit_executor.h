// 文件名: mit_executor.h
// 日期: 2026-11-17
// 描述: 线程安全的关节 MIT 命令接收、固定步长执行和状态读取。
#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <mujoco/mujoco.h>

namespace span_mujoco {
  struct MitCommand
  {
    std::string joint_name;  // 显式关节名称。
    mjtNum position = 0;  // rad 或 m。
    mjtNum velocity = 0;  // rad/s 或 m/s。
    mjtNum kp = 0;  // 位置增益，转动关节 N·m/rad，移动关节 N/m。
    mjtNum kd = 0;  // 速度增益，转动关节 N·m·s/rad，移动关节 N·s/m。
    mjtNum torque = 0;  // 关节侧前馈力矩（N·m）或力（N）。
  };

  struct JointState
  {
    std::string joint_name;  // 与命令对应的关节。
    mjtNum position;  // 实际关节位置，rad 或 m。
    mjtNum velocity;  // 实际关节速度，rad/s 或 m/s。
    mjtNum torque;  // 限幅后的执行器关节力矩（N·m）或力（N），不含接触反力。
    mjtNum bias_torque = 0;  // 当前自由度的偏置力矩，用于未接管手臂的位置保持。
  };

  struct SimulationState
  {
    mjtNum time;  // 所有字段共享的 MuJoCo 时间，单位 s。
    std::vector<JointState> joints;  // 按模型执行器顺序排列。
  };

  /** @brief 模型和数据由调用方持有，所有外部数据访问需持有同一个 mutex。
   * 每个受控 hinge 或 slide 关节绑定一个单位增益、无动态和偏置的 motor。
   * gear 须有限且非零。分步执行不支持 RK4 积分器。
   */
  class MitExecutor
  {
   public:
    /** @brief 校验传动和映射，失败返回空指针。 */
    static std::unique_ptr<MitExecutor> Create(const mjModel& model, mjData& data, std::recursive_mutex& mutex);
    /**
     * @brief 按关节名接收完整命令批次，供后续 Step() 使用。
     * @param commands 必须覆盖全部受控关节，且每个关节只出现一次。
     * @return 整批写入时返回 true。数量不符或校验失败时返回 false，保留原命令。
     */
    bool Submit(const std::vector<MitCommand>& commands);
    /**
     * @brief 更新指定关节，未列出的关节保留原命令。
     * @param commands 非空命令列表。关节名必须已注册且唯一，数值必须有限，增益不能为负。
     * @return 整批写入时返回 true。校验失败时返回 false，所有命令保持不变。
     */
    bool SubmitGroup(const std::vector<MitCommand>& commands);
    /** @brief 用最新命令计算力矩并推进一个模型步长。 */
    void Step();
    /** @brief 返回同一时刻的状态副本，读取不推进仿真。 */
    SimulationState ReadState();
    /** @brief 恢复 keyframe 或模型默认状态，清除旧命令，不推进时间。 */
    void Reset(int keyframe = -1);

   private:
    MitExecutor(const mjModel& model, mjData& data, std::recursive_mutex& mutex);
    void ApplyCommands();
    void Refresh();
    const mjModel& model_;  // 构造后模型传动参数保持固定。
    mjData& data_;  // 与渲染线程共享的数据。
    std::recursive_mutex& mutex_;  // 同时保护命令、状态和 MuJoCo 数据。
    std::vector<int> joints_;  // actuator ID 到 joint ID。
    std::vector<MitCommand> commands_;  // 最近一次完整命令。
  };
}  // namespace span_mujoco
