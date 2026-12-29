// 文件名: sim_robot.h
// 日期: 2026-11-17
// 描述: 封装 MuJoCo 生命周期、MIT 执行及可选的原生窗口。
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include "span_mujoco/mit_executor.h"

namespace span_mujoco {
  struct SimulationConfig
  {
    bool sim = false;  // 默认不启用仿真；当前 false 明确拒绝，不连接真机。
    bool viewer = true;  // auto_viewer 为 false 时，决定是否创建进程内窗口。
    std::string model_path;  // MJCF 路径。
    bool auto_viewer = false;  // 为 true 时优先在 Start() 拉起窗口子进程，无需调用 ShowWindow()。
    std::string viewer_executable{};  // 窗口子进程路径，留空时查找 SPAN_SIM_VIEWER_BIN 和程序或库所在目录。
  };

  /** @brief 仿真执行对象，不包含末端逆解或正式 SDK 运控算法。
   * 配置与生命周期由单个调用线程管理；Submit、ReadState 可与物理线程并发。
   */
  class SimRobot
  {
   public:
    /** @brief 加载模型并初始化，失败返回空指针及 error；暂不步进。 */
    static std::unique_ptr<SimRobot> Create(const SimulationConfig& config, std::string& error);
    /** @brief 停止并释放全部资源；有窗口时在创建它的主线程析构。 */
    ~SimRobot();
    /** @brief 提交初始命令后启动物理线程，运行中重复调用无效。
     * 自动窗口启动失败时 IsRunning() 为 false。进程内窗口关闭后，可在主线程再次启动并显示。 */
    void Start();
    /** @brief 暂停并等待物理线程结束；保留模型、状态和最新命令。 */
    void Stop();
    /** @brief 进程内窗口主循环。在创建窗口的主线程调用，关窗后停止仿真并返回。 */
    void ShowWindow();
    struct GuidePose
    {
      std::array<mjtNum, 3> position{};  // link6 在机械臂基座系中的位置，单位 m。
      std::array<mjtNum, 4> quaternion{};  // MuJoCo 顺序 wxyz。
    };
    using PoseCallback = std::function<bool(const GuidePose&)>;
    /** @brief 在主线程运行单臂拖球窗口，通过回调提供基座系中的 link6 目标位姿。
     * @param callback 在显示同步线程调用，返回 false 请求关窗。
     * @return 缺少窗口或模型坐标系不匹配时返回 false。
     */
    bool ShowPoseWindow(const PoseCallback& callback);
    /** @brief 返回物理线程是否正在运行。 */
    bool IsRunning() const;
    /** @brief 查询自动窗口上次断开时是否未报告正常关闭。 @return 异常断开为 true。 */
    bool ViewerFailed() const;
    /**
     * @brief 按关节名更新全部受控关节的 MIT 命令，不推进仿真时间。
     * @param commands 每个受控关节恰好一项。随附模型单臂 7 项、双臂 14 项，不含被动夹指。
     * @return 全部命令通过校验并写入时返回 true。数量不符或任一命令无效时返回 false，保留整批旧命令。
     */
    bool Submit(const std::vector<MitCommand>& commands);
    /**
     * @brief 只更新指定关节的 MIT 命令，未列出的关节继续使用原命令。
     * @param commands 一个或多个受控关节的命令。关节名必须唯一，数值必须有限，增益不能为负。
     * @return 整批写入时返回 true。列表为空、关节未知或任一命令无效时返回 false，所有命令保持不变。
     */
    bool SubmitGroup(const std::vector<MitCommand>& commands);
    /** @brief 返回同一仿真时刻的实际反馈，不推进时间。 */
    SimulationState ReadState();
    struct CameraImage
    {
      int width = 0;
      int height = 0;
      double sim_time = 0;  // 图像所用状态快照的仿真时间，秒。
      std::array<double, 9> k{};  // 行优先 OpenCV 针孔内参；正交相机为全零。
      std::array<double, 16> world_from_camera{};  // 行优先；相机轴为右、下、前，平移单位米。
      std::vector<std::uint8_t> rgb;  // 行优先、自顶向下 RGB24（width * height * 3 字节）。
    };
    /** @brief 从指定仿真相机离屏渲染一帧 RGB24 图像（不依赖桌面窗口，可与物理线程并发调用）。
     * @param camera_name MJCF 相机名称（如 "head_cam"、"left/wrist_cam"、"right/wrist_cam"）。
     * @param width 请求宽度（像素），非正值取相机默认宽度，最大为模型 offwidth。
     * @param height 请求高度（像素），非正值取相机默认高度，最大为模型 offheight。
     * @param out 接收 RGB24 图像与标定。宽高分别限制，以 out.width 和 out.height 为准。
     * @param error 失败时返回说明。
     * @return 成功为 true；相机不存在或无法初始化离屏上下文时为 false。
     */
    bool RenderCamera(const std::string& camera_name, int width, int height,
                      CameraImage& out, std::string& error);
    /** @brief 返回模型中声明的全部仿真相机名称。 */
    std::vector<std::string> CameraNames() const;

   private:
    struct Impl;
    explicit SimRobot(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;  // 持有模型、执行器、线程及窗口资源。
  };
}  // namespace span_mujoco
