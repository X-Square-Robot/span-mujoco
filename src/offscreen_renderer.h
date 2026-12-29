// 文件名: offscreen_renderer.h
// 描述: MuJoCo 离屏相机渲染器（跨线程安全，不依赖桌面窗口）。
#pragma once

#include <memory>
#include <string>

#include <mujoco/mujoco.h>

#include "span_mujoco/sim_robot.h"

namespace span_mujoco {
  class OffscreenRenderer
  {
   public:
    OffscreenRenderer();
    ~OffscreenRenderer();
    OffscreenRenderer(const OffscreenRenderer&) = delete;
    OffscreenRenderer& operator=(const OffscreenRenderer&) = delete;

    /** @brief 使用给定模型与当前状态副本离屏渲染指定相机。
     * @param model MuJoCo 模型（仅只读）。
     * @param data 已拷贝好的状态快照（本函数内部会调用 mj_forward）。
     * @param camera_name MJCF 相机名称。
     * @param width 请求宽度（<=0 使用默认分辨率）。
     * @param height 请求高度（<=0 使用默认分辨率）。
     * @param out 输出自顶向下 RGB24 图像。
     * @param error 失败原因。
     * @return 成功为 true。
     */
    bool Render(const mjModel* model, mjData* data, const std::string& camera_name,
                int width, int height, SimRobot::CameraImage& out, std::string& error);

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace span_mujoco
