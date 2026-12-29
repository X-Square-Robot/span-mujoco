// 文件名: span_viewer.cpp
// 日期: 2026-11-13
// 描述: 在 MuJoCo 原生窗口中拖动 Span 六轴单臂的末端引导球。

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <memory>
#include <thread>

#include <mujoco/mujoco.h>

#include "span_mujoco/end_effector_control.h"
#include "glfw_adapter.h"
#include "simulate.h"

namespace {
  using Clock = std::chrono::steady_clock;

  /**
   * @brief 根据当前程序路径显示单臂拖球和双臂关节示例的启动命令。
   * @param viewer 当前拖球程序的启动路径。
   * @param scene 用户传入的场景文件路径。
   */
  void PrintSceneHelp(const std::filesystem::path& viewer, const std::filesystem::path& scene)
  {
    std::cerr << "This viewer requires a single arm with six controlled joints, "
                 "an end-effector site and a mocap target.\n";
    const auto dir = scene.parent_path();
    const auto single = dir / "span_v2.xml";
    const auto dual = dir / "span_v2_dual.xml";
    const auto example = viewer.parent_path() / "mit_call_example";
    std::error_code ec;
    if (std::filesystem::is_regular_file(single, ec))
    {
      std::cerr << "Single-arm drag:\n  " << viewer << ' ' << single << '\n';
    }
    if (std::filesystem::is_regular_file(dual, ec))
    {
      std::cerr << "Dual-arm motion:\n  " << example << ' ' << dual << " --sim\n";
    }
  }

  /** @brief 按窗口的运行状态和速度设置推进物理，由渲染线程接收鼠标事件。 */
  void RunPhysics(mujoco::Simulate& viewer, const mjModel& model, mjData& data,
                  span_mujoco::EndEffectorControl& control, span_mujoco::MitExecutor& executor)
  {
    constexpr auto kPollInterval = std::chrono::milliseconds(1);
    constexpr double kMaxCatchUpSeconds = 0.02;
    auto previous = Clock::now();
    double pending_time = 0;
    while (!viewer.exitrequest.load())
    {
      std::this_thread::sleep_for(kPollInterval);
      const mujoco::MutexLock lock(viewer.mtx);
      const auto now = Clock::now();
      const double elapsed = std::chrono::duration<double>(now - previous).count();
      previous = now;

      // Reload 复位当前加载的单臂模型。
      if (viewer.uiloadrequest.exchange(0))
      {
        viewer.pending_.reset = true;
      }
      viewer.droploadrequest.store(0);
      if (viewer.loadrequest)
      {
        continue;
      }
      // Enable native Pause/Run while the application remains the only step owner.
      constexpr int kSimulationSection = 2;
      constexpr int kRunItem = 0;
      constexpr int kRequiresModel = 2;
      viewer.ui0.sect[kSimulationSection].item[kRunItem].state = kRequiresModel;
      if (viewer.pending_.reset || viewer.pending_.load_key)
      {
        const int key = viewer.pending_.load_key ? viewer.key : mj_name2id(&model, mjOBJ_KEY, "startup");
        executor.Reset(key);
        control.AlignTarget();
        viewer.pending_.reset = false;
        viewer.pending_.load_key = false;
        std::copy_n(data.qpos, model.nq, viewer.qpos_.begin());
        viewer.qpos_prev_ = viewer.qpos_;
        std::copy_n(data.ctrl, model.nu, viewer.ctrl_.begin());
        viewer.ctrl_prev_ = viewer.ctrl_;
        viewer.pending_.ui_update_joint = true;
        viewer.pending_.ui_update_ctrl = true;
        viewer.pert.active = 0;
        viewer.pending_.newperturb = 0;
        pending_time = 0;
      }
      viewer.Sync();
      if (!viewer.run)
      {
        pending_time = 0;
        mj_forward(&model, &data);
        continue;
      }

      const double speed = viewer.percentRealTime[viewer.real_time_index] / 100.0;
      pending_time = std::min(pending_time + elapsed * speed, kMaxCatchUpSeconds);
      bool stepped = false;
      while (pending_time >= model.opt.timestep)
      {
        if (!executor.Submit(control.GenerateCommands()))
        {
          viewer.run = 0;
          break;
        }
        executor.Step();
        pending_time -= model.opt.timestep;
        stepped = true;
      }
      if (stepped)
      {
        viewer.AddToHistory();
      }
    }
  }
}  // namespace

/**
 * @brief 加载单臂模型并启动带末端引导球的原生窗口。
 * @param argc 参数数量，含程序名共 2 项。
 * @param argv 程序名和单臂场景 XML 路径。
 * @return 正常关窗返回 0，参数错误或模型初始化失败返回 1。
 */
int main(int argc, char** argv)
{
  if (argc != 2)
  {
    std::fprintf(stderr, "Usage: %s <scene.xml>\n", argv[0]);
    return 1;
  }

  std::error_code ec;
  const auto model_path = std::filesystem::absolute(argv[1], ec).string();
  if (ec)
  {
    std::fprintf(stderr, "Cannot resolve model path: %s\n", ec.message().c_str());
    return 1;
  }
  std::array<char, 1024> load_error{};
  const std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_loadXML(model_path.c_str(), nullptr, load_error.data(), load_error.size()), mj_deleteModel);
  if (!model)
  {
    std::fprintf(stderr, "%s\n", load_error.data());
    return 1;
  }
  const std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
  if (!data)
  {
    std::fprintf(stderr, "Could not allocate MuJoCo simulation data.\n");
    return 1;
  }
  const int startup = mj_name2id(model.get(), mjOBJ_KEY, "startup");
  if (startup >= 0)
  {
    mj_resetDataKeyframe(model.get(), data.get(), startup);
  }
  const auto control = span_mujoco::EndEffectorControl::Create(*model, *data);
  if (!control)
  {
    PrintSceneHelp(argv[0], argv[1]);
    return 1;
  }
  mj_forward(model.get(), data.get());

  mjvCamera camera{};
  mjvOption options{};
  mjvPerturb perturbation{};
  auto viewer = std::make_unique<mujoco::Simulate>(
      std::make_unique<mujoco::GlfwAdapter>(), &camera, &options, &perturbation, true);
  const auto executor = span_mujoco::MitExecutor::Create(*model, *data, viewer->mtx);
  if (!executor)
  {
    std::fprintf(stderr, "Unsupported motor transmission or duplicate joint mapping.\n");
    return 1;
  }
  // Queue the initial model before entering the render loop.
  viewer->mnew_ = model.get();
  viewer->dnew_ = data.get();
  std::snprintf(viewer->filename, sizeof(viewer->filename), "%s", model_path.c_str());
  viewer->loadrequest = 2;

  std::thread physics([&]()
  {
    RunPhysics(*viewer, *model, *data, *control, *executor);
  });
  viewer->RenderLoop();
  physics.join();
  return 0;
}
