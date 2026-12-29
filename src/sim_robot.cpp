// 文件名: sim_robot.cpp
// 日期: 2026-11-17
// 描述: 管理仿真执行线程，原生窗口仅显示独立状态副本。
#include "span_mujoco/sim_robot.h"
#include "offscreen_renderer.h"

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <thread>
#include <vector>
#ifdef SPAN_NATIVE_VIEWER
#include <fcntl.h>
#include <poll.h>
#include <dlfcn.h>
#include <signal.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#ifdef __APPLE__
#include <crt_externs.h>
#else
extern "C" char** environ;
#endif
#include "glfw_adapter.h"
#include "simulate.h"
#endif

namespace span_mujoco {
#ifdef SPAN_NATIVE_VIEWER
  namespace {
    std::string ResolveViewerBin(const std::string& explicit_path)
    {
      if (!explicit_path.empty()) return ::access(explicit_path.c_str(), X_OK) == 0 ? explicit_path : "";
      if (const char* env = std::getenv("SPAN_SIM_VIEWER_BIN"); env && ::access(env, X_OK) == 0) return env;
      // 静态仿真库可被示例或 SDK 加载，按实际载入位置寻找同目录窗口。
      Dl_info info{};
      static const int anchor = 0;
      if (::dladdr(&anchor, &info) && info.dli_fname)
      {
        const auto dir = std::filesystem::path(info.dli_fname).parent_path();
        for (const auto& path : {dir / "span_mujoco_viewer_process",
                                 dir / "span_mujoco/span_mujoco_viewer_process"})
        {
          if (::access(path.c_str(), X_OK) == 0) return path.string();
        }
      }
      return {};
    }

    bool SendAll(int fd, const void* data, std::size_t size)
    {
      const auto* p = static_cast<const std::uint8_t*>(data);
#ifdef MSG_NOSIGNAL
      constexpr int kFlags = MSG_NOSIGNAL;
#else
      constexpr int kFlags = 0;
#endif
      while (size > 0)
      {
        const ssize_t n = ::send(fd, p, size, kFlags);
        if (n > 0) { p += n; size -= static_cast<std::size_t>(n); continue; }
        if (n < 0 && errno == EINTR) continue;
        return false;
      }
      return true;
    }
  }  // namespace
#endif

  struct SimRobot::Impl
  {
    using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
    using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
    Model model{nullptr, mj_deleteModel};  // 物理模型。
    Data data{nullptr, mj_deleteData};  // 物理状态。
    std::recursive_mutex mutex;  // 执行器共享锁。
    std::unique_ptr<MitExecutor> executor;  // 命令与反馈实现。
    std::atomic<bool> viewer_failed{false};  // 只记录当前运行期间的异常断连。
    std::atomic<bool> running{false};  // 物理线程停止信号。
    std::thread physics;  // 唯一物理时间推进线程。
    std::mutex render_mutex;  // 保护离屏渲染状态副本。
    Data render_data{nullptr, mj_deleteData};  // 离屏渲染独立状态副本。
    OffscreenRenderer offscreen_renderer;  // 无头 EGL 相机渲染器。
#ifdef SPAN_NATIVE_VIEWER
    bool auto_viewer = false;  // 是否以独立子进程自动显示窗口。
    std::string model_path;  // 窗口加载的 MJCF 绝对路径。
    std::string viewer_bin;  // 子进程窗口路径。
    int viewer_fd = -1;  // 父进程写往子进程的 Unix 域套接字。
    pid_t viewer_pid = -1;  // 子进程 PID。
    std::thread viewer_sync;  // 60 Hz 状态推流线程。

    Model display_model{nullptr, mj_deleteModel};  // 窗口独立模型，UI 不修改物理模型。
    Data display_data{nullptr, mj_deleteData};  // 窗口状态副本。
    mjvCamera camera{};  // 查看器持有引用，必须覆盖其整个生命周期。
    mjvOption options{};  // 原生显示设置。
    mjvPerturb perturbation{};  // 原生鼠标交互状态，仅用于显示副本。
    std::unique_ptr<mujoco::Simulate> viewer;  // 原生 passive 查看器。

    /** @brief 复制实际状态给原生窗口；渲染与面板操作不回写物理状态。 */
    struct Guide
    {
      int site = -1;
      int mocap = -1;
      int base = -1;
      GuidePose world_goal;  // 引导球相对世界的输入，独立于物理反馈副本。
      GuidePose site_to_wrist;  // 模型中工具点到 link6 的固定变换。
    };

    /** @brief 在主线程按当前物理状态初始化进程内窗口，调用时物理线程已停止。 */
    void OpenLocalWindow()
    {
      mj_copyData(display_data.get(), display_model.get(), data.get());
      mjv_defaultCamera(&camera);
      mjv_defaultOption(&options);
      mjv_defaultPerturb(&perturbation);
      viewer = std::make_unique<mujoco::Simulate>(
          std::make_unique<mujoco::GlfwAdapter>(), &camera, &options, &perturbation, true);
      viewer->mnew_ = display_model.get();
      viewer->dnew_ = display_data.get();
      std::snprintf(viewer->filename, sizeof(viewer->filename), "%s", model_path.c_str());
      viewer->loadrequest = 2;
    }

    bool SyncDisplay(Guide* guide, GuidePose& goal)
    {
      if (!viewer) return false;
      const mujoco::MutexLock view_lock(viewer->mtx);
      if (viewer->loadrequest || viewer->exitrequest.load()) return false;
      {
        const std::lock_guard<std::recursive_mutex> data_lock(mutex);
        mj_copyData(display_data.get(), display_model.get(), data.get());
      }
      if (guide)
      {
        if (viewer->pending_.reset)
        {
          viewer->pending_.reset = false;
          viewer->pert.active = 0;
          viewer->pending_.newperturb = 0;
          mju_copy3(guide->world_goal.position.data(), display_data->site_xpos + 3 * guide->site);
          mju_mat2Quat(guide->world_goal.quaternion.data(), display_data->site_xmat + 9 * guide->site);
        }
        mju_copy3(display_data->mocap_pos + 3 * guide->mocap, guide->world_goal.position.data());
        mju_copy4(display_data->mocap_quat + 4 * guide->mocap, guide->world_goal.quaternion.data());
        mj_kinematics(display_model.get(), display_data.get());
      }
      viewer->Sync();
      if (guide)
      {
        auto& ball = guide->world_goal;
        mju_copy3(ball.position.data(), display_data->mocap_pos + 3 * guide->mocap);
        mju_copy4(ball.quaternion.data(), display_data->mocap_quat + 4 * guide->mocap);
        // SDK 控制法兰；转动夹爪尖端时必须同时补偿工具点偏移。
        GuidePose wrist, inverse_base;
        mju_mulPose(wrist.position.data(), wrist.quaternion.data(), ball.position.data(), ball.quaternion.data(),
                    guide->site_to_wrist.position.data(), guide->site_to_wrist.quaternion.data());
        mju_negPose(inverse_base.position.data(), inverse_base.quaternion.data(),
                    display_data->xpos + 3 * guide->base, display_data->xquat + 4 * guide->base);
        mju_mulPose(goal.position.data(), goal.quaternion.data(), inverse_base.position.data(),
                    inverse_base.quaternion.data(), wrist.position.data(), wrist.quaternion.data());
      }
      return true;
    }

    bool StartAutoViewer()
    {
      int fds[2] = {-1, -1};
      if (::socketpair(AF_UNIX, SOCK_STREAM, 0, fds) != 0) return false;
      ::fcntl(fds[0], F_SETFD, FD_CLOEXEC);
#ifdef __APPLE__
      const int one = 1;
      ::setsockopt(fds[0], SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
      ::setsockopt(fds[1], SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
      char** envp = *_NSGetEnviron();
#else
      char** envp = ::environ;
#endif
      posix_spawn_file_actions_t actions;
      posix_spawn_file_actions_init(&actions);
      posix_spawn_file_actions_adddup2(&actions, fds[1], STDIN_FILENO);
      if (fds[1] != STDIN_FILENO) posix_spawn_file_actions_addclose(&actions, fds[1]);

      std::string arg0 = viewer_bin;
      std::string arg1 = model_path;
      char* const argv[] = {arg0.data(), arg1.data(), nullptr};
      pid_t pid = -1;
      const int rc = ::posix_spawn(&pid, viewer_bin.c_str(), &actions, nullptr, argv, envp);
      posix_spawn_file_actions_destroy(&actions);
      ::close(fds[1]);
      if (rc != 0) { ::close(fds[0]); return false; }

      viewer_fd = fds[0];
      viewer_pid = pid;
      // socketpair 双向通信：子进程完成模型和图形初始化后才回传就绪字节。
      pollfd ready{viewer_fd, POLLIN, 0};
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
      int result;
      do
      {
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now()).count();
        if (remaining <= 0) { result = 0; break; }
        result = ::poll(&ready, 1, static_cast<int>(remaining));
      } while (result < 0 && errno == EINTR);
      char ack = 0;
      if (result <= 0 || ::recv(viewer_fd, &ack, 1, 0) != 1 || ack != 'R')
      {
        std::fprintf(stderr, "MuJoCo viewer failed to initialize (model, display or readiness timeout).\n");
        StopAutoViewer();
        return false;
      }
      viewer_sync = std::thread([this, fd = fds[0]]()
      {
        std::vector<mjtNum> frame(static_cast<std::size_t>(1 + model->nq));
        while (running.load())
        {
          const auto next = std::chrono::steady_clock::now() + std::chrono::microseconds(16667);
          {
            const std::lock_guard<std::recursive_mutex> lock(mutex);
            frame[0] = data->time;
            mju_copy(frame.data() + 1, data->qpos, model->nq);
          }
          if (!SendAll(fd, frame.data(), frame.size() * sizeof(mjtNum)))
          {
            // 子进程正常关窗时先回传 C。主动 Stop 导致的写端关闭不计为故障。
            if (running.load())
            {
              char reason = 0;
              ssize_t count;
              do { count = ::recv(fd, &reason, 1, MSG_DONTWAIT); } while (count < 0 && errno == EINTR);
              viewer_failed = count != 1 || reason != 'C';
              if (viewer_failed) std::fprintf(stderr, "MuJoCo viewer disconnected unexpectedly.\n");
            }
            running = false;
            break;
          }
          std::this_thread::sleep_until(next);
        }
      });
      return true;
    }

    void StopAutoViewer()
    {
      if (viewer_fd >= 0) ::shutdown(viewer_fd, SHUT_WR);
      if (viewer_sync.joinable()) viewer_sync.join();
      if (viewer_fd >= 0) { ::close(viewer_fd); viewer_fd = -1; }
      if (viewer_pid > 0)
      {
        int status = 0;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
        while (::waitpid(viewer_pid, &status, WNOHANG) == 0 && std::chrono::steady_clock::now() < deadline)
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        if (::waitpid(viewer_pid, &status, WNOHANG) == 0)
        {
          ::kill(viewer_pid, SIGTERM);
          ::waitpid(viewer_pid, &status, 0);
        }
        viewer_pid = -1;
      }
    }
#endif
  };

  SimRobot::SimRobot(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}

  std::unique_ptr<SimRobot> SimRobot::Create(const SimulationConfig& config, std::string& error)
  {
    error.clear();
    if (!config.sim)
    {
      error = "Only sim=true is implemented here; real hardware belongs to the SDK.";
      return nullptr;
    }
#ifndef SPAN_NATIVE_VIEWER
    if (config.viewer || config.auto_viewer)
    {
      error = "Build with SPAN_BUILD_VIEWER=ON, or set viewer=false.";
      return nullptr;
    }
#endif
    auto impl = std::make_unique<Impl>();
    constexpr std::size_t kErrorSize = 1024;
    std::array<char, kErrorSize> message{};
    // 给 MuJoCo 顶层文件的绝对路径，使嵌套组件按各自的 XML 目录解析。
    std::error_code ec;
    const auto path = std::filesystem::absolute(config.model_path, ec).string();
    if (ec)
    {
      error = "Cannot resolve model path: " + ec.message();
      return nullptr;
    }
    impl->model.reset(mj_loadXML(path.c_str(), nullptr, message.data(), message.size()));
    if (!impl->model)
    {
      error = message.data();
      return nullptr;
    }
    impl->data.reset(mj_makeData(impl->model.get()));
    if (!impl->data)
    {
      error = "Cannot allocate simulation data.";
      return nullptr;
    }
    const int startup = mj_name2id(impl->model.get(), mjOBJ_KEY, "startup");
    mj_resetDataKeyframe(impl->model.get(), impl->data.get(), startup);
    impl->executor = MitExecutor::Create(*impl->model, *impl->data, impl->mutex);
    if (!impl->executor)
    {
      error = "Unsupported MIT actuator mapping or integrator.";
      return nullptr;
    }
#ifdef SPAN_NATIVE_VIEWER
    impl->model_path = path;
    if (config.auto_viewer)
    {
      impl->viewer_bin = ResolveViewerBin(config.viewer_executable);
      if (impl->viewer_bin.empty())
      {
        error = "Cannot locate span_mujoco_viewer_process.";
        return nullptr;
      }
      impl->auto_viewer = true;
    }
    else if (config.viewer)
    {
      impl->display_model.reset(mj_copyModel(nullptr, impl->model.get()));
      if (!impl->display_model)
      {
        error = "Cannot copy display model.";
        return nullptr;
      }
      impl->display_data.reset(mj_makeData(impl->display_model.get()));
      if (!impl->display_data)
      {
        error = "Cannot allocate display data.";
        return nullptr;
      }
      impl->OpenLocalWindow();
    }
#endif
    return std::unique_ptr<SimRobot>(new SimRobot(std::move(impl)));
  }

  SimRobot::~SimRobot()
  {
    Stop();
  }

  void SimRobot::Start()
  {
    if (impl_->running.load()) return;
    Stop();
#ifdef SPAN_NATIVE_VIEWER
    // 上一次关窗后保留物理状态；下次启动只重建显示窗口。
    if (impl_->display_model && !impl_->viewer) impl_->OpenLocalWindow();
#endif
    impl_->viewer_failed = false;
    impl_->running = true;
#ifdef SPAN_NATIVE_VIEWER
    if (impl_->auto_viewer && !impl_->StartAutoViewer())
    {
      impl_->running = false;
      return;
    }
#endif
    impl_->physics = std::thread([this]()
    {
      using Clock = std::chrono::steady_clock;
      const auto period = std::chrono::duration_cast<Clock::duration>(
          std::chrono::duration<double>(impl_->model->opt.timestep));
      auto next = Clock::now();
      constexpr auto kMaximumLag = std::chrono::milliseconds(100);
      while (impl_->running.load())
      {
#ifdef SPAN_NATIVE_VIEWER
        if (impl_->viewer && impl_->viewer->exitrequest.load())
        {
          impl_->running = false;
          break;
        }
#endif
        impl_->executor->Step();
        next += period;
        // Recover from a long scheduler stall without an unbounded catch-up burst.
        if (Clock::now() - next > kMaximumLag)
        {
          next = Clock::now();
        }
        std::this_thread::sleep_until(next);
      }
    });
  }

  void SimRobot::Stop()
  {
    impl_->running = false;
#ifdef SPAN_NATIVE_VIEWER
    impl_->StopAutoViewer();
#endif
    if (impl_->physics.joinable())
    {
      impl_->physics.join();
    }
  }

  void SimRobot::ShowWindow()
  {
    ShowPoseWindow({});
  }

  bool SimRobot::ShowPoseWindow(const PoseCallback& callback)
  {
#ifdef SPAN_NATIVE_VIEWER
    if (impl_->viewer)
    {
      Impl::Guide guide;
      if (callback)
      {
        const std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
        const auto* model = impl_->model.get();
        guide.site = mj_name2id(model, mjOBJ_SITE, "end_effector");
        if (guide.site < 0) guide.site = mj_name2id(model, mjOBJ_SITE, "left_end_effector");
        const int marker = mj_name2id(model, mjOBJ_BODY, "end_effector_target");
        const int wrist = mj_name2id(model, mjOBJ_BODY, "left_arm_link6");
        guide.base = mj_name2id(model, mjOBJ_BODY, "left_arm_base_link");
        if (guide.site < 0 || marker < 0 || wrist < 0 || guide.base < 0 ||
            model->site_bodyid[guide.site] != wrist || model->body_mocapid[marker] < 0)
        {
          return false;
        }
        guide.mocap = model->body_mocapid[marker];
        mju_copy3(guide.world_goal.position.data(), impl_->data->site_xpos + 3 * guide.site);
        mju_mat2Quat(guide.world_goal.quaternion.data(), impl_->data->site_xmat + 9 * guide.site);
        mju_negPose(guide.site_to_wrist.position.data(), guide.site_to_wrist.quaternion.data(),
                    model->site_pos + 3 * guide.site, model->site_quat + 4 * guide.site);
      }
      // Display synchronization may wait for the viewer, independently of physics.
      std::atomic<bool> display_done{false};
      std::thread display([&]()
      {
        constexpr auto kDisplayPeriod = std::chrono::microseconds(16667);
        while (!display_done.load() && !impl_->viewer->exitrequest.load())
        {
          const auto next = std::chrono::steady_clock::now() + kDisplayPeriod;
          GuidePose goal;
          if (impl_->SyncDisplay(callback ? &guide : nullptr, goal) && callback && !callback(goal))
          {
            impl_->viewer->exitrequest.store(1);
            break;
          }
          std::this_thread::sleep_until(next);
        }
      });
      impl_->viewer->RenderLoop();
      display_done = true;
      display.join();
      Stop();
      impl_->viewer.reset();
      return true;
    }
#else
    (void)callback;
#endif
    return false;
  }

  bool SimRobot::IsRunning() const
  {
    return impl_->running.load();
  }

  bool SimRobot::ViewerFailed() const
  {
    return impl_->viewer_failed.load();
  }

  bool SimRobot::Submit(const std::vector<MitCommand>& commands)
  {
    return impl_->executor->Submit(commands);
  }

  bool SimRobot::SubmitGroup(const std::vector<MitCommand>& commands)
  {
    return impl_->executor->SubmitGroup(commands);
  }

  SimulationState SimRobot::ReadState()
  {
    return impl_->executor->ReadState();
  }

  bool SimRobot::RenderCamera(const std::string& camera_name, int width, int height,
                              CameraImage& out, std::string& error)
  {
    const std::lock_guard<std::mutex> render_lock(impl_->render_mutex);
    if (!impl_->render_data)
    {
      impl_->render_data.reset(mj_makeData(impl_->model.get()));
      if (!impl_->render_data)
      {
        error = "Cannot allocate offscreen render data.";
        return false;
      }
    }
    {
      const std::lock_guard<std::recursive_mutex> sim_lock(impl_->mutex);
      mj_copyData(impl_->render_data.get(), impl_->model.get(), impl_->data.get());
    }
    return impl_->offscreen_renderer.Render(
        impl_->model.get(), impl_->render_data.get(), camera_name, width, height, out, error);
  }

  std::vector<std::string> SimRobot::CameraNames() const
  {
    std::vector<std::string> names;
    const auto* model = impl_->model.get();
    names.reserve(static_cast<std::size_t>(model->ncam));
    for (int i = 0; i < model->ncam; ++i)
    {
      const char* name = mj_id2name(model, mjOBJ_CAMERA, i);
      if (name && name[0]) names.emplace_back(name);
    }
    return names;
  }
}  // namespace span_mujoco
