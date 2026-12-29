// 文件名: viewer_process.cpp
// 描述: 独立进程 MuJoCo 原生窗口（兼容 Linux/macOS 主线程要求），从 stdin 接收状态帧并渲染。
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <thread>
#include <vector>

#include <poll.h>
#include <unistd.h>
#include <sys/socket.h>

#include <mujoco/mujoco.h>

#include "glfw_adapter.h"
#include "simulate.h"

namespace {
  /** @brief 给父进程发送就绪或正常关闭通知。 @param code 协议字节。 @return 是否送达。 */
  bool NotifyParent(char code)
  {
#ifdef MSG_NOSIGNAL
    constexpr int kFlags = MSG_NOSIGNAL;
#else
    constexpr int kFlags = 0;  // macOS 从父进程继承 SO_NOSIGPIPE。
#endif
    ssize_t count;
    do { count = ::send(STDIN_FILENO, &code, 1, kFlags); } while (count < 0 && errno == EINTR);
    return count == 1;
  }

  bool ReadFrame(int fd, std::vector<mjtNum>& frame, const std::atomic<int>& exit_flag)
  {
    auto* dst = reinterpret_cast<std::uint8_t*>(frame.data());
    std::size_t remaining = frame.size() * sizeof(mjtNum);
    while (remaining > 0 && !exit_flag.load())
    {
      pollfd pfd{fd, POLLIN, 0};
      const int ready = ::poll(&pfd, 1, 50);
      if (ready == 0) continue;
      if (ready < 0)
      {
        if (errno == EINTR) continue;
        return false;
      }
      const ssize_t n = ::read(fd, dst, remaining);
      if (n > 0)
      {
        dst += static_cast<std::size_t>(n);
        remaining -= static_cast<std::size_t>(n);
        continue;
      }
      if (n < 0 && errno == EINTR) continue;
      return false;
    }
    return remaining == 0;
  }
}  // namespace

int main(int argc, char** argv)
{
  if (argc != 2)
  {
    std::fprintf(stderr, "Usage: %s <mjcf_path>\n", argv[0]);
    return 2;
  }

  std::array<char, 1024> err{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1], nullptr, err.data(), err.size()), mj_deleteModel);
  if (!model)
  {
    std::fprintf(stderr, "%s\n", err.data());
    return 1;
  }
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
  if (!data) return 1;
  if (const int key = mj_name2id(model.get(), mjOBJ_KEY, "startup"); key >= 0)
  {
    mj_resetDataKeyframe(model.get(), data.get(), key);
  }
  mj_forward(model.get(), data.get());

  mjvCamera camera{};
  mjvOption options{};
  mjvPerturb pert{};
  auto viewer = std::make_unique<mujoco::Simulate>(
      std::make_unique<mujoco::GlfwAdapter>(), &camera, &options, &pert, true);
  viewer->mnew_ = model.get();
  viewer->dnew_ = data.get();
  std::snprintf(viewer->filename, sizeof(viewer->filename), "%s", argv[1]);
  viewer->loadrequest = 2;

  bool input_failed = false;  // 由读取线程记录，主线程在 join 后检查。
  std::thread reader([&]()
  {
    // 首次加载由主线程的 RenderLoop 完成，此前父进程不会发送状态帧。
    while (!viewer->exitrequest.load())
    {
      {
        const mujoco::MutexLock lock(viewer->mtx);
        if (viewer->loadrequest == 0) break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (viewer->exitrequest.load() || !NotifyParent('R'))
    {
      viewer->exitrequest.store(1);
      return;
    }
    std::vector<mjtNum> frame(static_cast<std::size_t>(1 + model->nq));
    while (!viewer->exitrequest.load())
    {
      if (!ReadFrame(STDIN_FILENO, frame, viewer->exitrequest))
      {
        input_failed = !viewer->exitrequest.load();
        viewer->exitrequest.store(1);
        break;
      }
      const mujoco::MutexLock lock(viewer->mtx);
      viewer->droploadrequest.store(0);
      viewer->uiloadrequest.store(0);
      if (viewer->loadrequest || viewer->exitrequest.load()) continue;
      data->time = frame[0];
      mju_copy(data->qpos, frame.data() + 1, model->nq);
      mj_forward(model.get(), data.get());
      viewer->Sync();
    }
  });

  viewer->RenderLoop();
  viewer->exitrequest.store(1);
  reader.join();
  if (!input_failed) NotifyParent('C');
  return 0;
}
