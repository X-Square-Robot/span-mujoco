// 文件名: offscreen_renderer_test.cpp
// 描述: 在独立宿主的 EGL 上下文中验证实际取帧、同帧标定及析构后的宿主图形状态。
#include <algorithm>
#include <vector>
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <gtest/gtest.h>

#include "span_mujoco/sim_robot.h"

namespace span_mujoco {
  namespace {
    class HostEglTest : public ::testing::Test
    {
     protected:
      EGLDisplay display = EGL_NO_DISPLAY;
      EGLSurface surface = EGL_NO_SURFACE;
      EGLContext context = EGL_NO_CONTEXT;

      // 用宿主自己的 EGL 调用探测桌面或无头设备。只有宿主也建不出上下文时才跳过。
      void SetUp() override
      {
        auto query = reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(eglGetProcAddress("eglQueryDevicesEXT"));
        auto platform = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(eglGetProcAddress("eglGetPlatformDisplayEXT"));
        std::vector<EGLDisplay> candidates;
        EGLint count = 0;
        if (query && platform && query(0, nullptr, &count) && count > 0)
        {
          std::vector<EGLDeviceEXT> devices(static_cast<std::size_t>(count));
          if (query(count, devices.data(), &count))
          {
            for (EGLint i = 0; i < count; ++i)
            {
              candidates.push_back(platform(EGL_PLATFORM_DEVICE_EXT, devices[i], nullptr));
            }
          }
        }
        candidates.push_back(eglGetDisplay(EGL_DEFAULT_DISPLAY));
        const EGLint config_attrs[] = {EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT,
                                       EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_DEPTH_SIZE, 24, EGL_NONE};
        const EGLint surface_attrs[] = {EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE};
        for (auto candidate : candidates)
        {
          if (candidate == EGL_NO_DISPLAY || !eglInitialize(candidate, nullptr, nullptr))
          {
            continue;
          }
          display = candidate;
          EGLConfig config{};
          if (eglBindAPI(EGL_OPENGL_API) && eglChooseConfig(display, config_attrs, &config, 1, &count) && count)
          {
            surface = eglCreatePbufferSurface(display, config, surface_attrs);
            context = eglCreateContext(display, config, EGL_NO_CONTEXT, nullptr);
            if (surface != EGL_NO_SURFACE && context != EGL_NO_CONTEXT && BindHost())
            {
              return;
            }
          }
          DestroyHost();
        }
        GTEST_SKIP() << "Host could not create an EGL OpenGL context on any display";
      }

      bool BindHost() const { return eglMakeCurrent(display, surface, surface, context) == EGL_TRUE; }

      void DestroyHost()
      {
        if (display == EGL_NO_DISPLAY)
        {
          return;
        }
        eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (context != EGL_NO_CONTEXT) { eglDestroyContext(display, context); }
        if (surface != EGL_NO_SURFACE) { eglDestroySurface(display, surface); }
        eglTerminate(display);  // 这个测试进程由宿主负责终止连接。
        display = EGL_NO_DISPLAY;
        surface = EGL_NO_SURFACE;
        context = EGL_NO_CONTEXT;
      }

      void TearDown() override { DestroyHost(); }
    };

    TEST_F(HostEglTest, CalibratedCameraPreservesHostContext)
    {
      std::string error;
      auto robot = SimRobot::Create({true, false, SPAN_DUAL_MODEL_PATH}, error);
      ASSERT_NE(robot, nullptr) << error;
      SimRobot::CameraImage image;
      ASSERT_TRUE(robot->RenderCamera("head_cam", 320, 240, image, error)) << error;
      EXPECT_EQ(image.width, 320);
      EXPECT_EQ(image.height, 240);
      EXPECT_EQ(image.rgb.size(), 320u * 240u * 3u);
      EXPECT_TRUE(std::any_of(image.rgb.begin(), image.rgb.end(), [](auto pixel) { return pixel != 0; }));
      EXPECT_GT(image.k[0], 0);
      constexpr double kHeadCameraHeight = 0.521643;
      EXPECT_NEAR(image.world_from_camera[11], kHeadCameraHeight, 1e-5);
      EXPECT_DOUBLE_EQ(image.sim_time, robot->ReadState().time);
      ASSERT_TRUE(robot->RenderCamera("left/wrist_cam", 160, 120, image, error)) << error;
      EXPECT_EQ(image.width, 160);
      EXPECT_EQ(image.height, 120);
      EXPECT_EQ(eglGetCurrentContext(), context);
      robot.reset();
      EXPECT_EQ(eglGetCurrentContext(), context);
      ASSERT_TRUE(BindHost()) << "Host context lost after simulation teardown, EGL error " << eglGetError();
    }
  }  // namespace
}  // namespace span_mujoco
