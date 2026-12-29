// 文件名: offscreen_renderer.cpp
// 描述: 使用平台 OpenGL 上下文渲染 MuJoCo 离屏相机，支持多线程调用。
#include "offscreen_renderer.h"

#include <algorithm>
#include <cstring>
#include <mutex>
#include <vector>

#if defined(SPAN_HAS_CGL)
#include <OpenGL/OpenGL.h>
#elif defined(SPAN_HAS_EGL)
#include <EGL/egl.h>
#include <EGL/eglext.h>
#endif

namespace span_mujoco {
#if defined(SPAN_HAS_CGL)
  namespace {
    struct RestoreCurrent
    {
      CGLContextObj context = CGLGetCurrentContext();

      ~RestoreCurrent()
      {
        CGLSetCurrentContext(context);
      }
    };
  }  // namespace
#elif defined(SPAN_HAS_EGL)
  namespace {
    // SDK 可从已有图形界面的线程调用。离开时还原调用方的 API、上下文和读写表面。
    struct RestoreCurrent
    {
      EGLenum api = eglQueryAPI();
      EGLDisplay display = eglGetCurrentDisplay();
      EGLContext context = eglGetCurrentContext();
      EGLSurface draw = eglGetCurrentSurface(EGL_DRAW);
      EGLSurface read = eglGetCurrentSurface(EGL_READ);

      ~RestoreCurrent()
      {
        EGLDisplay current = eglGetCurrentDisplay();
        if (current != EGL_NO_DISPLAY)
        {
          eglMakeCurrent(current, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        }
        eglBindAPI(api);
        if (context != EGL_NO_CONTEXT)
        {
          eglMakeCurrent(display, draw, read, context);
        }
      }
    };
  }  // namespace
#endif
  struct OffscreenRenderer::Impl
  {
    std::mutex mutex;
#if defined(SPAN_HAS_CGL) || defined(SPAN_HAS_EGL)
    bool scene_ready = false;
    mjvScene scene{};
    mjvOption opt{};
    mjrContext con{};
    std::vector<unsigned char> scratch_rgb;
#endif

#if defined(SPAN_HAS_CGL)
    CGLContextObj context = nullptr;

    bool MakeCurrent(std::string& error)
    {
      if (!context)
      {
        constexpr auto kColorBits = static_cast<CGLPixelFormatAttribute>(24);
        constexpr auto kDepthBits = static_cast<CGLPixelFormatAttribute>(24);
        const CGLPixelFormatAttribute attributes[] = {
            kCGLPFAOpenGLProfile,
            static_cast<CGLPixelFormatAttribute>(kCGLOGLPVersion_Legacy),
            kCGLPFAColorSize, kColorBits,
            kCGLPFADepthSize, kDepthBits,
            kCGLPFAAccelerated,
            kCGLPFAAllowOfflineRenderers,
            static_cast<CGLPixelFormatAttribute>(0),
        };
        CGLPixelFormatObj format = nullptr;
        GLint count = 0;
        CGLError result = CGLChoosePixelFormat(attributes, &format, &count);
        if (result == kCGLNoError && format)
        {
          result = CGLCreateContext(format, nullptr, &context);
          CGLReleasePixelFormat(format);
        }
        if (!context)
        {
          error = std::string("Cannot create a macOS OpenGL context: ") + CGLErrorString(result);
          return false;
        }
      }
      const CGLError result = CGLSetCurrentContext(context);
      if (result == kCGLNoError)
      {
        return true;
      }
      error = std::string("Cannot bind the macOS OpenGL context: ") + CGLErrorString(result);
      return false;
    }

    ~Impl()
    {
      if (!context)
      {
        return;
      }
      {
        RestoreCurrent restore;
        if (scene_ready && CGLSetCurrentContext(context) == kCGLNoError)
        {
          mjr_freeContext(&con);
          mjv_freeScene(&scene);
        }
      }
      CGLReleaseContext(context);
    }
#elif defined(SPAN_HAS_EGL)
    EGLDisplay display = EGL_NO_DISPLAY;
    EGLSurface surface = EGL_NO_SURFACE;
    EGLContext context = EGL_NO_CONTEXT;
    bool context_ready = false;

    bool EnsureEgl(std::string& error)
    {
      if (context_ready) return true;

      // 优先通过 EGL_EXT_platform_device 选择离屏设备（兼容无 X11/Wayland 的容器与服务器）。
      auto query_devices = reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(
          eglGetProcAddress("eglQueryDevicesEXT"));
      auto get_platform_display = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
          eglGetProcAddress("eglGetPlatformDisplayEXT"));

      std::vector<EGLDisplay> candidates;
      if (query_devices && get_platform_display)
      {
        EGLint num_devices = 0;
        if (query_devices(0, nullptr, &num_devices) && num_devices > 0)
        {
          std::vector<EGLDeviceEXT> devices(static_cast<std::size_t>(num_devices));
          if (query_devices(num_devices, devices.data(), &num_devices))
          {
            for (EGLint i = 0; i < num_devices; ++i)
            {
              EGLDisplay d = get_platform_display(EGL_PLATFORM_DEVICE_EXT, devices[static_cast<std::size_t>(i)], nullptr);
              if (d != EGL_NO_DISPLAY) candidates.push_back(d);
            }
          }
        }
      }
      if (EGLDisplay def = eglGetDisplay(EGL_DEFAULT_DISPLAY); def != EGL_NO_DISPLAY)
      {
        candidates.push_back(def);
      }

      const EGLint cfg_attribs[] = {
          EGL_SURFACE_TYPE, EGL_PBUFFER_BIT,
          EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT,
          EGL_RED_SIZE, 8,
          EGL_GREEN_SIZE, 8,
          EGL_BLUE_SIZE, 8,
          EGL_DEPTH_SIZE, 24,
          EGL_NONE,
      };
      const EGLint pbuf_attribs[] = {
          EGL_WIDTH, 1,
          EGL_HEIGHT, 1,
          EGL_NONE,
      };

      for (EGLDisplay d : candidates)
      {
        // EGLDisplay 在进程中共享。eglInitialize 可重复调用，不能从局部实例
        // 推断最后一个使用者；连接的终止交给宿主或进程退出。
        if (!eglInitialize(d, nullptr, nullptr))
        {
          continue;
        }
        EGLConfig cfg{};
        EGLint num_cfg = 0;
        if (!eglChooseConfig(d, cfg_attribs, &cfg, 1, &num_cfg) || num_cfg < 1)
        {
          continue;
        }
        EGLSurface surf = eglCreatePbufferSurface(d, cfg, pbuf_attribs);
        if (surf == EGL_NO_SURFACE)
        {
          continue;
        }
        EGLContext ctx = eglCreateContext(d, cfg, EGL_NO_CONTEXT, nullptr);
        if (ctx == EGL_NO_CONTEXT)
        {
          eglDestroySurface(d, surf);
          continue;
        }
        display = d;
        surface = surf;
        context = ctx;
        context_ready = true;
        return true;
      }

      error = "Failed to initialize EGL OpenGL context for offscreen camera rendering.";
      return false;
    }

    bool MakeCurrent(std::string& error)
    {
      if (!eglBindAPI(EGL_OPENGL_API))
      {
        error = "Cannot bind EGL OpenGL API.";
        return false;
      }
      if (!EnsureEgl(error))
      {
        return false;
      }
      if (eglMakeCurrent(display, surface, surface, context))
      {
        return true;
      }
      error = "eglMakeCurrent failed for offscreen rendering.";
      return false;
    }

    ~Impl()
    {
      if (!context_ready) return;
      RestoreCurrent restore;
      if (eglBindAPI(EGL_OPENGL_API) && eglMakeCurrent(display, surface, surface, context))
      {
        if (scene_ready)
        {
          mjr_freeContext(&con);
          mjv_freeScene(&scene);
          scene_ready = false;
        }
        eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
      }
      eglDestroyContext(display, context);
      eglDestroySurface(display, surface);
    }
#endif
  };

  OffscreenRenderer::OffscreenRenderer() : impl_(std::make_unique<Impl>()) {}
  OffscreenRenderer::~OffscreenRenderer() = default;

  bool OffscreenRenderer::Render(const mjModel* model, mjData* data, const std::string& camera_name,
                                 int width, int height, SimRobot::CameraImage& out, std::string& error)
  {
    error.clear();
    out = {};
    if (!model || !data || camera_name.empty())
    {
      error = "Invalid simulation model, data, or camera name.";
      return false;
    }
    const int cam_id = mj_name2id(model, mjOBJ_CAMERA, camera_name.c_str());
    if (cam_id < 0)
    {
      error = "Simulation camera not found: " + camera_name;
      return false;
    }

#if !defined(SPAN_HAS_CGL) && !defined(SPAN_HAS_EGL)
    (void)width;
    (void)height;
    error = "Offscreen camera rendering requires EGL support at build time.";
    return false;
#else
    const std::lock_guard<std::mutex> lock(impl_->mutex);
    RestoreCurrent restore;
    if (!impl_->MakeCurrent(error))
    {
      return false;
    }

    if (!impl_->scene_ready)
    {
      mjv_defaultScene(&impl_->scene);
      mjv_defaultOption(&impl_->opt);
      mjr_defaultContext(&impl_->con);
      mjv_makeScene(model, &impl_->scene, 2000);
      mjr_makeContext(model, &impl_->con, mjFONTSCALE_150);
      mjr_setBuffer(mjFB_OFFSCREEN, &impl_->con);
      impl_->scene_ready = true;
    }

    const int max_w = std::max(1, model->vis.global.offwidth);
    const int max_h = std::max(1, model->vis.global.offheight);
    int req_w = width > 0 ? width : model->cam_resolution[2 * cam_id];
    int req_h = height > 0 ? height : model->cam_resolution[2 * cam_id + 1];
    if (req_w <= 0) req_w = 640;
    if (req_h <= 0) req_h = 480;
    const int w = std::min(req_w, max_w);
    const int h = std::min(req_h, max_h);

    mj_forward(model, data);
    mjvCamera cam{};
    mjv_defaultCamera(&cam);
    cam.type = mjCAMERA_FIXED;
    cam.fixedcamid = cam_id;
    mjv_updateScene(model, data, &impl_->opt, nullptr, &cam, mjCAT_ALL, &impl_->scene);

    const mjrRect viewport{0, 0, w, h};
    mjr_setBuffer(mjFB_OFFSCREEN, &impl_->con);
    mjr_render(viewport, &impl_->scene, &impl_->con);

    const std::size_t row_bytes = static_cast<std::size_t>(w) * 3U;
    const std::size_t total_bytes = row_bytes * static_cast<std::size_t>(h);
    impl_->scratch_rgb.resize(total_bytes);
    mjr_readPixels(impl_->scratch_rgb.data(), nullptr, viewport, &impl_->con);

    // OpenGL 帧缓冲自底向上，翻转为常规自顶向下 RGB24。
    // 与 mjr_render 的单目投影共用同一个视锥，含裁剪后的分辨率和非居中主点。
    const auto view = mjv_averageCamera(&impl_->scene.camera[0], &impl_->scene.camera[1]);
    if (!view.orthographic)
    {
      const double height_near = view.frustum_top - view.frustum_bottom;
      const double width_near = view.frustum_width ? 2.0 * view.frustum_width : height_near * w / h;
      const double fx = w * view.frustum_near / width_near;
      const double fy = h * view.frustum_near / height_near;
      const double cx = (w - 1) * 0.5 - w * view.frustum_center / width_near;
      const double cy = h * view.frustum_top / height_near - 0.5;
      out.k = {fx, 0, cx, 0, fy, cy, 0, 0, 1};
    }
    // MuJoCo 的相机轴为右、上、后，转换为 OpenCV 的右、下、前。
    for (int i = 0; i < 3; ++i)
    {
      const auto* row = data->cam_xmat + 9 * cam_id + 3 * i;
      out.world_from_camera[4 * i] = row[0];
      out.world_from_camera[4 * i + 1] = -row[1];
      out.world_from_camera[4 * i + 2] = -row[2];
      out.world_from_camera[4 * i + 3] = data->cam_xpos[3 * cam_id + i];
    }
    out.world_from_camera[15] = 1;
    out.sim_time = data->time;
    out.width = w;
    out.height = h;
    out.rgb.resize(total_bytes);
    for (int y = 0; y < h; ++y)
    {
      const std::size_t src_row = static_cast<std::size_t>(h - 1 - y) * row_bytes;
      const std::size_t dst_row = static_cast<std::size_t>(y) * row_bytes;
      std::memcpy(out.rgb.data() + dst_row, impl_->scratch_rgb.data() + src_row, row_bytes);
    }
    return true;
#endif
  }
}  // namespace span_mujoco
