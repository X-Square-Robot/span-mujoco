cmake_minimum_required(VERSION 3.22)
project(span_mujoco LANGUAGES CXX)

# 版本探测先于目标创建，MuJoCo 头文件中的 std::byte 也需要 C++17。
# 只在当前目录提高最低标准，保留上层工程显式选择的更新标准。
if(NOT CMAKE_CXX_STANDARD OR CMAKE_CXX_STANDARD MATCHES "^(98|11|14)$")
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(MUJOCO_ROOT "" CACHE PATH "Path to an extracted MuJoCo release")
if(MUJOCO_ROOT)
  # 切换发布包时重新解析两个路径，避免旧缓存或 SDK 安装前缀中的库抢先命中。
  find_path(_release_include mujoco/mujoco.h PATHS "${MUJOCO_ROOT}/include"
            NO_DEFAULT_PATH NO_CACHE)
  find_library(_release_library NAMES mujoco PATHS "${MUJOCO_ROOT}/lib" "${MUJOCO_ROOT}/lib64"
               NO_DEFAULT_PATH NO_CACHE)
  if(NOT _release_include OR NOT _release_library)
    message(FATAL_ERROR "Incomplete MUJOCO_ROOT: ${MUJOCO_ROOT}. Expected include/mujoco/mujoco.h "
            "and the MuJoCo library in lib/ or lib64/.")
  endif()
  # SDK 的安装规则也从缓存读取实际链接的库路径。
  set(MUJOCO_INCLUDE_DIR "${_release_include}" CACHE PATH "MuJoCo headers" FORCE)
  set(MUJOCO_LIBRARY "${_release_library}" CACHE FILEPATH "MuJoCo library" FORCE)
else()
  find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h REQUIRED)
  find_library(MUJOCO_LIBRARY NAMES mujoco REQUIRED)
endif()

add_library(mujoco::mujoco SHARED IMPORTED)
set_target_properties(mujoco::mujoco PROPERTIES
  IMPORTED_LOCATION "${MUJOCO_LIBRARY}"
  INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_INCLUDE_DIR}"
)

# 原生构建时核对实际加载的库，覆盖分别指定头文件和动态库的安装方式。
if(NOT CMAKE_CROSSCOMPILING)
  include(CheckCXXSourceRuns)
  include(CMakePushCheckState)
  cmake_push_check_state(RESET)
  set(CMAKE_REQUIRED_LIBRARIES mujoco::mujoco)
  unset(SPAN_MUJOCO_VERSION_MATCH CACHE)
  check_cxx_source_runs([=[
    #include <mujoco/mujoco.h>
    int main() { return mj_version() == mjVERSION_HEADER ? 0 : 1; }
  ]=] SPAN_MUJOCO_VERSION_MATCH)
  cmake_pop_check_state()
  if(NOT SPAN_MUJOCO_VERSION_MATCH)
    message(FATAL_ERROR "Cannot verify matching MuJoCo headers and library: "
            "${MUJOCO_INCLUDE_DIR}, ${MUJOCO_LIBRARY}. Check the version and runtime library path.")
  endif()
endif()

set(SPAN_SINGLE_SCENE "${CMAKE_CURRENT_SOURCE_DIR}/models/scenes/span_v2.xml")
set(SPAN_DUAL_SCENE "${CMAKE_CURRENT_SOURCE_DIR}/models/scenes/span_v2_dual.xml")

find_package(Threads REQUIRED)
add_library(mit_executor STATIC src/mit_executor.cpp)
target_include_directories(mit_executor PUBLIC include)
target_compile_features(mit_executor PUBLIC cxx_std_17)
target_compile_options(mit_executor PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(mit_executor PUBLIC mujoco::mujoco Threads::Threads)

add_library(sim_robot STATIC src/sim_robot.cpp src/offscreen_renderer.cpp)
target_include_directories(sim_robot PUBLIC include)
target_compile_options(sim_robot PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(sim_robot PUBLIC mit_executor)
find_path(SPAN_EGL_INCLUDE_DIR EGL/egl.h)
find_library(SPAN_EGL_LIBRARY NAMES EGL)
if(APPLE)
  find_library(SPAN_OPENGL_FRAMEWORK OpenGL REQUIRED)
  set_property(TARGET sim_robot PROPERTY SPAN_SIM_CALIBRATED_CAMERA TRUE)
  target_compile_definitions(sim_robot PRIVATE SPAN_HAS_CGL GL_SILENCE_DEPRECATION)
  target_link_libraries(sim_robot PUBLIC "${SPAN_OPENGL_FRAMEWORK}")
elseif(SPAN_EGL_INCLUDE_DIR AND SPAN_EGL_LIBRARY)
  target_include_directories(sim_robot PRIVATE "${SPAN_EGL_INCLUDE_DIR}")
  # SDK 只在配套库同时支持离屏渲染和同帧标定时启用仿真相机。
  set_property(TARGET sim_robot PROPERTY SPAN_SIM_CALIBRATED_CAMERA TRUE)
  target_compile_definitions(sim_robot PRIVATE SPAN_HAS_EGL)
  target_link_libraries(sim_robot PUBLIC "${SPAN_EGL_LIBRARY}")
endif()

add_executable(mit_call_example examples/mit_call_example.cpp)
target_compile_options(mit_call_example PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(mit_call_example PRIVATE sim_robot)

add_library(end_effector_control STATIC src/end_effector_control.cpp)
target_include_directories(end_effector_control PUBLIC include)
target_compile_features(end_effector_control PUBLIC cxx_std_17)
target_compile_options(end_effector_control PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(end_effector_control PUBLIC mit_executor)

option(SPAN_BUILD_VIEWER "Build the native MuJoCo window" ON)
if(SPAN_BUILD_VIEWER)
  set(MUJOCO_VIEWER_DIR "" CACHE PATH "MuJoCo viewer source directory")
  if(MUJOCO_ROOT AND EXISTS "${MUJOCO_ROOT}/simulate/simulate.h")
    set(MUJOCO_VIEWER_DIR "${MUJOCO_ROOT}/simulate")
  elseif(NOT MUJOCO_VIEWER_DIR)
    get_filename_component(MUJOCO_RELEASE_DIR "${MUJOCO_INCLUDE_DIR}" DIRECTORY)
    set(MUJOCO_VIEWER_DIR "${MUJOCO_RELEASE_DIR}/simulate")
  endif()
  if(NOT EXISTS "${MUJOCO_VIEWER_DIR}/simulate.h")
    message(FATAL_ERROR "Set MUJOCO_ROOT to a release with simulate/ or set MUJOCO_VIEWER_DIR directly.")
  endif()

  find_package(glfw3 3.3 REQUIRED)
  find_package(Threads REQUIRED)

  # Use the LodePNG revision from MuJoCo 3.8.1.
  include(FetchContent)
  FetchContent_Declare(lodepng
    URL https://codeload.github.com/lvandeve/lodepng/tar.gz/17d08dd26cac4d63f43af217ebd70318bfb8189c
    URL_HASH SHA256=83d828c5478ffe7bad0e8ed80678ef826206becbd8cf70097b6cc4d29549389b
  )
  FetchContent_MakeAvailable(lodepng)

  add_library(mujoco_native_viewer STATIC
    "${MUJOCO_VIEWER_DIR}/simulate.cc"
    "${MUJOCO_VIEWER_DIR}/glfw_adapter.cc"
    "${MUJOCO_VIEWER_DIR}/glfw_dispatch.cc"
    "${MUJOCO_VIEWER_DIR}/platform_ui_adapter.cc"
    "${lodepng_SOURCE_DIR}/lodepng.cpp"
  )
  target_compile_features(mujoco_native_viewer PUBLIC cxx_std_17)
  target_include_directories(mujoco_native_viewer SYSTEM PUBLIC "${MUJOCO_VIEWER_DIR}")
  target_include_directories(mujoco_native_viewer PRIVATE "${lodepng_SOURCE_DIR}")
  target_link_libraries(mujoco_native_viewer PUBLIC mujoco::mujoco glfw Threads::Threads ${CMAKE_DL_LIBS})
  if(APPLE)
    if(NOT EXISTS "${MUJOCO_VIEWER_DIR}/glfw_corevideo.mm" OR
       NOT EXISTS "${MUJOCO_VIEWER_DIR}/macos_gui.mm")
      message(FATAL_ERROR "Set MUJOCO_VIEWER_DIR to simulate/ from the matching MuJoCo macOS sources.")
    endif()
    enable_language(OBJCXX)
    find_library(SPAN_APPKIT_FRAMEWORK AppKit REQUIRED)
    find_library(SPAN_COREVIDEO_FRAMEWORK CoreVideo REQUIRED)
    target_sources(mujoco_native_viewer PRIVATE
      "${MUJOCO_VIEWER_DIR}/glfw_corevideo.mm" "${MUJOCO_VIEWER_DIR}/macos_gui.mm")
    target_link_libraries(mujoco_native_viewer PUBLIC
      "${SPAN_APPKIT_FRAMEWORK}" "${SPAN_COREVIDEO_FRAMEWORK}")
  endif()
  set_property(TARGET sim_robot PROPERTY SPAN_SIM_POSE_TARGETS TRUE)
  set_property(TARGET sim_robot PROPERTY SPAN_SIM_AUTO_VIEWER TRUE)
  set_property(TARGET sim_robot PROPERTY SPAN_SIM_VIEWER_EXIT_STATUS TRUE)
  set_property(TARGET sim_robot PROPERTY SPAN_SIM_DUAL_SCENE "${SPAN_DUAL_SCENE}")
  target_compile_definitions(sim_robot PRIVATE SPAN_NATIVE_VIEWER)
  target_link_libraries(sim_robot PRIVATE mujoco_native_viewer)
  set_property(TARGET mit_call_example APPEND PROPERTY BUILD_RPATH "$<TARGET_FILE_DIR:glfw>")

  add_executable(span_mujoco_viewer_process src/viewer_process.cpp)
  target_compile_features(span_mujoco_viewer_process PRIVATE cxx_std_17)
  target_compile_options(span_mujoco_viewer_process PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(span_mujoco_viewer_process PRIVATE mujoco_native_viewer)
  set_property(TARGET span_mujoco_viewer_process APPEND PROPERTY BUILD_RPATH "$<TARGET_FILE_DIR:glfw>")
  add_dependencies(sim_robot span_mujoco_viewer_process)

  add_executable(span_mujoco_viewer examples/span_viewer.cpp)
  set_source_files_properties(examples/span_viewer.cpp PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Wpedantic")
  target_link_libraries(span_mujoco_viewer PRIVATE end_effector_control mujoco_native_viewer)
endif()

# 独立构建沿用 BUILD_TESTING。嵌入时仅由调用方显式开启本项目的测试。
if(PROJECT_IS_TOP_LEVEL)
  option(BUILD_TESTING "Build Span MuJoCo tests with GoogleTest" OFF)
  set(SPAN_MUJOCO_BUILD_TESTS "${BUILD_TESTING}")
else()
  option(SPAN_MUJOCO_BUILD_TESTS "Build Span MuJoCo tests with GoogleTest" OFF)
endif()
if(SPAN_MUJOCO_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  add_executable(span_model_test tests/span_model_test.cpp)
  target_compile_features(span_model_test PRIVATE cxx_std_17)
  target_compile_options(span_model_test PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(span_model_test PRIVATE mujoco::mujoco GTest::gtest_main)
  target_compile_definitions(span_model_test PRIVATE SPAN_MODEL_PATH="${SPAN_SINGLE_SCENE}"
    SIM_MODEL_DIR="${CMAKE_CURRENT_SOURCE_DIR}/models"
    SPAN_DUAL_MODEL_PATH="${SPAN_DUAL_SCENE}"
    SPAN_DUAL_ARM_MODEL_PATH="${CMAKE_CURRENT_SOURCE_DIR}/models/assemblies/span_v2_dual_arm.xml")
  add_test(NAME span_model_loads COMMAND span_model_test)

  find_package(Threads REQUIRED)
  add_executable(mit_executor_test tests/mit_executor_test.cpp)
  target_link_libraries(mit_executor_test PRIVATE mit_executor GTest::gtest_main Threads::Threads)
  target_compile_options(mit_executor_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME mit_executor COMMAND mit_executor_test)

  add_executable(sim_robot_test tests/sim_robot_test.cpp)
  target_link_libraries(sim_robot_test PRIVATE sim_robot GTest::gtest_main)
  target_compile_definitions(sim_robot_test PRIVATE SPAN_MODEL_PATH="${SPAN_SINGLE_SCENE}"
    SPAN_DUAL_MODEL_PATH="${SPAN_DUAL_SCENE}")
  target_compile_options(sim_robot_test PRIVATE -Wall -Wextra -Wpedantic)
  if(SPAN_BUILD_VIEWER)
    target_compile_definitions(sim_robot_test PRIVATE SPAN_TEST_NATIVE_VIEWER
      DISCONNECT_VIEWER_PATH="${CMAKE_CURRENT_SOURCE_DIR}/tests/disconnect_viewer.sh")
    target_link_libraries(sim_robot_test PRIVATE glfw)
  endif()
  if(SPAN_EGL_INCLUDE_DIR AND SPAN_EGL_LIBRARY)
    target_sources(sim_robot_test PRIVATE tests/offscreen_renderer_test.cpp)
    target_include_directories(sim_robot_test PRIVATE "${SPAN_EGL_INCLUDE_DIR}")
  endif()
  add_test(NAME sim_robot_lifecycle COMMAND sim_robot_test)
  set_tests_properties(sim_robot_lifecycle PROPERTIES TIMEOUT 30)

  add_executable(end_effector_control_test tests/end_effector_control_test.cpp)
  target_link_libraries(end_effector_control_test PRIVATE end_effector_control GTest::gtest_main)
  target_compile_options(end_effector_control_test PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(end_effector_control_test PRIVATE SPAN_MODEL_PATH="${SPAN_SINGLE_SCENE}")
  add_test(NAME span_end_effector_control COMMAND end_effector_control_test)
endif()
