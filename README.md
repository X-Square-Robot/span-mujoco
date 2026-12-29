# Span MuJoCo 仿真

本项目提供 Span 六轴机械臂的 MuJoCo 模型、C++17 仿真接口和原生窗口。默认示例使用 SpanV2 机械臂和 ArtiXonGGripperV1 夹爪。运行原生 C++ 示例只需本机图形环境和下列构建依赖。

| 想做什么 | 使用哪个入口 | 可以看到什么 |
|---|---|---|
| 拖动单臂末端 | `span_mujoco_viewer` | 拖动绿色引导球，机械臂跟随目标位置和朝向 |
| 直接控制关节 | `mit_call_example` | 单臂第一轴或双臂的左侧第一轴运动，终端打印实际反馈 |
| 用 Span SDK 控制机械臂 | [SDK 联合构建](#sdk-联合构建) | 单臂运行运动示例，或双臂循环执行关节运动、末端位移、夹爪开合和回零 |

关节控制示例采用 MIT 控制模式。用户为每个受控关节提交目标位置、目标速度、位置增益、速度增益和前馈力矩，仿真根据当前状态计算执行器输出。[命令格式与调用示例](examples/mit_call_example.md)

## 构建原生窗口

以下命令从包含 `CMakeLists.txt`、`models/` 和 `src/` 的源码根目录执行。使用 CMake 3.22 或更高版本。首次配置需要联网获取 LodePNG。请选择与操作系统对应的一节。

### Ubuntu 24.04 x86_64

安装编译工具、GLFW 和离屏相机所需的 EGL 开发包。

```bash
sudo apt update
sudo apt install build-essential cmake curl libglfw3-dev libegl-dev
```

下载 [MuJoCo 3.8.1 Linux x86_64 发布包](https://github.com/google-deepmind/mujoco/releases/tag/3.8.1)。已有相同版本时，只需将 `MUJOCO_ROOT` 设为实际解压目录，其中应包含 `include/`、`lib/` 和 `simulate/`。

```bash
export MUJOCO_ROOT="$HOME/.local/opt/mujoco-3.8.1"
mkdir -p "$MUJOCO_ROOT"
curl -fL https://github.com/google-deepmind/mujoco/releases/download/3.8.1/mujoco-3.8.1-linux-x86_64.tar.gz \
  -o "$MUJOCO_ROOT/mujoco.tar.gz" &&
  tar -xzf "$MUJOCO_ROOT/mujoco.tar.gz" --strip-components=1 -C "$MUJOCO_ROOT"
```

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMUJOCO_ROOT="$MUJOCO_ROOT"
cmake --build build --parallel 4
```

### macOS Apple Silicon

以下示例使用 Xcode Command Line Tools 和 Homebrew。从同一份 [MuJoCo 源码](https://github.com/google-deepmind/mujoco/tree/3.8.1) 编译动态库并取得窗口源码。已有对应目录时可跳过下载和库的编译。

```text
~/.local/opt/
├── mujoco-3.8.1-src/simulate/    # simulate.h、glfw_corevideo.mm、macos_gui.mm
└── mujoco-3.8.1/
    ├── include/mujoco/mujoco.h
    └── lib/libmujoco.dylib
```

```bash
brew install cmake glfw
export MUJOCO_ROOT="$HOME/.local/opt/mujoco-3.8.1"
export MUJOCO_SRC="$HOME/.local/opt/mujoco-3.8.1-src"
git clone --depth 1 --branch 3.8.1 https://github.com/google-deepmind/mujoco.git "$MUJOCO_SRC"
cmake -S "$MUJOCO_SRC" -B "$MUJOCO_SRC/build" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$MUJOCO_ROOT" \
  -DMUJOCO_BUILD_MACOS_FRAMEWORKS=OFF -DMUJOCO_BUILD_TESTS=OFF \
  -DMUJOCO_BUILD_EXAMPLES=OFF -DMUJOCO_BUILD_SIMULATE=OFF
cmake --build "$MUJOCO_SRC/build" --parallel 4
cmake --install "$MUJOCO_SRC/build"
```

在 Span MuJoCo 源码根目录继续执行。版本检测和编译自动使用 C++17 或更新标准，无需手动传入编译标准。原生窗口使用 AppKit，离屏相机使用 CGL。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$(brew --prefix)" \
  -DMUJOCO_INCLUDE_DIR="$MUJOCO_ROOT/include" \
  -DMUJOCO_LIBRARY="$MUJOCO_ROOT/lib/libmujoco.dylib" \
  -DMUJOCO_VIEWER_DIR="$MUJOCO_SRC/simulate"
cmake --build build --parallel 4
```

使用完整发布包时，`-DMUJOCO_ROOT` 指定的目录优先提供头文件、动态库和窗口源码。若像上面的 macOS 示例一样分开安装，请使用新的构建目录，分别传入三个路径并省略 `-DMUJOCO_ROOT`。原生构建会校验头文件和动态库的版本。请同时确认 `simulate/` 也来自相同版本。

首次配置若停在 LodePNG 下载阶段，请先确认网络能访问 GitHub。已有与项目锁定版本一致的 LodePNG 源码时，可追加 `-DFETCHCONTENT_SOURCE_DIR_LODEPNG=/实际路径/lodepng`，目录中应包含 `lodepng.h` 和 `lodepng.cpp`。

## 单臂拖球

在图形桌面中运行以下命令。窗口应显示一台固定基座的机械臂、蓝白棋盘地面和夹爪前的绿色引导球。

```bash
./build/span_mujoco_viewer models/scenes/span_v2.xml
```

1. 双击绿色引导球选中目标。
2. 按住 `Ctrl`，右键拖动平移，左键拖动旋转。同时按住 `Shift` 可切换拖动方向。
3. 超出可达范围时，机械臂保持上一次可达目标。把球拖回可达位置即可恢复跟随。
4. 点击 `Simulation → Reset` 恢复启动姿态，引导球重新对齐末端。

拖球程序只支持带引导球的单臂场景。双臂可通过下面的关节示例、SDK 或 MuJoCo 自带的 `simulate` 打开。组件和自定义模型见[模型说明](models/README.md)。

## 单臂与双臂关节示例

任选一条命令。`--sim` 是此程序必需的运行参数，省略时程序提示错误并退出。

```bash
./build/mit_call_example models/scenes/span_v2.xml --sim
./build/mit_call_example models/scenes/span_v2_dual.xml --sim
```

约 2 秒后，单臂第一轴或双臂的左侧第一轴目标增加 0.5 rad（约 29°）。再等约 2 秒，终端打印实际反馈。双臂示例的右侧保持原目标。关窗结束。

## SDK 联合构建

请使用支持 `models/scenes/span_v2.xml` 和 `models/scenes/span_v2_dual.xml` 的配套 SDK。以下以 Ubuntu 和两个公开源码包为例。将它们并排解压，并把与 SDK 配套的运控依赖包解压到 `armcontrol/`。依赖前缀需包含 `armcontrol` 和 `logger` 的 CMake 配置及模型。构建 SDK 时会一起编译仿真后端。

```text
工作目录/
├── span-mujoco/    # CMakeLists.txt、models/、src/
├── span-sdk/       # CMakeLists.txt、examples/、py/
└── armcontrol/     # lib/cmake/armcontrol/、lib/cmake/logger/、share/armcontrol/
```

在 `span-mujoco/` 目录执行，沿用上文的 `MUJOCO_ROOT`。Linux 上 SDK 仿真相机需要 EGL 渲染和 JPEG 编码。缺少对应开发包时，窗口仍可运行，相机绑定会返回 `CAMERA_UNSUPPORTED`。

```bash
sudo apt install libegl-dev libjpeg-dev libeigen3-dev liburdfdom-dev \
  libboost-filesystem-dev libboost-serialization-dev libboost-system-dev \
  libboost-program-options-dev libassimp-dev liboctomap-dev libtinyxml2-dev libyaml-cpp-dev
cd ../span-sdk
export ARMCONTROL_PREFIX="$(cd ../armcontrol && pwd)"
cmake -S . -B build-sim -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_SIM=ON -DCMAKE_PREFIX_PATH="$ARMCONTROL_PREFIX" \
  -DMUJOCO_ROOT="$MUJOCO_ROOT"
cmake --build build-sim --parallel 4
```

若目录不同，在配置命令中加 `-DSPAN_SIM_SOURCE_DIR=/实际路径/span-mujoco`。若只跑独立仿真，可跳过整个 SDK 构建步骤。

在 `span-sdk/` 目录任选一个仿真程序运行。双臂示例控制两侧一起运动，与上面只移动左臂第一轴的 MIT 示例不同。

```bash
./build-sim/examples/simulation/single_arm_sim --sim
./build-sim/examples/simulation/dual_arm_sim --sim
```

在自己的应用中，先准备臂和夹爪配置，再选择仿真。单臂设置 `config.simulation = true`，双臂调用 `xr::ConfigureDualArmSimulation(left_config, right_config)` 并检查返回值。之后创建各自的 `ArmController`，依次启动、设置模式、下发命令、读取反馈和关闭。`--sim` 由示例程序处理，自己的应用需显式设置上述配置。Python 双臂示例 `py/examples/double_arm_sim.py` 已在程序内启用仿真，安装仿真版 Python 包后直接运行，无需传入 `--sim`。

## 可选：运行自动化测试

默认构建关闭 C++ 测试。仅在运行 C++ 测试时安装 GoogleTest（Ubuntu 用 `sudo apt install libgtest-dev`，macOS 用 `brew install googletest`）。

完成上面的原生构建后，在 `span-mujoco/` 目录复用已有的 MuJoCo 配置：

```bash
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure
```

测试覆盖模型加载、末端跟随、关节控制、仿真启停及可用的相机功能。使用 `ctest --test-dir build -V` 查看子用例和跳过原因。已有构建目录会保留之前的测试开关。如需关闭，执行 `cmake -S . -B build -DBUILD_TESTING=OFF`。

通过 `add_subdirectory()` 引入本项目时，主工程的 `BUILD_TESTING=ON` 只开启主工程自己的测试。若要同时运行 Span MuJoCo 的测试，请在主工程启用 CTest，并在配置时加 `-DSPAN_MUJOCO_BUILD_TESTS=ON`。

如已完成 SDK 联合构建，可在 `span-sdk/` 下单独验证 SDK 的仿真接口：

```bash
ctest --test-dir build-sim -R '^(sim_install|sim_backend|dual_sim_backend)$' --output-on-failure
```

## 接口参考

- [SimRobot 接口与窗口生命周期](examples/mit_call_example.md) · [C++ 头文件](include/span_mujoco/sim_robot.h)
- [模型装配、关节名称与相机坐标系](models/README.md)
