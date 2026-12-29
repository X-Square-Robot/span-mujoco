# 使用 SimRobot 控制关节

[mit_call_example.cpp](mit_call_example.cpp) 演示如何直接提交 MIT 关节命令，读取物理反馈并关闭窗口。使用 `ArmController` 做轨迹规划时，按 [SDK 联合构建](../README.md#sdk-联合构建) 运行 SDK 示例。

## 运行与核对反馈

按照 [README](../README.md) 完成原生构建后，从源码根目录任选一条命令。省略 `--sim` 时，程序在启动仿真前退出。

```bash
./build/mit_call_example models/scenes/span_v2.xml --sim
./build/mit_call_example models/scenes/span_v2_dual.xml --sim
```

程序先读取启动姿态，约 2 秒后将单臂或双臂左侧的第一轴目标增加 0.5 rad，再等约 2 秒后打印实际关节状态。检查对应的 `left_arm_joint1` 或 `left/arm_joint1` 行。其余关节保持原目标，示例的前馈力矩为零，承重关节可能出现静态跟踪误差。

## 构造命令

[MitCommand](../include/span_mujoco/mit_executor.h) 用关节名称定位受控轴。MIT 模式将位置误差、速度误差和前馈量合成为关节侧目标力矩或力，再按模型的传动比和限幅执行。

```text
输出目标 = kp × (目标位置 − 实际位置) + kd × (目标速度 − 实际速度) + torque
```

| 字段 | 含义 | 转动关节 | 移动关节 |
|---|---|---|---|
| `position` | 目标位置 | rad | m |
| `velocity` | 目标速度 | rad/s | m/s |
| `kp` | 位置增益 | N·m/rad | N/m |
| `kd` | 速度增益 | N·m·s/rad | N·s/m |
| `torque` | 前馈力矩或力 | N·m | N |

- `Submit(commands)` 需要覆盖全部受控关节，每个受控关节恰好一次。配套单臂为 6 轴加 1 个夹爪驱动，共 7 项；双臂共 14 项。被动夹指不单独接收命令。
- `SubmitGroup(commands)` 接受一个或多个受控关节，可只更新双臂中的一侧。未列出的关节沿用上一条命令。首次启动前建议先用 `Submit` 初始化全部关节。
- 两个接口按 `joint_name` 匹配，顺序可变。空批次、重复名、未知名、非有限数值或负增益都会导致整批返回 `false`，旧命令继续生效。
- 返回 `true` 只表示命令已接收。用 `ReadState()` 核对实际状态。`joints` 按模型执行器顺序排列，`time` 为仿真秒数。反馈中的 `torque` 是限幅后的执行器关节输出，不含接触反力。提交和查询均不会推进仿真时间。

## 窗口与生命周期

用 [SimulationConfig](../include/span_mujoco/sim_robot.h) 指定 `sim = true` 及 `model_path`。相对路径以进程工作目录为准。选择一种窗口模式：

| `viewer` | `auto_viewer` | 调用方式 |
|---|---|---|
| `true` | `false` | 默认模式。在主线程创建对象，启动后在同一线程调用 `ShowWindow()`。关窗会停止步进并返回。 |
| 任意 | `true` | `Start()` 启动独立窗口进程。调用方用 `IsRunning()` 检查状态，无需再调用 `ShowWindow()`。 |
| `false` | `false` | 仅运行物理线程，由调用方决定何时 `Stop()`。 |

1. 调用 `SimRobot::Create(config, error)`。返回空指针时读取 `error`，检查场景路径、执行器映射及窗口配置。
2. 读取初始反馈并提交命令，再调用 `Start()`。该函数返回 `void`，启动后立即检查 `IsRunning()`。自动窗口还需要子进程报告就绪，若启动失败，检查终端日志、图形会话和窗口程序的执行权限。
3. 在运行期间通过 `Submit` 或 `SubmitGroup` 更新目标。物理线程按模型步长推进。窗口约每秒同步 60 次状态，物理线程的调度追赶上限为 100 ms。
4. 自动窗口运行中断开时，可通过 `ViewerFailed()` 判断是否异常断开。`Stop()` 等待线程退出并保留模型、状态和最新命令。再次调用 `Start()` 可继续仿真。

`viewer_executable` 可指定窗口子进程的完整路径。留空时先检查环境变量 `SPAN_SIM_VIEWER_BIN`，再在程序或库所在目录及其 `span_mujoco/` 子目录查找 `span_mujoco_viewer_process`。若构建时使用 `-DSPAN_BUILD_VIEWER=OFF`，须同时关闭两个窗口选项。

`ShowWindow()` 仅显示反馈。若要接收单臂引导球输入，进程内窗口可改用 `ShowPoseWindow(callback)`。回调在显示同步线程运行，收到的是相对于机械臂基座的 link6 目标位姿，位置单位为 m，四元数顺序为 `(w, x, y, z)`。回调返回 `false` 请求关窗。要直接体验末端跟随，可运行 [单臂拖球示例](../README.md#单臂拖球)。

## 读取仿真相机

通过 `CameraNames()` 查询已加载场景的相机，再调用 `RenderCamera(name, width, height, image, error)`。成功时 `image.rgb` 是从上到下、按行存储的 RGB24 数据，长度为 `image.width × image.height × 3` 字节。失败时检查返回值和 `error`。

宽、高分别受模型 `offwidth` 和 `offheight` 限制。非正值取相机声明的对应尺寸，仍无有效值时宽、高分别回退到 640、480。配套场景上限为 1280 × 720。例如请求 1920 × 1080 会得到 1280 × 720。按实际返回尺寸读取图像并使用同帧的内参。

`sim_time` 是该帧的仿真时间（秒）。`k` 为按行存储的 3 × 3 针孔内参，焦距和主点单位为像素，正交相机返回全零。`world_from_camera` 为按行存储的 4 × 4 相机到世界变换，平移单位为 m。相机采用 OpenCV 轴向，X 向右、Y 向下、Z 向前。SDK 的 `take_sim_frame()` 返回 JPEG 图像和对应标定。[场景与相机名称](../models/README.md#支架和相机)
