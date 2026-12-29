# Span 单臂与双臂模型

## 选择场景

`scenes/` 中有 **2 个运行入口和 2 个公共配置文件**。两个入口都使用 SpanV2 六轴臂和 ArtiXonGGripperV1 夹爪。

| 机械臂 | 单臂，带末端引导球 | 双臂，带主摄和双腕摄 |
|---|---|---|
| SpanV2 | [span_v2.xml](scenes/span_v2.xml) | [span_v2_dual.xml](scenes/span_v2_dual.xml) |

- 单臂场景使用 [single_scene.xml](scenes/single_scene.xml) 配置引导球、地面、灯光、执行器和启动姿态。棋盘地面仅用于显示。
- 双臂场景使用 [dual_scene.xml](scenes/dual_scene.xml) 配置地面、灯光、执行器和启动姿态。地面参与碰撞。要控制两臂，请使用 [SDK 双臂示例](../README.md#sdk-联合构建)。
- 上述两份公共配置由入口文件通过 `include` 引用。单独打开公共配置会缺少所依赖的装配。

## 从组件组成场景

| 目录 | 作用 |
|---|---|
| `arm/` | [SpanV2 裸臂](arm/SpanV2/SpanV2.xml) 定义关节、惯量、法兰和腕摄。外观网格位于 `arm/SpanV2/mesh/`，碰撞网格位于其 `collision/` 子目录。 |
| `gripper/` | [ArtiXonGGripperV1](gripper/ArtiXonGGripperV1/ArtiXonGGripperV1.xml) 定义夹爪驱动和夹指联动。[mount.xml](gripper/ArtiXonGGripperV1/mount.xml) 定义末端控制点偏移和碰撞排除。 |
| `assemblies/` | [单臂装配](assemblies/span_v2_arm.xml) 组合一台臂与夹爪。[双臂装配](assemblies/span_v2_dual_arm.xml) 复用单臂，并加入[安装位置](assemblies/dual_mount.xml)和[主摄支架](assemblies/bracket_v1.xml)。 |
| `scenes/` | 为装配增加物理环境、执行器与启动状态。运行时选择上表中的完整入口。 |

### 自定义双臂场景

直接运行时选 `scenes/span_v2_dual.xml`。要自行添加地面、物体或执行器时，可将 [span_v2_dual_arm.xml](assemblies/span_v2_dual_arm.xml) 作为双臂本体装入自定义 MJCF。这份本体包含双臂、夹爪、支架和相机，完整运行场景还需提供执行器。可参考 [span_v2_dual.xml](scenes/span_v2_dual.xml) 的组合方式。

Python 仿真版 SDK 中，`default_sim_model()` 和 `default_dual_sim_model()` 返回单臂、双臂的完整场景路径；`default_dual_arm_model()` 返回双臂本体路径。单臂用 `config.simulation_model_path` 指定场景，双臂用 `configure_dual_arm_simulation(left, right, model_path)` 指定共享场景。请让运控 URDF 与选用的臂及夹爪匹配。

## 自定义模型约束

### 关节和执行器

[MitExecutor](../include/span_mujoco/mit_executor.h) 使用分步积分，模型必须至少有一个执行器，积分器不能使用 `RK4`。配套场景使用 `implicitfast`。

每个执行器直接驱动一个具名的 `hinge` 或 `slide` 关节，同一个关节只能绑定一个执行器。建议使用 MJCF 的 `<motor>`，要求无执行器动态、固定单位增益、无偏置，传动比 `gear` 的第一项必须有限且非零。

调用 `SimRobot::Submit` 时传入的是 MJCF **关节名**。例如双臂左侧第一轴的关节名为 `left/arm_joint1`，对应的执行器名为 `act_left_joint1`。前者用于下发命令。可通过 `ReadState().joints` 查询当前模型的受控关节。

| 配套场景 | 六轴关节 | 夹爪驱动 | 命令总数 |
|---|---|---|---|
| 单臂 | `left_arm_joint1` 至 `left_arm_joint6` | `left_arm_gripper` | 7 |
| 双臂左侧 | `left/arm_joint1` 至 `left/arm_joint6` | `left/arm_gripper` | 7 |
| 双臂右侧 | `right/arm_joint1` 至 `right/arm_joint6` | `right/arm_gripper` | 7 |

SDK 单臂仿真需要匹配表中的 7 个受控关节，双臂仿真需要匹配左右两侧共 14 个。被动夹指由约束联动。向场景增加自由物体时，可直接使用自由关节；额外添加电机将改变 SDK 校验的执行器数量。完整批次与部分更新的区别见[命令说明](../examples/mit_call_example.md#构造命令)。

### 单臂拖球

`span_mujoco_viewer` 还需要以下模型元素：

- 具有关节限位的六个转动关节，名称沿用表中单臂格式。对应的执行器名为 `act_left_arm_joint1` 至 `act_left_arm_joint6`。
- 末端位姿参考点 `left_end_effector`（也兼容 `end_effector`），以及名为 `end_effector_target` 的 `mocap` 刚体。
- 如需指定初始姿态，提供 `startup` 关键帧。配套模型的 `left_flange` 表示法兰坐标系，末端参考点包含工具偏移。

## 支架和相机

支架基座坐标系的原点位于底板上表面中心。左臂位于 Y 轴正方向，右臂位于 Y 轴负方向。地面与底板下表面齐平。两臂的安装位置见 [dual_mount.xml](assemblies/dual_mount.xml)。

[底板及提手](assemblies/bracket_v1/base_plate.STL)、[主摄支架](assemblies/bracket_v1/bracket.STL)、[调节旋钮](assemblies/bracket_v1/bracket_knob.STL)和主摄外壳仅用于显示，不参与碰撞。

| 场景 | 相机名称 |
|---|---|
| 单臂 | `left_wrist_cam` |
| 双臂 | `head_cam`、`left/wrist_cam`、`right/wrist_cam` |

在窗口的 Rendering 面板选择相机，选择 Free 恢复自由视角。主摄 `head_cam` 按 DaBai DCW2 的 1280 × 720 彩色模式和 55° 垂直视场角建模。RGB 光心在支架基座坐标系中约为 (78.97, 0, 521.64) mm，朝 +X 向下 50°。该位姿由支架 CAD 和[奥比官方 DCW2 模型](https://github.com/orbbec/OrbbecSDK_ROS2/blob/ffba347cadc96d0457a91af59fc06cdf86052728/orbbec_description/urdf/dabai_dcw2.urdf.xacro) 几何对齐得到，实际装机标定需单独测量。

仿真接口返回的 `world_from_camera` 将相机坐标转换为世界坐标，平移单位为米。相机的 X、Y、Z 轴分别向右、向下、向前。支架基座在默认双臂场景的世界坐标中位于 (0.5, 0, 0) m。图像尺寸和矩阵布局见[读取仿真相机](../examples/mit_call_example.md#读取仿真相机)。

## 模型参数

SpanV2 的关节位置、轴向、限位、力矩范围、臂段质量、重心和惯量来自对应的 URDF，具体数值见 [links.xml](arm/SpanV2/links.xml)。夹爪基座使用简化网格。左右夹指分别建模，用于模拟联动和接触。
