# robot2

40 自由度整机独立模型（37 轴全身 CAN 电机 `motor_01..motor_37` + 3 自由度颈部 8 轴 HLS3640M 串行总线舵机），全部视觉/碰撞网格与配置均归属本目录，无外部模型依赖。

- **视觉/碰撞网格**：
  - 37 轴全身机身视觉网格位于 `meshes/visual/native/` 与 `meshes/visual_split/`；低模碰撞网格位于 `meshes/collision/self/`（`robot2.urdf` 的 38 处机身碰撞体直接引用 `c_*.STL`，总计约 `2 MB`）。
  - 颈部舵机舱（`neck_base.STL` + 碰撞盒 `neck_base_col`）、3 层球铰（`neck_yaw_link.STL`、`neck_pitch_link.STL`、`neck_upper.STL`）与头部（`head.STL` + 凸包碰撞体 `head_collision.STL`）位于 `meshes/`，由 `tools/build_neck_assets.py` 从原始 CAD 导出提取并按三球心精配准（间距 15.75 mm），权威几何缩放惯量与校验摘要见 `config/neck_assets.json`。
- **标定零位、标准姿态、限位与命名约定**：
  - **标定零位（`q = 0`）**：卡扣固定机体后的电机设零位，与模型零位（URDF/MJCF `Neutral` 关键帧）及全部限位基准完全一致，胯部并联连杆按零位精确闭合（本目录 100% 自包含）。
  - **标准姿态（初始起始位，`config/standing.json`）**：机器人开始运动的起始姿态（对应 MuJoCo `Standing` 关键帧、SRDF `standing` 状态与 Web「标准姿态」按钮）。胯部 4/5 号电机取台架标准位（`pelvis_pitch = -0.258149 rad` / `-14.79°`，`pelvis_roll = 0°`），双腿在保留标定零位骨架前提下做微幅髋/踝调平补偿，使双足水平、同高（`|dz| < 0.2 mm`）且左右对称（`|y_L + y_R| < 0.2 mm`）。
  - **全 40 轴统一同步**：单轴限位、6 组 CAN 二维耦合限位、`config/neck.yaml` 颈部椭圆限位、`config/motor_params.yaml` 固件软限位（外扩 `±0.05 rad`）与 `config/simulation_topology.yaml` 37 轴仿真 profile（`command` 对齐零位限位、`hard` 外扩 `±0.05 rad`）全部由 `tools/sync_robot2_assets.py` 单源同步。
  - 40 个关节名称统一遵循 `docs/机器人37自由度_关节命名与正方向.xlsx` 及 `neck_{yaw,pitch,roll}`；MuJoCo 固定/高保真场景的 37 路机身执行器按电机 ID 命名为 `motor_01..motor_37`，专用 RL 串联模型按规范关节名命名。
  - **动力学、并联等效限幅与载荷扩展**：URDF (`<dynamics>`)、`robot2.rl.xml` 与 `robot2.torque*.xml` 按电机型号写入阻尼/库仑摩擦与分级转子反射惯量 `armature`；12 路并联关节在串联 URDF/RL 模型中的 `effort`/`velocity` 按 `transmissions.yaml` 数值雅可比保守折算；颈部全资产统一 `4.0 Nm` / `1.5 rad/s`。辅件与末端载荷（电池/工控机/灵巧手）通过 `config/payloads.yaml` 声明（默认 `0 kg` 占位）并由同步脚本自动合成。
- **根节点约定（统一骨盆 `Base_link` 根）**：
  - **固定台架模型**（`robot2.xml`、`robot2.torque.xml`、`robot2.urdf`、`robot2.urdf.xacro`、`robot2.standalone.urdf`）：以**骨盆 `Base_link`** 为固定树根（`world -> world_to_Base_link -> Base_link`，原 `waist_roll -> ... -> Base_link` 脊柱链已做精确 SE(3) 反转，全部 40 个关节名、正方向与限位保持 100% 一致），兼容 ROS 2 / HIL / Web 工作台 / Gazebo / 动作重定向链路。
  - **浮动基座与 RL 训练模型**（`robot2.floating.xml`、`robot2.torque.floating.xml`、`robot2.rl.xml`、`robot2.rl.urdf`）：同样以**骨盆 `Base_link`** 为树根，`<freejoint>`、`track` 相机及整机质心/根位姿传感器均挂载于 `Base_link`。
- **语义坐标系与规划语义（SRDF）**：
  - `robot2.urdf` 与 `robot2.rl.urdf` 内置 8 个零质量固定帧：`left_foot_sole`、`right_foot_sole`、`torso_imu_link`、`pelvis_imu_link`、`left_hand_tcp`、`right_hand_tcp`、`head_camera_link` 与 `head_camera_optical_frame`（与 MuJoCo 对应 `<site>` 同源对齐）。
  - `urdf/robot2.srdf` 包含 `<virtual_joint>`、7 组运动学 `<group>`（`torso`/`neck`/`left_arm`/`right_arm`/`left_leg`/`right_leg`/`whole_body`）、`<group_state>`（`neutral`/`standing`）、4 组 `<end_effector>` 及自碰撞场使用的 `<disable_collisions>`。
- **颈部独立配置与总线说明**：
  - 颈部 3 自由度（`neck_yaw` / `neck_pitch` / `neck_roll`）与 DM-MC02 UART9 上 8 颗 HLS3640M 舵机（物理 ID `1..8`）的 `NeckRbfTransmission` 映射、限速与椭圆耦合限位独立收敛于 `config/neck.yaml`，不占用 `motor_driver.yaml` 的 37 轴 CAN 电机空间，自然不参与 CAN 侧重力补偿。
  - 实机 37 轴 CAN 电机由 STM32 micro-ROS 固件在 CAN1..CAN4 总线上电自动发现（`motor_control_probe_discovery`），`config/motor_driver.yaml` 中的 `buses.arm` 仅作上位机配置 schema 兼容占位。
- **MuJoCo、Gazebo 与 RL 仿真资产**：
  - `mujoco/robot2.xml`：固定台架（骨盆 `Base_link` 根）40 轴高保真位置仿真（10 组并联闭环连杆 + 3 节柔性颈部 + 自碰撞 + 真实力矩限幅 + 6 路相机 + 23 路传感器 + `Neutral`/`Standing` 关键帧，兼容 ROS 2 位置桥与工作台）。
  - `mujoco/robot2.torque.xml`：固定台架（骨盆 `Base_link` 根）37 轴 CAN 力矩仿真 + 3 节柔性颈部中立保持（配套 `config/simulation_topology.yaml` 等）。
  - `mujoco/robot2.floating.xml` / `mujoco/robot2.torque.floating.xml`：完整高保真自由根落地场景（**骨盆 `Base_link` 根** + `root_freejoint` + 10 组并联连杆 + 3 节柔性颈部 + 地面/足底接触 + `track` 相机 + 稳态 `Standing` 关键帧，Web 工作台取消「固定基座」时自动加载，也适合 Sim2Sim 高保真验收）。
  - `mujoco/robot2.rl.xml`：**RL 训练专用高吞吐 MJCF**（**骨盆 `Base_link` 根** + `root_freejoint`，纯串联 40-DOF，零等式/零拉线约束，基础碰撞体 + 完整视觉 STL + 分级动力学阻尼/摩擦/转子惯量 + 雅可比折算力矩限幅 + 骨盆 IMU/足底触地传感器 + 稳态 `Standing` 关键帧；原生兼容 MuJoCo MJX / Playground）。
  - `urdf/robot2.rl.urdf`：**RL 训练专用 URDF**（**骨盆 `Base_link` 根**，纯串联 40-DOF，基础几何碰撞体 + 语义固定帧 + 精确惯量，面向 Isaac Lab / Isaac Gym / Pinocchio）。
  - `urdf/robot2.urdf`、`urdf/robot2.urdf.xacro`（配套 `config/controllers.yaml` 供 Gazebo / `gz_ros2_control` 使用）、`urdf/robot2.standalone.urdf`：骨盆根 URDF，供 ROS 2 / RViz / Gazebo / 运动重定向 / 逆解使用。

### 仿真启动命令

```bash
# 1. 中文 MuJoCo 高保真骨盆浮动落地仿真（加载 Standing 关键帧可稳定站立，支持质心/碰撞/Perturb/传感器）
tools/mujoco_zh/run.sh --mjcf ros2_ws/src/robot_description/models/robot2/mujoco/robot2.floating.xml

# 2. 中文 MuJoCo 专用 RL 纯串联高吞吐模型预览/测试（骨盆根 + 基础碰撞体）
tools/mujoco_zh/run.sh --mjcf ros2_ws/src/robot_description/models/robot2/mujoco/robot2.rl.xml

# 3. 中文 MuJoCo 固定台架（骨盆根）40 轴位置交互仿真
tools/mujoco_zh/run.sh --mjcf ros2_ws/src/robot_description/models/robot2/mujoco/robot2.xml

# 4. ROS 2 MuJoCo 位置桥（对接工作台，支持 fixed_base:=false 自动切至骨盆浮动场景）
ros2 launch robot_sim mujoco.launch.py model:=robot2

# 5. 37 轴 CAN 闭环力矩仿真
ros2 launch robot_sim simulation.launch.py model:=robot2 backend:=mujoco

# 6. RViz 站姿/滑杆预览
ros2 launch robot_sim display.launch.py model:=robot2 joint_state_gui:=true
```
