# robot2

40 自由度整机独立模型（37 轴全身 CAN 电机 `motor_01..motor_37` + 3 自由度颈部 8 轴 HLS3640M 串行总线舵机），全部视觉/碰撞网格与配置均归属本目录，无外部模型依赖。

- **视觉/碰撞网格**：
  - 37 轴全身机身网格位于 `meshes/visual/native/`、`meshes/visual_split/` 与 `meshes/collision/self/`。
  - 颈部舵机舱（`neck_base.STL`）、3 层球铰（`neck_yaw_link.STL`、`neck_pitch_link.STL`、`neck_upper.STL`）与头部（`head.STL` + 凸包碰撞体 `head_collision.STL`）位于 `meshes/`，由 `tools/build_neck_assets.py` 从原始 CAD 导出提取并按三球心精配准（间距 15.75 mm），来源校验摘要见 `config/neck_assets.json`。
- **标定零位、标准姿态、限位与命名约定**：
  - **标定零位（`q = 0`）**：卡扣固定机体后的电机设零位，与模型零位（URDF/MJCF `Neutral` 关键帧）及全部限位基准完全一致，最低脚底贴合 `Z = 0`，胯部并联连杆按零位精确闭合（本目录 100% 自包含）。
  - **标准姿态（初始起始位，`config/standing.json`）**：机器人开始运动的起始姿态（对应 MuJoCo `Standing` 关键帧与 Web「标准姿态」按钮）。胯部 4/5 号电机取台架标准位（`pelvis_pitch = -0.258149 rad` / `-14.79°`，`pelvis_roll = 0°`，对应 `motor_04 ≈ -0.7545 rad`、`motor_05 ≈ +0.7545 rad`），双腿按重力下垂补偿同步更新（`left_hip_pitch = right_hip_pitch = +0.258149 rad` / `+14.79°`）。
  - **全 37 轴零位限位**：单轴与 6 组二维耦合限位均以标定零位（`q = 0`）为基准扫描验证无自碰撞，`config/motor_params.yaml` 的 37 台电机固件软限位由 `tools/sync_robot2_assets.py` 按零位限位外扩 `±0.05 rad` 统一同步。
  - 40 个关节名称统一遵循 `docs/机器人37自由度_关节命名与正方向.xlsx` 及 `neck_{yaw,pitch,roll}`；MuJoCo 固定/高保真场景的 37 路机身执行器按电机 ID 命名为 `motor_01..motor_37`，专用 RL 串联模型按规范关节名命名。
  - 单轴与耦合限位已按精确网格碰撞扫描 + 仿人解剖范围收敛（左右对称、无穿模，含 6 组并联二维耦合碰撞掩码），同步脚本见 `tools/sync_robot2_assets.py`。
- **根节点约定（固定胸腔 / 浮动骨盆）**：
  - **固定台架模型**（`robot2.xml`、`robot2.torque.xml`、`robot2.urdf`、`robot2.standing.urdf`、`robot2.standalone.urdf`）：以**胸腔 `waist_roll`** 为树根，完全兼容现有 ROS 2 / HIL / Web 工作台 / 动作重定向链路。
  - **浮动基座与 RL 训练模型**（`robot2.floating.xml`、`robot2.torque.floating.xml`、`robot2.rl.xml`、`robot2.rl.urdf`）：以**骨盆 `Base_link`** 为树根（`waist_roll -> ... -> Base_link` 脊柱链已做精确 SE(3) 反转，全部 40 个关节名、正方向与限位保持 100% 一致，实测运动学误差 `< 2.2e-8 m`），`<freejoint>`、`track` 相机及整机质心/根位姿传感器均挂载于 `Base_link`。
- **颈部机构映射**：通过 `robot_transmission/NeckRbfTransmission` 插件将 `neck_yaw` / `neck_pitch` / `neck_roll` 3 个串联概念关节映射至 DM-MC02 UART7 上的 8 颗 HLS3640M 舵机（虚拟执行器 ID `38..45`，物理舵机 ID `1..8`）。
- **重力补偿排除**：`gravity_excluded_motor_ids` 包含 `38..45`，自动将颈部关节排除在重力补偿控制器之外。
- **MuJoCo 与 RL 仿真资产**：
  - `mujoco/robot2.xml`：固定台架（胸腔 `waist_roll` 根）40 轴高保真位置仿真（10 组并联闭环连杆 + 3 节柔性颈部 + 自碰撞 + 真实力矩限幅 + 6 路相机 + 23 路传感器 + `Neutral`/`Standing` 关键帧，兼容 ROS 2 位置桥与工作台）。
  - `mujoco/robot2.torque.xml`：固定台架（胸腔 `waist_roll` 根）37 轴 CAN 力矩仿真 + 3 节柔性颈部中立保持（配套 `config/simulation_topology.yaml` 等）。
  - `mujoco/robot2.floating.xml` / `mujoco/robot2.torque.floating.xml`：完整高保真自由根落地场景（**骨盆 `Base_link` 根** + `root_freejoint` + 10 组并联连杆 + 3 节柔性颈部 + 地面/足底接触 + `track` 相机 + 稳态 `Standing` 关键帧，Web 工作台取消「固定基座」时自动加载，也适合 Sim2Sim 高保真验收）。
  - `mujoco/robot2.rl.xml`：**RL 训练专用高吞吐 MJCF**（**骨盆 `Base_link` 根** + `root_freejoint`，纯串联 40-DOF，零等式/零拉线约束，19 组拟合胶囊/盒/球基础碰撞体 + 完整视觉 STL，40 路规范命名位置执行器 + 真实力矩限幅 + 骨盆 IMU/足底触地传感器 + 稳态 `Standing` 关键帧；单核约 `15k steps/s`，原生兼容 MuJoCo MJX / Playground）。
  - `urdf/robot2.rl.urdf`：**RL 训练专用 URDF**（**骨盆 `Base_link` 根**，纯串联 40-DOF，基础几何碰撞体 + 完整视觉 STL + 精确惯量，面向 Isaac Lab / Isaac Gym / Pinocchio）。
  - `urdf/robot2.urdf`、`urdf/robot2.standing.urdf`、`urdf/robot2.standalone.urdf`：胸腔根 URDF，供 ROS 2 / RViz / 运动重定向 / 逆解使用。

### 仿真启动命令

```bash
# 1. 中文 MuJoCo 高保真骨盆浮动落地仿真（加载 Standing 关键帧可稳定站立，支持质心/碰撞/Perturb/传感器）
tools/mujoco_zh/run.sh --mjcf ros2_ws/src/robot_description/models/robot2/mujoco/robot2.floating.xml

# 2. 中文 MuJoCo 专用 RL 纯串联高吞吐模型预览/测试（骨盆根 + 基础碰撞体）
tools/mujoco_zh/run.sh --mjcf ros2_ws/src/robot_description/models/robot2/mujoco/robot2.rl.xml

# 3. 中文 MuJoCo 固定台架（胸腔根）40 轴位置交互仿真
tools/mujoco_zh/run.sh --mjcf ros2_ws/src/robot_description/models/robot2/mujoco/robot2.xml

# 4. ROS 2 MuJoCo 位置桥（对接工作台，支持 fixed_base:=false 自动切至骨盆浮动场景）
ros2 launch robot_sim mujoco.launch.py model:=robot2

# 5. 37 轴 CAN 闭环力矩仿真
ros2 launch robot_sim simulation.launch.py model:=robot2 backend:=mujoco

# 6. RViz 站姿/滑杆预览
ros2 launch robot_sim display.launch.py model:=robot2 joint_state_gui:=true
```
