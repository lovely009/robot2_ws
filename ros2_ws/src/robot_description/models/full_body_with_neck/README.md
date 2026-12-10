# full_body_with_neck

`full_body_robot` 的 40 自由度派生模型（37 轴全身 CAN 电机 + 3 自由度颈部 8 轴 HLS3640M 串行总线舵机）。

- **视觉/碰撞网格**：
  - 37 轴全身机身直接复用 `package://robot_description/models/full_body_robot/meshes/...`（已通过 STEP 装配与惯量校验）。
  - 颈部舵机舱（`neck_base.STL`）、3 层球铰（`neck_yaw_link.STL`、`neck_pitch_link.STL`、`neck_upper.STL`）与头部（`head.STL` + 凸包碰撞体 `head_collision.STL`）由 `tools/build_neck_assets.py` 从原始 CAD 导出 `models/全身带头2` 提取、按三球心精配准（间距 15.75 mm）并分层保形降面生成（总计约 4.5 MB），来源校验摘要见 `config/neck_assets.json`。
- **颈部机构映射**：通过 `robot_transmission/NeckRbfTransmission` 插件将 `neck_yaw` / `neck_pitch` / `neck_roll` 3 个串联概念关节映射至 DM-MC02 UART7 上的 8 颗 HLS3640M 舵机（虚拟执行器 ID `38..45`，物理舵机 ID `1..8`）。
- **重力补偿排除**：`gravity_excluded_motor_ids` 包含 `38..45`，自动将颈部关节排除在重力补偿控制器之外。
- **MuJoCo 仿真资产**：由 `tools/build_mujoco_model.py` 从 `full_body_robot` 派生生成（零重复机身 STL），颈部采用 **3 节全向球铰柔性连续体物理模型**（9 个物理球铰自由度 `neck_seg{1,2,3}_{yaw,pitch,roll}` + 8 根圆周弹性空间拉线 `neck_cable_1..8` + 柔顺弹簧-阻尼曲率均分约束，三节自动均分弯转成连续弧线，支持外力柔性偏转与弹性回弹，同时保持 `neck_yaw/pitch/roll` 40 自由度控制接口不变）：
  - `mujoco/full_body_with_neck.xml`：40 轴位置仿真（37 轴全身 + 3 轴柔性颈部，保留 10 根差动闭环连杆、`Neutral`/`Standing` 关键帧与工作台位置目标接口）。
  - `mujoco/full_body_with_neck.torque.xml`：37 轴 CAN 力矩仿真 + 3 节柔性颈部中立保持（配套 `config/simulation_topology.yaml`、`config/motor_driver.simulation.yaml`、`config/transmissions.simulation.yaml`）。
  - `urdf/full_body_with_neck.standing.urdf` 与 `urdf/full_body_with_neck.standalone.urdf`：供 RViz 与 MuJoCo 桥使用。

### 仿真启动命令

```bash
# 1. 中文 MuJoCo 独立交互仿真（40 轴位置滑块）
tools/mujoco_zh/run.sh --mjcf ros2_ws/src/robot_description/models/full_body_with_neck/mujoco/full_body_with_neck.xml

# 2. ROS 2 MuJoCo 位置桥（对接工作台 /robot_sim/joint_position_target）
ros2 launch robot_sim mujoco.launch.py model:=full_body_with_neck

# 3. 37 轴 CAN 闭环力矩仿真（颈部保持中立位，可在 Viewer 调节）
ros2 launch robot_sim simulation.launch.py model:=full_body_with_neck backend:=mujoco

# 4. RViz 站姿/滑杆预览
ros2 launch robot_sim display.launch.py model:=full_body_with_neck joint_state_gui:=true
```
