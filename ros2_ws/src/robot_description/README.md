# 机器人公共机械模型

`models/<model>/` 提供 URDF、显示与碰撞网格、惯量、关节命名及主机传动配置。本包不提供仿真器、假电机、HIL 模型、仿真控制器或离线 CAD 构建工具。

- `urdf/`：机械关节、惯量及几何。
- `meshes/`：URDF 的 `package://robot_description/models/...` 网格。
- `config/`：执行器映射、传动、驱动配置、坐标约定与装配记录。

`config/motor.yaml` 是执行器型号库来源；主机映射使用包内相对路径，源码与隔离安装均可解析。

`models/` 仅保留 `full_body_robot`（含 `config/motor_driver.yaml` 与 `meshes/visual/native/`）。离线 CAD 源文件（`cad/`）及生成脚本（`tools/`）仅保留在 `dev` 分支。
