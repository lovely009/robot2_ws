# 机器人公共模型

`models/<model>/` 是机械模型和传动配置的唯一来源。MCU 整机启动、TF、网页和仿真都从本包读取；模型包不启动硬件、Agent、控制器或仿真器。

- `urdf/<model>.urdf`：机械关节、惯量、限位和碰撞几何。
- `meshes/`：URDF 使用 `package://robot_description/models/...` 引用的网格。
- `config/`：该模型的执行器映射、传动及仿真配置。
- `tools/`：模型派生与几何检查脚本。
- `cad/`：原始 CAD 导出参考，不作为独立 ROS 包构建。

`config/motor.yaml` 是执行器型号库的权威源。模型配置通过包内相对路径引用它，源码树与隔离安装树都可直接解析，不依赖兄弟包的目录布局。

`robot_sim` 负责仿真启动与桥接；模型资产统一由本包提供。网页兼容 URL `/robot_sim` 也指向本包。

这些模型和默认参数不是装配验收记录。修改模型或传动后需重新核验实机映射、方向和限位。`dist/` 与可选 MJCF 是由工具生成的派生产物，未生成时不构成已验证的仿真后端。

`full_body_robot` 是当前工程唯一的默认整机模型（无头部全身，38 个连杆、37 个活动关节），包含运行 URDF、电机映射与传动配置及 MuJoCo 仿真资产。来源、标定记录和使用边界见该模型的 [README](models/full_body_robot/README.md)。
