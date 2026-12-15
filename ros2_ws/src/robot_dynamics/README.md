# Robot Dynamics

本包提供基于 Pinocchio 的重力补偿控制器和动力学解析，供 `motor_hardware_interface/host_trajectory.launch.py` 加载 `robot_dynamics/GravityCompensationController`。

控制器读取关节 URDF、关节清单和重力增益配置，计算适用关节的重力补偿力矩；不适用或被排除的关节保持禁用，不会假装提供完整动力学覆盖。本包同时内置 `SelfCollisionField`（`src/self_collision_field.cpp`），在 `GravityCompensationController` 的 200 Hz 实时环中提供默认 `collision_margin_m = 0.020 m`（20 mm）的 L1 零分配弹性自碰撞排斥力场，与上游 L2 规划/跟随保护协作。

实际重力补偿参数通过工作台参数接口更新，包括 `enabled`、`effort_gain`、逐关节增益、忽略/假零关节和碰撞 URDF/SRDF。修改模型、惯量或连杆几何后应重新生成验证数据并进行台架核验。
