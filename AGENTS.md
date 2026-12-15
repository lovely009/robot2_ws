# 仓库构建与目录规范

## 编译与测试产物归属规则

所有编译、安装、测试与运行日志产物必须放在各自所属的子工程或包目录内，**禁止在仓库根目录生成 `build/`、`install/`、`log/`、`.pytest_cache/`、`work/` 等产物目录**。

1. **ROS 2 工作区（`ros2_ws/`）**
   - 所有 `colcon build`、`colcon test`、`colcon list`、`colcon test-result` 命令必须先 `cd ros2_ws` 后执行，使 `build/`、`install/`、`log/` 落在 `ros2_ws/` 内（并生效 `ros2_ws/colcon_defaults.yaml`）。
   - 禁止在仓库根目录直接运行 `colcon`，也不要在 `ros2_ws/src/<pkg>/` 源码目录内就地运行命令产生散落的 `build/`、`install/`、`log/`。

2. **STM32 固件与宿主测试（`micro_ros_firmware/`）**
   - PlatformIO 编译（`.pio/`）与 CMake 宿主测试构建（`build-host-tests/`、`.host-build/`、`test/host/build/`）必须在 `micro_ros_firmware/` 内执行，构建产物仅输出到其对应子目录，禁止在仓库根目录执行 `pio` 或 `cmake`。

3. **Web 工作台前端（`ros2_ws/src/web_host/frontend/`）**
   - `npm ci`、`npm run build`、`npm test` 等命令必须在 `ros2_ws/src/web_host/frontend/` 内执行；依赖与测试产物留在 `frontend/` 内，构建发布产物仅输出到 `ros2_ws/src/web_host/web/workbench/`。

4. **Python / pytest 与临时日志**
   - 在目标包目录或 `ros2_ws/` 内执行测试；临时调试日志、抓包或测试输出统一写入 `/tmp` 或对应子工程已被 `.gitignore` 忽略的目录，不得写入仓库根目录或源码目录。

5. **Git 提交前检查**
   - 提交前确认 `git status` 不包含编译产物、运行日志或临时目录。

## Web 工作台技术栈与开发规范

1. **技术栈选型**
   - Web 工作台（`ros2_ws/src/web_host/`）统一使用 **Vue 3（Vite + TypeScript + Pinia）** 作为前端，**FastAPI（Uvicorn + Pydantic v2 + `rclpy` 单端口 BFF）** 作为后端；禁止引入第二套前端框架或第二套 Web/WS 服务（如 `http.server`、`aiohttp`、`rosbridge`）。

2. **前端开发规范**
   - 新功能与页面改造统一使用 Vue SFC（`frontend/src/components/`）与 Pinia（`frontend/src/stores/`），**禁止新增** `frontend/src/panels/*.ts` 风格的命令式 DOM / `document.getElementById` / `$()` / `innerHTML` 面板（3D/Canvas 渲染引擎模块除外，但外围 UI 控制须留在 Vue 组件中）。
   - 所有 BFF HTTP / WebSocket 调用统一通过 `frontend/src/api/bff_client.ts`，避免在组件或模块中新增裸 `fetch('/api/...')`。

3. **后端与契约规范**
   - 所有 HTTP / WebSocket 接口统一落在 `web_host/bff/` 的 FastAPI 应用中；写操作与 WebSocket 必须保持同源（Origin）及控制租约（Lease）校验。
   - 新增或修改 API 时须声明 Pydantic 请求/响应模型（避免手写 `await request.json()`），并运行 `python3 ros2_ws/src/web_host/scripts/generate_bff_types.py` 同步更新 `frontend/src/api/bff.d.ts`。

4. **构建与同步**
   - 前端变更后在 `ros2_ws/src/web_host/frontend/` 执行 `npm run check && npm run build`（输出至 `ros2_ws/src/web_host/web/workbench/`），并在 `ros2_ws/` 目录内重编 `web_host` 同步安装树。

## Git 分支与同步规范（dev 与 main 边界）

- **`dev`（全量开发分支）**：保存全量研发资料与源码，包括 STM32 固件（`micro_ros_firmware/`）、MuJoCo/Gazebo/HIL 仿真（`robot_sim/`、`tools/mujoco_zh/`、模型与仿真资产 `mujoco/`、`cad/`、`tools/`、`*.simulation.*`）、全量研发测试以及完整硬件厂商手册、协议和图纸资料（`docs/`）。日常开发通过 PR 合入 `dev`。
- **`main`（板端部署核心分支）**：**仅保留板端部署所需的核心源码、同步更新的说明文档与必要资料**，核心范围包括 `ros2_ws/src/` 中的非仿真核心包、`README.md`、`AGENTS.md`、`docs/README.md`、`docs/机器人37自由度_关节命名与正方向.xlsx`、`scripts/update_board.sh` 和 `tools/motor_tui*`。不得存放 STM32 固件、仿真/HIL/CAD 资产、过时开发草稿（`docs/architecture/`、`docs/outputs/`、`docs/superpowers/`）或百兆级厂商手册压缩资料。
- **单向同步流**：通过 `scripts/sync_dev_to_main.sh` 从 `dev` 同步共享核心包与文档至 `main`，并构建板端前端。板端 RK3588 通过 `scripts/update_board.sh` 拉取 `main`、重编变更包并重启 `robot2-workbench.service`。
