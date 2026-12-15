# Web Host

本包提供 Robot2 单端口网页工作台：FastAPI/Rclpy BFF、Vue 3/Vite/Pinia 前端和动作库。

- BFF 位于 `web_host/bff/`，默认端口由 `web_port`/`host` 启动参数控制；页面与 WebSocket `/ws` 共用同一 Uvicorn 端口。
- HTTP 写操作和 `/ws` 控制必须校验 Origin，并遵循 `control_arbiter` 控制租约。
- 前端位于 `frontend/`，构建产物同步到 `web/workbench/`。API 调用统一通过 `frontend/src/api/bff_client.ts`。
- 动作库、颈部配置、模型、仿真和硬件状态通过 BFF 暴露；动作播放由 `robot_bringup/action_player` 及 C2 规划执行。

构建与验证应在 `frontend/` 内运行 `npm run check`、`npm run build`，并在 `ros2_ws/` 内重编 `web_host`。详细契约与目录规范见仓库根目录 [AGENTS.md](../../../AGENTS.md)。
