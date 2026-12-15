# 动作播放统一状态快照（/playback/status，RELIABLE + TRANSIENT_LOCAL）。
# 安全约束：严禁包含 token 或 pin。
string run_id
string phase               # "idle" | "preflight" | "converting" | "aligning" | "playing" | "returning" | "canceling" | "done" | "canceled" | "error"
string kind                # "" | "action" | "return_to_zero"
string action_name
string source              # "" | "web" | "http" | "ros"
string owner_id
string model
float32 speed
bool loop
bool return_to_zero
string[] regions
uint32 round               # 当前轮次（1-based，未开播为 0）
uint32 segment_index       # 当前轨迹段序号（1-based）
uint32 trajectory_id       # 当前下发至 workbench_control 的轨迹编号
uint32 duration_ms         # 当前段时长
uint32 elapsed_ms          # 当前段已执行时长
float32 progress           # 0.0 ~ 1.0
string detail
string error_code          # "" | "lease_required" | "busy" | "unprotected_motors" | "not_ready" | "not_enabled" | "mapping_required" | "not_found" | "invalid_argument" | "stopped" | "canceled" | "lease_lost" | "preempted_external" | "failed"
string error_message
uint16[] unprotected_motor_ids
int64 updated_at_ms
