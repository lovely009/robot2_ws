# 单控租约公开状态（/control/lease/state，RELIABLE + TRANSIENT_LOCAL）。
# 安全约束：严禁包含 token 或 pin。
string owner_id
string owner_label
string owner_source        # "" | "web" | "http" | "ros"
int64 acquired_at_ms
int64 expires_at_ms
uint8 active_controllers   # 0 或 1
bool pin_required
uint64 epoch               # 启动以 wall-ms 播种；仅 owner 变更时递增，heartbeat 不递增
