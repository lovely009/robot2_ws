# 动作库单条动作摘要（.bvh 或 .json）。
string name                # 文件名，例如 "打招呼.bvh" 或 "wave.json"
string kind                # "bvh" | "json"
bool ready                 # json: 载荷有效; bvh: 已保存骨骼映射
bool cached                # bvh: 是否已命中当前模型 motion.npz 缓存; json: true
uint32 target_count
uint32 point_count
uint32 duration_ms
string error               # 不可用原因，空串表示可用
