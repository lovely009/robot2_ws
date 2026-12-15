# 逐电机策略元素（SubmitPolicy.srv 的 targets 元素）：Enable 与 MIT 增益。
#
# 三者必须一次原子更新：增益要先于使能到位，否则存在一个用旧 Kd 使能的窗口。
# 内核为此提供单一 config kind（SET_POLICY），不做「先 SET_GAINS 再
# SET_ENABLE」的两次调用。
uint16 motor_id
bool enabled
float32 kp
float32 kd
# 设备侧保护确知为关时，每次武装必须显式确认，否则拒绝；CERB 无固件软限位兜底。
# 本位不能替代 policy_generation：后者要求重新武装时提供新意图。
bool confirm_unprotected
float32 SPRING_TORQUE_KEEP=-1.0
float32 SPRING_TORQUE_UNLIMITED=0.0
# 独立弹簧力矩上限（关节侧 N·m）：
#   > 0  : 启用并设置独立弹簧力矩上限（同时受电机总力矩上限的非对称预算约束）
#   = 0  : 关闭独立弹簧限幅（默认值，向后兼容）
#   = -1 : 保持电机当前已设置的弹簧力矩上限不变（供仅切换 kp/kd 时使用，如零重力切换）
float32 max_spring_torque_nm
