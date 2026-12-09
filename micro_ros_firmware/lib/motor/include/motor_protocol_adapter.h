#ifndef MOTOR_PROTOCOL_ADAPTER_H
#define MOTOR_PROTOCOL_ADAPTER_H

// 协议适配层封装厂家字节布局、CAN-ID 推导、帧长与 FD/BRS 属性
// 全部封闭在 lib/motor 内。motor_control 内核只通过本头文件的
// adapter 接口访问厂家协议，新增协议家族只新增一个 adapter 实例，
// 不改内核收发循环。
//
// 依赖边界：本层只依赖 motor_protocol.h 的纯编解码函数，
// 不依赖 HAL / FreeRTOS / ROS / control_mailbox / motor_control。

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "motor_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

// ===========================================================================
// 公共：故障/限位标志、帧类型、Profile 与 adapter 契约
// ===========================================================================
// 故障/限位位标志是唯一公共定义点，业务模块不得重新编号；具体位分配在
// TBD-STATUS-01 关闭前为临时占位，跨协议语义保持稳定。
#define MOTOR_PROTOCOL_PROT_VENDOR_FAULT (1UL << 0)    // 厂家故障字非零/故障位
#define MOTOR_PROTOCOL_PROT_OVERTEMPERATURE (1UL << 1) // 线圈软件过温保护（CERB 80 °C 阈值）
#define MOTOR_PROTOCOL_PROT_OVERCURRENT (1UL << 2)     // 预留
#define MOTOR_PROTOCOL_PROT_UNDERVOLTAGE (1UL << 3)    // 预留
#define MOTOR_PROTOCOL_PROT_DECODE_ERROR (1UL << 4)    // 帧解码失败

#define MOTOR_PROTOCOL_LIMIT_POS_MIN (1UL << 0) // 软件限位下限钳制
#define MOTOR_PROTOCOL_LIMIT_POS_MAX (1UL << 1) // 软件限位上限钳制
#define MOTOR_PROTOCOL_LIMIT_VEL (1UL << 2)     // 速度钳制（预留）
#define MOTOR_PROTOCOL_LIMIT_EFFORT (1UL << 3)  // 扭矩超峰值钳制
#define MOTOR_PROTOCOL_LIMIT_SPRING (1UL << 4)  // 弹簧位置偏差预算钳制

// 能力标志（Profile 与 adapter 声明共同消费）。
#define MOTOR_PROTOCOL_CAP_MODE_MIT (1UL << 0)
#define MOTOR_PROTOCOL_CAP_MODE_VELOCITY (1UL << 1)
#define MOTOR_PROTOCOL_CAP_MODE_POSITION (1UL << 2)
#define MOTOR_PROTOCOL_CAP_LIMIT_DEVICE_SIDE (1UL << 3)  // CERB 驱动器侧限位
#define MOTOR_PROTOCOL_CAP_LIMIT_SOFTWARE (1UL << 4)     // Vaxor 仅软件限位
#define MOTOR_PROTOCOL_CAP_AUTONOMOUS_FEEDBACK (1UL << 5) // vaxor ~20ms 自主上报

// ---------------------------------------------------------------------------
// 固定容量 CAN 帧，接收时间由 ISR 使用 MCU 单调时钟记录。
// ---------------------------------------------------------------------------
#define MOTOR_PROTOCOL_MAX_FRAME_BYTES 64U
#define MOTOR_PROTOCOL_P1_BATCH_MAX 6U

typedef struct {
  uint8_t bus_index;
  uint32_t can_id;
  bool is_extended;
  bool is_fd;
  bool is_brs;
  uint8_t dlc;
  uint32_t rx_tick_ms; // MCU 单调时基（接收时刻）
  uint8_t data[MOTOR_PROTOCOL_MAX_FRAME_BYTES];
} motor_protocol_raw_frame_t;

// 待发送帧输出（固定容量）。tx_class 供每总线 TX 调度器
// 分配 P0/P1/P2 队列。
typedef enum {
  MOTOR_PROTOCOL_TX_CLASS_P0 = 0U, // 安全帧：软停/停机/失能（可抢占）
  MOTOR_PROTOCOL_TX_CLASS_P1 = 1U, // 500 Hz MIT 控制（latest-wins 槽）
  MOTOR_PROTOCOL_TX_CLASS_P2 = 2U  // 发现/配置管理（有界配额）
} motor_protocol_tx_class_t;

typedef struct {
  uint8_t bus_index;
  motor_protocol_tx_class_t tx_class;
  // 内核注册表表项索引（只增不减故稳定；同总线两电机必有不同索引）：
  // P1 = latest-wins 槽位；P0 = 下游（调度器 FIFO 满）回告重入队按此定位
  // 表项；组帧点必须填写。P2 使用 FIFO，忽略此字段。
  uint16_t tx_slot;
  // 协议节点号（adapter 编码时填写；0 = 未填，聚合时按 can_id 反推）。
  uint8_t node;
  // true = 该逻辑帧不得直接上线，只能经 aggregate_p1_frames 变成聚合帧
  // （CERB NodeID>15 没有无歧义的单轴 ID，只允许走 0x210 多轴）。
  bool aggregate_only;
  uint32_t can_id;
  bool is_extended;
  bool is_fd;
  bool is_brs;
  uint8_t size;
  uint8_t data[MOTOR_PROTOCOL_MAX_FRAME_BYTES];
  uint32_t valid_until_tick_ms; // 本地 P2 截止；0=不设截止，不进入 CAN 载荷。
} motor_protocol_tx_frame_t;

// ---------------------------------------------------------------------------
// 型号 Profile：编译期"型号目录"的行类型。
// 数值来源：ros2_ws/src/motor_hardware_interface/config/motor.yaml 型号库
// （仓库唯一权威），Vaxor-80 速比无完整规格，刻意不入目录（禁止项 15）。
// ---------------------------------------------------------------------------
typedef struct {
  const char *model_name; // 与 ROS 型号库同名（TBD-PROFILE-01 一致性核对的锚点）
  // 设备自报身份串（协议的身份读取对象回串，实测 CERB SDO 0x1008：
  // "R48LITE_V2" / "R58LITE_V2"）——型号绑定的唯一自动来源。
  // NULL = 该型号无可读身份（协议无身份读对象），绑定只能靠"协议内唯一型号"
  // 兜底（见 motor_control_profile_sole）。
  const char *identity_string;
  const struct motor_protocol_adapter *protocol; // 所属协议 adapter
  float gear_ratio;                // 电机轴↔关节轴减速比
  float gear_efficiency;           // 关节侧扭矩效率
  float torque_constant_nm_per_amp; // 电机轴 Kt：反馈 Iq(A) → 电机轴 Nm
  float rated_torque_nm;           // 关节侧额定扭矩（0 = 未确认）
  float peak_torque_nm;            // 关节侧峰值扭矩（0 = 未确认，不参与钳制）
  // 电机端电流限值（规格书原始值，0 = 未确认）。设备侧管理对象 0x2538
  // （「电机最大电流参数」，mA）是**电气上限**：外部写入不得把设备里的电流
  // 推到峰值电流之上，故钳制必须同时看这一列，而不只是扭矩列。
  float rated_current_amp;
  float peak_current_amp;
  float rated_speed_rad_s;         // 关节侧额定转速（0 = 未确认）
  float supply_voltage_v;          // 标称供电电压
  float default_kp;                // 默认 MIT 增益（使能/软停阻尼用）
  float default_kd;
  float mit_position_limit_rad;    // MIT 量化范围（CERB 逐帧量化用）
  float mit_velocity_limit_rad_s;
  float mit_torque_limit_nm;
  // MIT 增益**线协议满量程**（命令量化用，与设备 0x2544/0x2545 对应）。
  float mit_kp_limit;              // Nm/rad
  float mit_kd_limit;              // Nm·s/rad
  // 软件安全上限（Policy 钳制用）。刻意与上面的线协议满量程分开：
  // 线协议量程上移不等于允许把增益也放到设备满量程。
  float kp_max;
  float kd_max;
  // VAXOR 等电流增益协议：Kp_wire → 电流增益 kact(A/rad) 的换算系数（0 = Kp 已为关节侧 Nm/rad）。
  float kp_current_gain_scale;
  float over_temp_c;               // 绕组软件过温阈值 °C（0 = 关闭）
  uint32_t capability_flags;       // MOTOR_PROTOCOL_CAP_*
} motor_protocol_model_profile_t;

// ---------------------------------------------------------------------------
// 控制意图与测量状态（SI、关节侧；内核与 adapter 的唯一交换形状）。
// ---------------------------------------------------------------------------
typedef struct {
  float position_rad;   // 关节侧目标位置
  float velocity_rad_s; // 关节侧目标速度
  float effort_nm;      // 关节侧前馈力矩
  float kp;
  float kd;
  bool enable; // 设备侧使能位（使能时序由内核状态机编排）
} motor_protocol_control_intent_t;

// 测量状态：缺失量一律 NaN。profile 未绑定时运动量为 NaN，
// 但身份/状态字段照常填充（发现与识别依赖它）。
typedef struct {
  float position_rad;    // 关节侧（已按 Profile 换算；未绑定为 NaN）
  float velocity_rad_s;  // 关节侧
  float effort_nm;       // 关节侧（Iq×Kt×减速比×效率）
  float current_a;       // 电机电流（vaxor/CERB 反馈均有）
  float voltage_v;       // 仅 vaxor 20B 状态帧
  float temperature_c;   // 线圈温度：仅 CERB 12B 反馈帧有（data[8..9]），vaxor 无来源
  uint8_t drive_mode;    // 厂家模式字节（原样透传）
  uint32_t vendor_fault_code; // 厂家故障字（原样透传；CERB 取反馈帧 data[6..7]，
                              // 仅故障帧非零——见 cerb_adapter 的 cerb_error_code）
  uint8_t vendor_state;  // vaxor motor_state 字节
  uint8_t calibration_state;
  uint8_t motor_type;    // vaxor 型号线索（绑定 Profile 的诊断参考）
  bool has_motion_state; // 本帧含位置/速度/电流运动量（12B 反馈）
  bool is_status_frame;  // vaxor 20B 状态帧
  bool fault_active;     // 厂家故障位有效（如 CERB data[11]&0x20）
  bool has_fault_status; // 本帧携带有效厂家故障态（12B vaxor 回显为 false）
  bool has_status_fields;// 本帧携带电压/驱动模式/校准态/电机类型等状态字段
  bool has_temperature;  // 本帧携带有效线圈温度（vaxor 无来源为 false）
} motor_protocol_measured_state_t;

// ---------------------------------------------------------------------------
// 低频配置请求（形状与 control_mailbox 契约一致但类型独立，内核不依赖 mailbox）。
// 设备事务结果。
// ---------------------------------------------------------------------------
typedef enum {
  MOTOR_PROTOCOL_CONFIG_SET_MODE = 1U,
  MOTOR_PROTOCOL_CONFIG_SET_GAINS = 2U,
  MOTOR_PROTOCOL_CONFIG_SET_POSITION_LIMITS = 3U,
  MOTOR_PROTOCOL_CONFIG_SET_ENABLE = 4U, // 逐电机 Enable
  // 设备侧管理对象（仅 CERB；走 CANopen 快速 SDO，写后读回核验）：
  //   0x6080 电机最大转速（电机端 RPM）
  MOTOR_PROTOCOL_CONFIG_SET_VELOCITY_LIMIT = 5U,
  //   0x2538 电机峰值电流（电机端 mA）
  MOTOR_PROTOCOL_CONFIG_SET_TORQUE_LIMIT = 6U,
  // 内核内部事务（不属 mailbox 契约，1..6 的数值对应关系不受影响）：
  // 读设备自报身份串，结果不回 CONFIG_RESULT，用于型号自动绑定。
  MOTOR_PROTOCOL_CONFIG_READ_IDENTITY = 7U,
  // CERB 0x2531 写 1 设零，须失能；仅等写应答，不读回，无对应保存码。
  MOTOR_PROTOCOL_CONFIG_SET_ZERO = 9U,
  // CERB 逐槽回读六个参数，追加原值与关节侧换算值，供设备影子与记录比对。
  MOTOR_PROTOCOL_CONFIG_REFRESH_PARAMS = 8U,
  // CERB MIT bit5 清错，不等应答；后续状态确认。协议无清错手段时返回 UNSUPPORTED。
  MOTOR_PROTOCOL_CONFIG_CLEAR_FAULT = 10U,
  // enable 与 MIT 增益本地原子更新，增益须先于使能到位。
  MOTOR_PROTOCOL_CONFIG_SET_POLICY = 11U,
  // CERB 0x2650:00：0=保护生效，1=关闭看门狗和限位；写后读回核验。
  // 对象易失，无保存码；VAXOR 不支持。
  MOTOR_PROTOCOL_CONFIG_SET_SAFETY_PROTECT = 12U,
  // CERB 0x2541:00：0=CW、1=CCW，原值直通，写后读回；易失，无保存码。
  MOTOR_PROTOCOL_CONFIG_SET_DIRECTION = 13U,
  // 设备 RAM 落 Flash，与写事务分离；save_slots 指定待保存槽位。
  // 警告：设备写 Flash 会阻塞控制循环，时长未经实测。
  MOTOR_PROTOCOL_CONFIG_SAVE_DEVICE_FLASH = 14U,
  MOTOR_PROTOCOL_CONFIG_SET_T_MAX = 15U,
  MOTOR_PROTOCOL_CONFIG_SET_NODE_ID = 16U,
  MOTOR_PROTOCOL_CONFIG_SET_KP_MAX = 17U,
  MOTOR_PROTOCOL_CONFIG_SET_KD_MAX = 18U,
  MOTOR_PROTOCOL_CONFIG_SET_P_MAX = 19U,
  MOTOR_PROTOCOL_CONFIG_SET_V_MAX = 20U
} motor_protocol_config_kind_t;

typedef enum {
  MOTOR_PROTOCOL_CONFIG_OK = 0U,
  MOTOR_PROTOCOL_CONFIG_BUSY = 1U,
  MOTOR_PROTOCOL_CONFIG_INVALID = 2U,
  MOTOR_PROTOCOL_CONFIG_UNSUPPORTED = 3U,
  MOTOR_PROTOCOL_CONFIG_DEVICE_ERROR = 4U,
  MOTOR_PROTOCOL_CONFIG_TIMEOUT = 5U,
  MOTOR_PROTOCOL_CONFIG_UNCONFIRMED = 6U
} motor_protocol_config_result_t;

typedef struct {
  float min_position_rad;
  float max_position_rad;
} motor_protocol_position_limits_t;

typedef struct {
  uint32_t request_id; // 调用方提供，非 0（TBD-CONFIG-02：回绕/去重规则未冻结）
  uint16_t motor_id;   // 内核侧键；adapter 阶段拿到的已是解析后的 node
  motor_protocol_config_kind_t kind;
  bool enable; // SET_ENABLE（逐电机 Enable，ARD §19）
  uint8_t mode; // SET_MODE
  float kp;     // SET_GAINS
  float kd;
  float max_spring_torque_nm; // SET_POLICY：>0 启用，0 关闭，-1 保持原值
  motor_protocol_position_limits_t position_limits; // SET_POSITION_LIMITS（rad）
  float max_velocity_rad_s; // SET_VELOCITY_LIMIT（关节侧 rad/s）
  float max_torque_nm;      // SET_TORQUE_LIMIT（关节侧 N·m）
  // 保护厂家原值：0=开、1=关；仅 param_bridge 允许做正向语义反转。
  uint32_t safety_protect_raw;
  // SET_DIRECTION：设备端原值（0 = CW，1 = CCW）。
  uint32_t direction_raw;
  uint32_t t_max_raw;
  uint16_t new_node_id;
  uint32_t kp_max_raw;
  uint32_t kd_max_raw;
  uint32_t p_max_raw;
  uint32_t v_max_raw;
  // SET_POLICY：代数必须严格前进才受理「从未武装到武装」的迁移（防周期重发
  // 自动复权）。其余 kind 忽略本字段。
  uint32_t policy_generation;
  // SET_ENABLE / SET_POLICY：该台保护**确知为关**时的显式武装确认。缺它一律拒
  // （内核判 UNPROTECTED_UNCONFIRMED）；保护为开或状态未知时本字段无作用。
  bool confirm_unprotected;
  // SAVE_DEVICE_FLASH：待保存的槽位位图。只含**有厂家保存码**的槽位才有意义
  // （位置上下限 + 速度/力矩限值 + kp_max/kd_max）；保护开关与方向是易失对象，无保存码。
  uint16_t save_slots;
} motor_protocol_config_request_t;

// 设备端参数槽位（顺序是内核影子/固件记录/比对的契约，勿重排；前四槽与
// PARAM_FIELD_POS_MIN/POS_MAX/VEL_LIMIT/TORQUE_LIMIT 四字段一一对应，
// 后两槽是 v3 的设备侧安全事实，无对应 SI 字段）。
#define MOTOR_PROTOCOL_PARAM_SLOT_NONE 0xFFU
#define MOTOR_PROTOCOL_PARAM_SLOT_POS_MIN 0U
#define MOTOR_PROTOCOL_PARAM_SLOT_POS_MAX 1U
#define MOTOR_PROTOCOL_PARAM_SLOT_VEL_MAX 2U
#define MOTOR_PROTOCOL_PARAM_SLOT_TORQUE_MAX 3U
// v3：设备侧安全事实（无 SI 换算，原值透传）。
#define MOTOR_PROTOCOL_PARAM_SLOT_SAFETY 4U    // 0x2650:00
#define MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION 5U // 0x2541
#define MOTOR_PROTOCOL_PARAM_SLOT_T_MAX 6U
#define MOTOR_PROTOCOL_PARAM_SLOT_NODE_ID 7U
#define MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX 8U
#define MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX 9U
#define MOTOR_PROTOCOL_PARAM_SLOT_P_MAX 10U
#define MOTOR_PROTOCOL_PARAM_SLOT_V_MAX 11U
#define MOTOR_PROTOCOL_PARAM_SLOT_COUNT 12U

// 有厂家保存码（0x2539）的槽位：位置上下限（码 4/2）+ 速度、力矩限值与 p_max/v_max/t_max/kp_max/kd_max（码 1）。
// 保护开关与方向**不在内**——易失对象，厂家没给保存码，靠上电归一从记录重建
// （见 docs/plans/active/boot-normalize-design.md）。
#define MOTOR_PROTOCOL_PARAM_SAVE_SLOTS_MASK \
  ((uint16_t)((1U << MOTOR_PROTOCOL_PARAM_SLOT_POS_MIN) |  \
  (1U << MOTOR_PROTOCOL_PARAM_SLOT_POS_MAX) |  \
  (1U << MOTOR_PROTOCOL_PARAM_SLOT_VEL_MAX) |  \
  (1U << MOTOR_PROTOCOL_PARAM_SLOT_TORQUE_MAX) |  \
  (1U << MOTOR_PROTOCOL_PARAM_SLOT_T_MAX) |  \
  (1U << MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX) |  \
  (1U << MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX) |  \
  (1U << MOTOR_PROTOCOL_PARAM_SLOT_P_MAX) |  \
  (1U << MOTOR_PROTOCOL_PARAM_SLOT_V_MAX)))

// REFRESH_PARAMS 每阶段回填载荷（读缓冲按阶段顺序追加，每阶段一个）。
// raw = 设备端原值（cnt / 电机端 RPM / 电机端 mA），value_si = 关节侧换算值
// （rad / rad/s / N·m）。原值是与固件记录比对的依据，SI 值供影子与页面。
typedef struct {
  uint32_t raw;
  float value_si;
} motor_protocol_param_stage_t;

// 配置事务分阶段步进，每阶段最多重试两次。
//
// param_* 字段：本阶段与之对应的**设备端参数槽位**与原值（CERB 的
// 0x607D:01/:02、0x6080、0x2538）。内核据此在事务成功后写固件记录、并把
// 回读原值与记录比对——比对必须以设备端原值为准：关节侧 SI 值两端都过同一
// 套 Kt×减速比换算，系数配错时两边一起错、比对恒通过（见内核 dev_init）。
// 不涉及设备参数的阶段（身份读、Vaxor 本地策略）必须保持 param_raw_valid=false。
typedef struct {
  bool waits_response; // 本阶段是否等待设备响应帧
  uint32_t timeout_ms; // 等待超时；waits_response=false 且 >0 时表示发后静置延时（如 Flash 保存）
  bool param_raw_valid; // 本阶段是否携带设备端参数（原值/槽位有意义）
  uint8_t param_slot;   // MOTOR_PROTOCOL_PARAM_SLOT_*
  uint32_t param_raw;   // 写=写入值；读=请求对象（回值由读缓冲带回）
} motor_protocol_config_stage_info_t;

// 响应裁决：ADVANCE=进入下一阶段；RETRY=重发本阶段；FAIL=读回不一致等失败
// （内核映射为 UNCONFIRMED——读回类失败不得返回 OK，ARD §20.4/禁止项 9）；
// COMPLETE=本阶段即整个事务的终态（设备提前给出末段，后续阶段不再发送）；
// IGNORE=本帧不是本阶段的应答（如同一节点的周期上报与事务应答共用归属），
// 保持等待与重试计数不变，帧交由其他路径继续处理。
typedef enum {
  MOTOR_PROTOCOL_STAGE_ADVANCE = 0U,
  MOTOR_PROTOCOL_STAGE_RETRY = 1U,
  MOTOR_PROTOCOL_STAGE_FAIL = 2U,
  MOTOR_PROTOCOL_STAGE_COMPLETE = 3U,
  MOTOR_PROTOCOL_STAGE_IGNORE = 4U
} motor_protocol_stage_outcome_t;

// 读取类事务的载荷回填缓冲（调用方提供固定容量存储；adapter 只追加）。
// 溢出置 overflow 而不截断静默——内核据其判读取失败（不得用残缺身份绑定）。
typedef struct {
  uint8_t *data;
  size_t capacity;
  size_t size;
  bool overflow;
} motor_protocol_read_buffer_t;

// 适配器级能力标志（消除内核中对具体 adapter 指针地址的硬编码比对）。
#define MOTOR_PROTOCOL_ADAPTER_CAP_DISCOVERY_SYNC (1UL << 0)
#define MOTOR_PROTOCOL_ADAPTER_CAP_DRIVER_CONFIG (1UL << 1)
#define MOTOR_PROTOCOL_ADAPTER_CAP_SCALE_GATED_MOTION (1UL << 2)
#define MOTOR_PROTOCOL_ADAPTER_CAP_NON_DISCOVERY_TX_REPLY (1UL << 3)
#define MOTOR_PROTOCOL_ADAPTER_CAP_ALIGNED_ENABLE (1UL << 4)

// 内置协议稳定线缆编号（对应 ROS MotorTopologyEntry.protocol，显式固定不依赖数组下标）。
#define MOTOR_PROTOCOL_ID_VAXOR 0U
#define MOTOR_PROTOCOL_ID_CERB 1U

// 统一设备参数槽位描述符：单一真源，供 lib/motor、lib/control、param_bridge 共用。
typedef struct {
  uint8_t slot;
  uint32_t raw_min;
  uint32_t raw_max;
  float raw_to_si_scale; // raw -> SI 线性系数（P_MAX/V_MAX 为 0.01，其余整数槽为 1.0）
  bool inverted_bool;    // true = 设备原值 0 表示逻辑 true（如 0x2650 保护开关）
} motor_protocol_param_slot_spec_t;

// 节点号配置写上限（固件统一 1..64；厂家读回阶段由 adapter 自行接受 1..127）。
#define MOTOR_PROTOCOL_CONFIG_NODE_ID_MIN 1U
#define MOTOR_PROTOCOL_CONFIG_NODE_ID_MAX 64U
#define MOTOR_PROTOCOL_CONFIG_T_MAX_RAW_MAX 500U
#define MOTOR_PROTOCOL_CONFIG_KP_MAX_RAW_MAX 5000U
#define MOTOR_PROTOCOL_CONFIG_KD_MAX_RAW_MAX 500U
#define MOTOR_PROTOCOL_CONFIG_P_MAX_RAW_MAX 1000U
#define MOTOR_PROTOCOL_CONFIG_V_MAX_RAW_MAX 1000U

// adapter 接口（C 函数表）。所有 encode/decode 均为纯函数：不持静态状态，
// 使能时序/事务状态由内核保存；字段顺序/帧长/FD 属性只出现在本库实现内
// （TBD-CAN-03：各帧型 FD/BRS/DLC 属性确认后改实现，不改接口）。
// ---------------------------------------------------------------------------
typedef struct motor_protocol_adapter {
  const char *protocol_name;
  uint16_t node_id_min; // 厂家节点号合法范围（vaxor 1..60，CERB 1..127）
  uint16_t node_id_max;
  uint32_t offline_timeout_ms; // OFFLINE 判定阈值占位（TBD-SAFETY-03）
  uint32_t enable_settle_ms;   // 使能后到可发运动目标的整定时间（CERB 100ms）
  bool autonomous_feedback;    // true：存在与命令无关的 20ms 状态心跳（vaxor
                               // 20B 状态帧 / CERB SYNC 上报帧，均承担总线检测）
                               // ——OFFLINE 按心跳龄判定；false：反馈仅在命令
                               // 期出现——只在"正在发命令却持续无反馈"时判离线
  // true：配置事务的写阶段无厂家确认手段（无读回对象），事务成功只能收敛
  // UNCONFIRMED 不得报 OK（ARD §20.5 / 禁止项 9）。确认对象在 TBD-CONFIG-01
  // 关闭后由该协议 adapter 更新。
  bool config_verify_required;
  // 最大可合并 P1 逻辑帧数。1 表示不聚合；实际帧规则由 adapter 回调定义。
  uint8_t p1_batch_max;

  // 帧归属：该帧是否属于本协议；是则给出厂家节点号。两协议 ID 段不重叠。
  // 含协议内一切可归属帧——含事务响应帧（如 CERB 的 SDO 应答 0x580+node），
  // 它们要能命中已知表项完成裁决。
  bool (*match_rx_frame)(const motor_protocol_raw_frame_t *frame, uint16_t *out_node);

  // "设备存在"证据帧判定（发现建档/重连的唯一依据）：match_rx_frame 命中的
  // 帧里，只有周期上报/反馈类帧能证明设备在线上。事务响应帧可归属到已知
  // 设备，但不得凭它凭空建档。NULL = 本协议 match 到的帧皆是存在证据。
  bool (*is_discovery_frame)(const motor_protocol_raw_frame_t *frame);

  // 解码 + SI 换算。profile 为 NULL（未绑定）时运动量为 NaN，
  // 身份/状态字段照常填充。失败（长度/魔数不符）返回 false。
  bool (*decode_frame)(const motor_protocol_model_profile_t *profile, uint16_t node,
      const motor_protocol_raw_frame_t *frame,
      motor_protocol_measured_state_t *out);

  // 500 Hz MIT 控制命令（SI 关节侧目标；软件限位钳制发生在内核，量化在 codec）。
  bool (*encode_mit_command)(const motor_protocol_model_profile_t *profile, uint16_t node,
      uint8_t bus_index,
      const motor_protocol_control_intent_t *intent,
      motor_protocol_tx_frame_t *out);

  // 把输入前缀编码为一个物理 P1 帧并返回消耗的逻辑帧数；不适用、单帧或
  // 无效组合返回 0。调度层只负责预算，不需要了解厂家帧格式。
  size_t (*aggregate_p1_frames)(const motor_protocol_tx_frame_t *frames,
      size_t available,
      motor_protocol_tx_frame_t *out);

  // 使能帧（中性目标 + 使能位）。vaxor=control(run=1,mode)，CERB=中性 MIT。
  bool (*encode_enable)(const motor_protocol_model_profile_t *profile, uint16_t node,
      uint8_t bus_index, motor_protocol_tx_frame_t *out);

  // 软停帧（30ms 无快照/快照缺席路径）。TBD-SAFETY-01：默认 MIT 阻尼帧
  // {0,0,0,default_kd,0} 且保持使能——厂家级语义关闭前不得更改安全边界。
  bool (*encode_soft_stop)(const motor_protocol_model_profile_t *profile, uint16_t node,
      uint8_t bus_index, motor_protocol_tx_frame_t *out);

  // 协议级停机/失能帧（100ms 超时/断链路径，P0）。
  bool (*encode_disable)(const motor_protocol_model_profile_t *profile, uint16_t node,
      uint8_t bus_index, motor_protocol_tx_frame_t *out);

  // 发现/重连/热插拔探测帧（CERB 0x080 SYNC；vaxor 无 → 返回 false）。
  // 禁止作为运动控制边界触发；它只负责发现、重连和协议状态心跳
  // （ARD §23.4、禁止项 14）。
  bool (*encode_discovery_sync)(uint8_t bus_index, motor_protocol_tx_frame_t *out);

  // 配置事务：阶段数（0 = 该请求不被本协议支持 → 内核回 UNSUPPORTED）。
  // READ_IDENTITY 上返回 0 = 本协议无身份读对象（内核回退到"协议内唯一型号"
  // 兜底绑定，不再发帧）。
  uint8_t (*config_stage_count)(const motor_protocol_model_profile_t *profile,
      const motor_protocol_config_request_t *request);
  bool (*config_stage_info)(uint8_t stage,
      const motor_protocol_model_profile_t *profile,
      const motor_protocol_config_request_t *request,
      motor_protocol_config_stage_info_t *out);
  bool (*config_encode_stage)(uint8_t stage,
      const motor_protocol_model_profile_t *profile, uint16_t node,
      uint8_t bus_index,
      const motor_protocol_config_request_t *request,
      motor_protocol_tx_frame_t *out);
  // profile 提供参数换算系数；读缓冲用于身份与参数回读，调用方保证事务全程有效。
  // 仅 ADVANCE/COMPLETE 路径可追加；RETRY/FAIL/IGNORE 不得写缓冲，内核不回退载荷。
  motor_protocol_stage_outcome_t (*config_on_response)(
    uint8_t stage, const motor_protocol_model_profile_t *profile,
    const motor_protocol_config_request_t *request,
    const motor_protocol_raw_frame_t *response,
    motor_protocol_read_buffer_t *read_out);

  // 追加扩展能力元数据与可选钩子（置于末尾以保持位置初始化兼容）：
  uint8_t protocol_id;           // 显式线缆协议号（MOTOR_PROTOCOL_ID_*）
  uint32_t adapter_caps;         // MOTOR_PROTOCOL_ADAPTER_CAP_*
  uint32_t sdo_response_id_base; // 改号读回响应基准 CAN ID（CERB=0x580，无则为 0）
  bool (*validate_position_limits)(float min_rad, float max_rad);
} motor_protocol_adapter_t;

// 唯一内置 adapter 注册表，运行时与协议辅助逻辑共用同一列表。
// out_count 为 NULL 时返回 NULL；否则返回静态数组并写入元素数量。
const motor_protocol_adapter_t *const *motor_protocol_adapter_registry(
  size_t *out_count);

// 按适配器能力判运动准入（兼容旧签名 + 全 5 标度槽完整版）。
bool motor_protocol_adapter_allows_motion(
    const motor_protocol_adapter_t *adapter, uint16_t raw_present, uint32_t t_max_raw);
bool motor_protocol_adapter_allows_motion_slots(
    const motor_protocol_adapter_t *adapter, uint16_t raw_present,
    const uint32_t dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_COUNT]);
// 按适配器能力判驱动器参数配置准入；运行状态门禁仍由内核检查。
bool motor_protocol_adapter_allows_driver_config(
    const motor_protocol_adapter_t *adapter);

// 单一设备参数槽位描述符查询（槽位越界返回 NULL）。
const motor_protocol_param_slot_spec_t *motor_protocol_param_slot_spec(uint8_t slot);

static inline float motor_protocol_param_slot_raw_scale(uint8_t slot) {
  const motor_protocol_param_slot_spec_t *spec = motor_protocol_param_slot_spec(slot);
  return spec != NULL ? spec->raw_to_si_scale : 1.0f;
}

// 按已注册 adapter 探测一段 P1 逻辑帧。返回 1 表示原样输出 frames[0]，
// 返回 2..N 表示 adapter 已编码出一个聚合物理帧；参数无效返回 0。
size_t motor_protocol_aggregate_p1_frames(
  const motor_protocol_tx_frame_t *frames, size_t available,
  motor_protocol_tx_frame_t *out);
size_t motor_protocol_p1_batch_max(void);

// 节点号合法性（vaxor ID 算术函数不校验范围，入口统一在此把关）。
static inline bool motor_protocol_adapter_valid_node(
    const motor_protocol_adapter_t *adapter, uint16_t node) {
  return adapter != NULL && node >= adapter->node_id_min &&
         node <= adapter->node_id_max;
}

// ===========================================================================
// CERB：内置 adapter 实例与设备侧限值换算辅助
// ===========================================================================
extern const motor_protocol_adapter_t motor_protocol_cerb_adapter;

// 0x2538 限值换算系数（关节侧 N·m/A）：优先规格书峰值扭矩/电流比，
// 缺字段时回退 Kt×减速比×效率。反馈扭矩估计始终使用 Kt 链，两者不可混用。
static inline float motor_protocol_profile_limit_nm_per_amp(
    const motor_protocol_model_profile_t *profile) {
  if (profile == NULL) {
    return 0.0f;
  }
  if (profile->peak_torque_nm > 0.0f && profile->peak_current_amp > 0.0f) {
    return profile->peak_torque_nm / profile->peak_current_amp;
  }
  return profile->torque_constant_nm_per_amp * profile->gear_ratio *
         profile->gear_efficiency;
}

// ===========================================================================
// VAXOR：内置 adapter 实例
// ===========================================================================
// 新增协议家族 = 新增一个实例，内核零改动。
extern const motor_protocol_adapter_t motor_protocol_vaxor_adapter;

#ifdef __cplusplus
}
#endif

#endif // MOTOR_PROTOCOL_ADAPTER_H
