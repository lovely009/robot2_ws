// storage_projection.h 实现：纯 C，只依赖 motor_control 参数类型与 blob 格式。

#include "storage_projection.h"

#include <assert.h>
#include <math.h>
#include <string.h>

// 设备参数对象原值 ↔ 字段/参数对象常量的跨库顺序断言（本模块同时可见两个库的
// 头，放在这里做唯一一处交叉校验；顺序错了会把 mA 当位置限写进记录）。
static_assert(PARAM_DEVICE_SLOT_POS_MIN == MOTOR_PROTOCOL_PARAM_SLOT_POS_MIN);
static_assert(PARAM_DEVICE_SLOT_POS_MAX == MOTOR_PROTOCOL_PARAM_SLOT_POS_MAX);
static_assert(PARAM_DEVICE_SLOT_VEL_LIMIT ==
    MOTOR_PROTOCOL_PARAM_SLOT_VEL_MAX);
static_assert(PARAM_DEVICE_SLOT_TORQUE_LIMIT ==
    MOTOR_PROTOCOL_PARAM_SLOT_TORQUE_MAX);
static_assert(PARAM_DEVICE_SLOT_COUNT == MOTOR_PROTOCOL_PARAM_SLOT_COUNT);
static_assert(PARAM_DEVICE_SLOT_SAFETY == MOTOR_PROTOCOL_PARAM_SLOT_SAFETY);
static_assert(PARAM_DEVICE_SLOT_DIRECTION ==
    MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION);
static_assert(PARAM_DEVICE_SLOT_T_MAX == MOTOR_PROTOCOL_PARAM_SLOT_T_MAX);
static_assert(PARAM_DEVICE_SLOT_NODE_ID == MOTOR_PROTOCOL_PARAM_SLOT_NODE_ID);
static_assert(PARAM_DEVICE_SLOT_KP_MAX == MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX);
static_assert(PARAM_DEVICE_SLOT_KD_MAX == MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX);
static_assert(PARAM_DEVICE_SLOT_P_MAX == MOTOR_PROTOCOL_PARAM_SLOT_P_MAX);
static_assert(PARAM_DEVICE_SLOT_V_MAX == MOTOR_PROTOCOL_PARAM_SLOT_V_MAX);
static_assert(PARAM_STORE_RECORD_COUNT >= MOTOR_CONTROL_MAX_MOTORS,
    "blob 记录数必须覆盖注册表容量");

size_t storage_projection_blob_to_boot(
    const param_store_blob_t *blob, motor_control_stored_params_t *out,
    size_t capacity) {
  if (blob == NULL || (out == NULL && capacity != 0U)) {
    return 0U;
  }
  size_t count = 0U;
  for (uint32_t i = 0; i < PARAM_STORE_RECORD_COUNT; ++i) {
    const param_store_record_t *rec = &blob->records[i];
    if (rec->motor_id == 0U ||
        (rec->present == 0U && rec->device_raw_present == 0U &&
            rec->model_name[0] == '\0') ||
        count >= capacity) {
      continue;
    }
    motor_control_stored_params_t *dst = &out[count++];
    memset(dst, 0, sizeof(*dst));
    dst->motor_id = rec->motor_id;
    const uint32_t kp_kd_mask =
        ((uint32_t)1U << (unsigned)PARAM_FIELD_KP) |
        ((uint32_t)1U << (unsigned)PARAM_FIELD_KD);
    if ((rec->present & kp_kd_mask) == kp_kd_mask &&
        isfinite(rec->kp) && isfinite(rec->kd) &&
        rec->kp >= 0.0f && rec->kd >= 0.0f) {
      dst->has_kp_kd = true;
      dst->kp = rec->kp;
      dst->kd = rec->kd;
    }
    const uint32_t pos_mask =
        ((uint32_t)1U << (unsigned)PARAM_FIELD_POS_MIN) |
        ((uint32_t)1U << (unsigned)PARAM_FIELD_POS_MAX);
    if ((rec->present & pos_mask) == pos_mask &&
        isfinite(rec->pos_min) && isfinite(rec->pos_max) &&
        rec->pos_min < rec->pos_max) {
      dst->has_position_limits = true;
      dst->pos_min_rad = rec->pos_min;
      dst->pos_max_rad = rec->pos_max;
    }
    if ((rec->present & ((uint32_t)1U << (unsigned)PARAM_FIELD_VEL_LIMIT)) != 0U &&
        isfinite(rec->vel_limit) && rec->vel_limit > 0.0f) {
      dst->has_velocity_limit = true;
      dst->velocity_limit_rad_s = rec->vel_limit;
    }
    if ((rec->present & ((uint32_t)1U << (unsigned)PARAM_FIELD_TORQUE_LIMIT)) != 0U &&
        isfinite(rec->torque_limit) && rec->torque_limit > 0.0f) {
      dst->has_torque_limit = true;
      dst->torque_limit_nm = rec->torque_limit;
    }
    // 设备端原值：上电比对的唯一依据（SI 值只用于显示与换算）。
    dst->device_raw_present = (uint16_t)(
        rec->device_raw_present & ((1U << PARAM_DEVICE_SLOT_COUNT) - 1U));
    for (size_t slot = 0; slot < PARAM_DEVICE_SLOT_COUNT; ++slot) {
      dst->device_raw[slot] =
          slot < 8U ? rec->device_raw[slot] : rec->device_raw_ext[slot - 8U];
    }
    if (rec->model_name[0] != '\0') {
      size_t len = 0U;
      while (len + 1U < sizeof(dst->model_name) &&
          len < sizeof(rec->model_name) &&
          rec->model_name[len] != '\0') {
        dst->model_name[len] = rec->model_name[len];
        ++len;
      }
      dst->model_name[len] = '\0';
    }
  }
  return count;
}

bool storage_projection_apply_views_to_blob(
    param_store_blob_t *blob, const motor_control_param_view_t *views,
    size_t count) {
  if (blob == NULL || (views == NULL && count > 0U)) {
    return false;
  }
  for (size_t i = 0U; i < count && i < PARAM_STORE_RECORD_COUNT; ++i) {
    const motor_control_param_view_t *v = &views[i];
    if (v->motor_id == 0U) {
      continue;
    }
    // 清理经 SET_NODE_ID 改号后遗留在旧 motor_id 槽位的孤儿记录，避免旧 ID 被复用时串参数或耗尽 64 槽。
    for (uint32_t slot_idx = 0U; slot_idx < PARAM_STORE_RECORD_COUNT; ++slot_idx) {
      param_store_record_t *rec = &blob->records[slot_idx];
      if (rec->motor_id != v->motor_id &&
          (rec->device_raw_present & (1U << PARAM_DEVICE_SLOT_NODE_ID)) != 0U &&
          rec->device_raw[PARAM_DEVICE_SLOT_NODE_ID] == v->motor_id) {
        memset(rec, 0, sizeof(*rec));
      }
    }
    if (isfinite(v->kp) && isfinite(v->kd) && v->kp >= 0.0f && v->kd >= 0.0f) {
      if (!param_store_blob_set(blob, v->motor_id, PARAM_FIELD_KP, v->kp) ||
          !param_store_blob_set(blob, v->motor_id, PARAM_FIELD_KD, v->kd)) {
        return false;
      }
    }
    const float pos_min =
        ((v->record_raw_present & (1U << PARAM_DEVICE_SLOT_POS_MIN)) != 0U &&
         isfinite(v->record_si[PARAM_DEVICE_SLOT_POS_MIN]))
            ? v->record_si[PARAM_DEVICE_SLOT_POS_MIN]
            : v->pos_min_rad;
    const float pos_max =
        ((v->record_raw_present & (1U << PARAM_DEVICE_SLOT_POS_MAX)) != 0U &&
         isfinite(v->record_si[PARAM_DEVICE_SLOT_POS_MAX]))
            ? v->record_si[PARAM_DEVICE_SLOT_POS_MAX]
            : v->pos_max_rad;
    if (isfinite(pos_min) && isfinite(pos_max) && pos_min < pos_max) {
      if (!param_store_blob_set(blob, v->motor_id, PARAM_FIELD_POS_MIN, pos_min) ||
          !param_store_blob_set(blob, v->motor_id, PARAM_FIELD_POS_MAX, pos_max)) {
        return false;
      }
    }
    const float vel_limit =
        ((v->record_raw_present & (1U << PARAM_DEVICE_SLOT_VEL_LIMIT)) != 0U &&
         isfinite(v->record_si[PARAM_DEVICE_SLOT_VEL_LIMIT]))
            ? v->record_si[PARAM_DEVICE_SLOT_VEL_LIMIT]
            : v->velocity_limit_rad_s;
    if (isfinite(vel_limit) && vel_limit > 0.0f) {
      if (!param_store_blob_set(
              blob, v->motor_id, PARAM_FIELD_VEL_LIMIT, vel_limit)) {
        return false;
      }
    }
    const float torque_limit =
        ((v->record_raw_present & (1U << PARAM_DEVICE_SLOT_TORQUE_LIMIT)) != 0U &&
         isfinite(v->record_si[PARAM_DEVICE_SLOT_TORQUE_LIMIT]))
            ? v->record_si[PARAM_DEVICE_SLOT_TORQUE_LIMIT]
            : v->torque_limit_nm;
    if (isfinite(torque_limit) && torque_limit > 0.0f) {
      if (!param_store_blob_set(
              blob, v->motor_id, PARAM_FIELD_TORQUE_LIMIT, torque_limit)) {
        return false;
      }
    }
    for (uint8_t slot = 0U; slot < PARAM_DEVICE_SLOT_COUNT; ++slot) {
      if ((v->record_raw_present & (1U << slot)) != 0U) {
        if (!param_store_blob_set_device_raw(blob, v->motor_id,
                (param_device_slot_t)slot, v->record_raw[slot])) {
          return false;
        }
      }
    }
    if (v->model_name[0] != '\0') {
      if (!param_store_blob_set_model_name(blob, v->motor_id, v->model_name)) {
        return false;
      }
    }
  }
  return true;
}
