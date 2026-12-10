// 运行时绑定与帧辅助逻辑共用的协议适配器注册表及参数槽位单一描述表。

#include "motor_protocol_adapter.h"

static const motor_protocol_param_slot_spec_t kParamSlotSpecs[MOTOR_PROTOCOL_PARAM_SLOT_COUNT] = {
  [MOTOR_PROTOCOL_PARAM_SLOT_POS_MIN] = {MOTOR_PROTOCOL_PARAM_SLOT_POS_MIN, 0U, UINT32_MAX, 1.0f, false},
  [MOTOR_PROTOCOL_PARAM_SLOT_POS_MAX] = {MOTOR_PROTOCOL_PARAM_SLOT_POS_MAX, 0U, UINT32_MAX, 1.0f, false},
  [MOTOR_PROTOCOL_PARAM_SLOT_VEL_MAX] = {MOTOR_PROTOCOL_PARAM_SLOT_VEL_MAX, 0U, UINT32_MAX, 1.0f, false},
  [MOTOR_PROTOCOL_PARAM_SLOT_TORQUE_MAX] = {MOTOR_PROTOCOL_PARAM_SLOT_TORQUE_MAX, 0U, UINT32_MAX, 1.0f, false},
  [MOTOR_PROTOCOL_PARAM_SLOT_SAFETY] = {MOTOR_PROTOCOL_PARAM_SLOT_SAFETY, 0U, 1U, 1.0f, true},
  [MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION] = {MOTOR_PROTOCOL_PARAM_SLOT_DIRECTION, 0U, 1U, 1.0f, false},
  [MOTOR_PROTOCOL_PARAM_SLOT_T_MAX] = {MOTOR_PROTOCOL_PARAM_SLOT_T_MAX, 1U, MOTOR_PROTOCOL_CONFIG_T_MAX_RAW_MAX, 1.0f, false},
  [MOTOR_PROTOCOL_PARAM_SLOT_NODE_ID] = {MOTOR_PROTOCOL_PARAM_SLOT_NODE_ID, MOTOR_PROTOCOL_CONFIG_NODE_ID_MIN, MOTOR_PROTOCOL_CONFIG_NODE_ID_MAX, 1.0f, false},
  [MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX] = {MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX, 1U, MOTOR_PROTOCOL_CONFIG_KP_MAX_RAW_MAX, 1.0f, false},
  [MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX] = {MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX, 1U, MOTOR_PROTOCOL_CONFIG_KD_MAX_RAW_MAX, 1.0f, false},
  [MOTOR_PROTOCOL_PARAM_SLOT_P_MAX] = {MOTOR_PROTOCOL_PARAM_SLOT_P_MAX, 1U, MOTOR_PROTOCOL_CONFIG_P_MAX_RAW_MAX, 0.01f, false},
  [MOTOR_PROTOCOL_PARAM_SLOT_V_MAX] = {MOTOR_PROTOCOL_PARAM_SLOT_V_MAX, 1U, MOTOR_PROTOCOL_CONFIG_V_MAX_RAW_MAX, 0.01f, false},
};

const motor_protocol_param_slot_spec_t *motor_protocol_param_slot_spec(uint8_t slot) {
  if (slot >= MOTOR_PROTOCOL_PARAM_SLOT_COUNT) {
    return NULL;
  }
  return &kParamSlotSpecs[slot];
}

static const uint16_t kScaleGatedSlotsMask =
    (uint16_t)((1U << MOTOR_PROTOCOL_PARAM_SLOT_T_MAX) |
               (1U << MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX) |
               (1U << MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX) |
               (1U << MOTOR_PROTOCOL_PARAM_SLOT_P_MAX) |
               (1U << MOTOR_PROTOCOL_PARAM_SLOT_V_MAX));

bool motor_protocol_adapter_allows_motion(
    const motor_protocol_adapter_t *adapter, uint16_t raw_present, uint32_t t_max_raw) {
  if (adapter == NULL ||
      (adapter->adapter_caps & MOTOR_PROTOCOL_ADAPTER_CAP_SCALE_GATED_MOTION) == 0U) {
    return true;
  }
  return (raw_present & kScaleGatedSlotsMask) == kScaleGatedSlotsMask &&
         t_max_raw > 0U;
}

bool motor_protocol_adapter_allows_motion_slots(
    const motor_protocol_adapter_t *adapter, uint16_t raw_present,
    const uint32_t dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_COUNT]) {
  if (adapter == NULL ||
      (adapter->adapter_caps & MOTOR_PROTOCOL_ADAPTER_CAP_SCALE_GATED_MOTION) == 0U) {
    return true;
  }
  if (dev_raw == NULL || (raw_present & kScaleGatedSlotsMask) != kScaleGatedSlotsMask) {
    return false;
  }
  return dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_T_MAX] > 0U &&
         dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KP_MAX] > 0U &&
         dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_KD_MAX] > 0U &&
         dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_P_MAX] > 0U &&
         dev_raw[MOTOR_PROTOCOL_PARAM_SLOT_V_MAX] > 0U;
}

bool motor_protocol_adapter_allows_driver_config(
    const motor_protocol_adapter_t *adapter) {
  return adapter != NULL &&
         (adapter->adapter_caps & MOTOR_PROTOCOL_ADAPTER_CAP_DRIVER_CONFIG) != 0U;
}

static const motor_protocol_adapter_t *const kAdapters[] = {
  &motor_protocol_vaxor_adapter,
  &motor_protocol_cerb_adapter,
};

const motor_protocol_adapter_t *const *motor_protocol_adapter_registry(
    size_t *out_count) {
  if (out_count == NULL) {
    return NULL;
  }
  *out_count = sizeof(kAdapters) / sizeof(kAdapters[0]);
  return kAdapters;
}
