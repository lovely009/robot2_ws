#include <cassert>
#include <cmath>
#include <cstring>
#include "storage_projection.h"

int main() {
  param_store_blob_t blob{};
  assert(param_store_blob_reset(&blob, sizeof(blob)));
  assert(param_store_blob_set(&blob, 7, PARAM_FIELD_KP, 30.0f));
  assert(param_store_blob_set(&blob, 7, PARAM_FIELD_KD, 1.0f));
  assert(param_store_blob_set(&blob, 7, PARAM_FIELD_POS_MIN, -1.0f));
  assert(param_store_blob_set(&blob, 7, PARAM_FIELD_POS_MAX, 1.0f));
  assert(param_store_blob_set_device_raw(&blob, 7, PARAM_DEVICE_SLOT_DIRECTION, 1U));
  param_store_blob_finalize(&blob, 9);
  assert(param_store_blob_validate(&blob));
  motor_control_stored_params_t out[2]{};
  assert(storage_projection_blob_to_boot(&blob, out, 2) == 1);
  assert(out[0].motor_id == 7 && out[0].has_kp_kd && out[0].kp == 30.0f);
  assert(out[0].has_position_limits && out[0].pos_min_rad == -1.0f);
  assert(out[0].device_raw_present & (1U << PARAM_DEVICE_SLOT_DIRECTION));
  assert(out[0].device_raw[PARAM_DEVICE_SLOT_DIRECTION] == 1U);
  assert(storage_projection_blob_to_boot(nullptr, out, 2) == 0);
  assert(storage_projection_blob_to_boot(&blob, out, 0) == 0);

  // Hygiene: skip motor_id == 0, reject non-finite/out-of-range floats, mask device_raw_present.
  assert(param_store_blob_reset(&blob, sizeof(blob)));
  blob.records[0].motor_id = 0U;
  blob.records[0].present = (1U << PARAM_FIELD_KP) | (1U << PARAM_FIELD_KD);
  blob.records[0].kp = 1.0f; blob.records[0].kd = 1.0f;
  blob.records[1].motor_id = 8U;
  blob.records[1].present = (1U << PARAM_FIELD_KP) | (1U << PARAM_FIELD_KD) |
                            (1U << PARAM_FIELD_POS_MIN) | (1U << PARAM_FIELD_POS_MAX) |
                            (1U << PARAM_FIELD_VEL_LIMIT) | (1U << PARAM_FIELD_TORQUE_LIMIT);
  blob.records[1].kp = -1.0f; blob.records[1].kd = 1.0f;
  blob.records[1].pos_min = 2.0f; blob.records[1].pos_max = 1.0f;
  blob.records[1].vel_limit = 0.0f;
  blob.records[1].torque_limit = NAN;
  blob.records[1].device_raw_present = 0xFFFFU;
  assert(storage_projection_blob_to_boot(&blob, out, 2) == 1);
  assert(out[0].motor_id == 8U);
  assert(!out[0].has_kp_kd && !out[0].has_position_limits);
  assert(!out[0].has_velocity_limit && !out[0].has_torque_limit);
  assert(out[0].device_raw_present == ((1U << PARAM_DEVICE_SLOT_COUNT) - 1U));

  // Record with only model_name set (no present or device_raw_present bits) projects fallback model_name.
  assert(param_store_blob_reset(&blob, sizeof(blob)));
  assert(param_store_blob_set_model_name(&blob, 28U, "cerb_r48_101"));
  std::memset(out, 0, sizeof(out));
  assert(storage_projection_blob_to_boot(&blob, out, 2) == 1);
  assert(out[0].motor_id == 28U);
  assert(std::strcmp(out[0].model_name, "cerb_r48_101") == 0);

  // SET_NODE_ID rename (1 -> 2) followed by save under motor_id=2 clears stale motor_id=1 orphan.
  assert(param_store_blob_reset(&blob, sizeof(blob)));
  assert(param_store_blob_set_device_raw(&blob, 1U, PARAM_DEVICE_SLOT_DIRECTION, 1U));
  assert(param_store_blob_set_device_raw(&blob, 1U, PARAM_DEVICE_SLOT_NODE_ID, 2U));
  motor_control_param_view_t renamed{};
  renamed.motor_id = 2U;
  renamed.kp = 20.0f;
  renamed.kd = 1.0f;
  renamed.record_raw_present = (1U << PARAM_DEVICE_SLOT_DIRECTION) | (1U << PARAM_DEVICE_SLOT_NODE_ID);
  renamed.record_raw[PARAM_DEVICE_SLOT_DIRECTION] = 1U;
  renamed.record_raw[PARAM_DEVICE_SLOT_NODE_ID] = 2U;
  assert(storage_projection_apply_views_to_blob(&blob, &renamed, 1U));
  std::memset(out, 0, sizeof(out));
  assert(storage_projection_blob_to_boot(&blob, out, 2) == 1);
  assert(out[0].motor_id == 2U);
}
