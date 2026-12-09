// 传感器任务：延时启动加热，按 BMI088 DRDY 采样并更新姿态与温控。

#include "sensor_task.h"

#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <atomic>
#include <math.h>

#include "board_irq.h"
#include "fault_record.h"
#include "imu.h"
#include "heater.h"
#include "imu_snapshot.h"
#include "time_utils.h"

// 栈 512 字（2KB），优先级低于 motor_rt，避免抢占 1ms 控制节拍。
static const uint32_t kSensorTaskStack = 512;
static const UBaseType_t kSensorTaskPrio = 2;
static const uint16_t kSensorStartDelayMs = 500;
static const uint16_t kImuInitRetryMs = 1000;
static const uint16_t kDrdyTimeoutMs = 100;
static const uint8_t kMaxReadFailures = 10;
static const uint8_t kCommRecoverySamples = 5U;
static const uint8_t kHeaterDivider = 4U;
static const uint16_t kHeaterRunawayCcr = 400U;
static const uint32_t kHeaterRunawayWindowMs = 30000U;
static const float kHeaterHardShutdownTempC = 55.0f;
static const float kHeaterMinValidTempC = -20.0f;

// BMI088 驱动的延时钩子：lib/board 不依赖 Arduino/FreeRTOS，由应用层注入。
extern "C" void bmi088_platform_delay_ms(uint16_t ms) {
  if (ms > 0U) {
    vTaskDelay(pdMS_TO_TICKS(ms));  // 让出 CPU，交给其他任务
  }
}

extern "C" void bmi088_platform_delay_us(uint16_t us) {
  delayMicroseconds(us);  // 自旋延时，不依赖 SysTick
}


static StackType_t g_sensor_task_stack[kSensorTaskStack]
    __attribute__((section(".dtcm_noinit"), aligned(8)));
static StaticTask_t g_sensor_task_tcb;
static StaticSemaphore_t g_imu_sem_buf;
static SemaphoreHandle_t g_imu_sem = nullptr;
static imu_snapshot_t g_imu_snapshot = {};
static bool g_drdy_attached = false;
static heater_pid_state_t g_heater_pid = {};
static std::atomic<uint32_t> g_drdy_tick_ms{0U};
static bool g_status_imu_ready = false;
static bool g_status_gyro_calibrated = false;
static float g_status_gyro_bias_rad_s[3] = {0.0f, 0.0f, 0.0f};

static void accel_isr() {
  g_drdy_tick_ms.store(HAL_GetTick(), std::memory_order_release);
  BaseType_t higher_priority_task_woken = pdFALSE;
  xSemaphoreGiveFromISR(g_imu_sem, &higher_priority_task_woken);
  portYIELD_FROM_ISR(higher_priority_task_woken);
}

static void sensor_task_fn(void *arg) {
  (void)arg;
  ram_d1_heap_forbid_task(xTaskGetCurrentTaskHandle());

  // 延时 500ms 后启动加热 PWM。
  vTaskDelay(pdMS_TO_TICKS(kSensorStartDelayMs));
  heater_init();

  // 初始化失败不阻塞电机域：每秒单次重试并让出调度机会。
  while (!imu_try_init()) {
    heater_set_duty(0U);
    vTaskDelay(pdMS_TO_TICKS(kImuInitRetryMs));
  }

  // 仅在首次成功后挂 EXTI，重试不会重复注册中断。
  // 注意顺序：stm32duino 的 attachInterrupt() 会重写 EXTI 通道优先级，
  // 必须在挂中断之后再设 NVIC 优先级，才能保证低于 BOARD_ISR_SYSCALL_THRESHOLD。
  if (!g_drdy_attached) {
    attachInterrupt(PE10, accel_isr, FALLING);
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, BOARD_ISR_SYSCALL_THRESHOLD + 1U, 0U);
    g_drdy_attached = true;
  }

  uint8_t consecutive_failures = 0U;
  uint8_t valid_recovery_samples = 0U;
  bool runaway_tracking = false;
  uint32_t runaway_start_ms = 0U;
  float runaway_start_temp = 0.0f;
  uint32_t prev_sample_tick = 0U;
  bool have_prev_tick = false;
  uint8_t heater_div = 0U;
  while (1) {
    if (xSemaphoreTake(g_imu_sem, pdMS_TO_TICKS(kDrdyTimeoutMs)) != pdTRUE) {
      // DRDY 超时属于瞬态通信故障：可被 5 帧有效采样恢复。
      heater_latch_comm_fault();
      heater_set_duty(0U);
      heater_pid_reset(&g_heater_pid);
      heater_note_alive(millis(), false);
      valid_recovery_samples = 0U;
      runaway_tracking = false;
      have_prev_tick = false;
      heater_div = 0U;
      taskENTER_CRITICAL();
      g_status_imu_ready = false;
      g_status_gyro_calibrated = false;
      g_status_gyro_bias_rad_s[0] = 0.0f;
      g_status_gyro_bias_rad_s[1] = 0.0f;
      g_status_gyro_bias_rad_s[2] = 0.0f;
      taskEXIT_CRITICAL();
      while (!imu_try_init()) {
        heater_set_duty(0U);
        vTaskDelay(pdMS_TO_TICKS(kImuInitRetryMs));
      }
      consecutive_failures = 0U;
      continue;
    }
    if (imu_ready()) {
      const uint32_t sample_tick = g_drdy_tick_ms.load(std::memory_order_acquire);
      uint64_t sample_epoch = 0;
      const bool clock_valid = time_sample_epoch(sample_tick, &sample_epoch);
      float dt_s = 0.0025f;
      if (have_prev_tick) {
        const uint32_t delta_ms = (uint32_t)(sample_tick - prev_sample_tick);
        // 400Hz 标称 2.5ms：正常 SysTick 量化是 2/3ms；丢 1 拍 DRDY 为 5ms。
        // 阈值取 4ms 才能覆盖“单帧丢失”，否则 5ms 也会被当成 2.5ms 积分。
        if (delta_ms >= 4U) {
          dt_s = static_cast<float>(delta_ms) * 0.001f;
        }
      }
      prev_sample_tick = sample_tick;
      have_prev_tick = true;
      if (!imu_update_dt(dt_s)) {
        // SPI 读失败/帧校验失败属于瞬态通信故障：可恢复，不升级为永久锁存。
        heater_latch_comm_fault();
        heater_set_duty(0U);
        heater_pid_reset(&g_heater_pid);
        heater_note_alive(sample_tick, false);
        valid_recovery_samples = 0U;
        runaway_tracking = false;
        if (++consecutive_failures >= kMaxReadFailures) {
          have_prev_tick = false;
          heater_div = 0U;
          taskENTER_CRITICAL();
          g_status_imu_ready = false;
          g_status_gyro_calibrated = false;
          g_status_gyro_bias_rad_s[0] = 0.0f;
          g_status_gyro_bias_rad_s[1] = 0.0f;
          g_status_gyro_bias_rad_s[2] = 0.0f;
          taskEXIT_CRITICAL();
          while (!imu_try_init()) {
            heater_set_duty(0U);
            vTaskDelay(pdMS_TO_TICKS(kImuInitRetryMs));
          }
          consecutive_failures = 0U;
        }
        continue;
      }
      consecutive_failures = 0U;
      // 写非活动缓冲不影响 ROS 读取；只在切换索引/序号时关闭中断。
      imu_data_t *next = imu_snapshot_begin_write(&g_imu_snapshot);
      imu_get_data(next);
      float bias_rad_s[3] = {0.0f, 0.0f, 0.0f};
      imu_get_gyro_bias_rad_s(bias_rad_s);
      const bool gyro_cal = imu_gyro_calibrated();
      taskENTER_CRITICAL();
      // BMI088_read 每次成功更新都会实际读取温度寄存器，独立记录读取序号。
      imu_snapshot_publish_timed(&g_imu_snapshot, sample_tick, sample_epoch,
          clock_valid, true);
      g_status_imu_ready = true;
      g_status_gyro_calibrated = gyro_cal;
      g_status_gyro_bias_rad_s[0] = bias_rad_s[0];
      g_status_gyro_bias_rad_s[1] = bias_rad_s[1];
      g_status_gyro_bias_rad_s[2] = bias_rad_s[2];
      taskEXIT_CRITICAL();
      // 每个 400Hz 有效样本先检查硬温度阈值，防止四分频间瞬态硬越温漏锁存。
      const float temp_c = next->temp;
      if (!isfinite(temp_c)) {
        heater_latch_comm_fault();
        heater_pid_reset(&g_heater_pid);
        heater_apply_control(0U, sample_tick);
        valid_recovery_samples = 0U;
        runaway_tracking = false;
        continue;
      }
      if (temp_c >= kHeaterHardShutdownTempC || temp_c < kHeaterMinValidTempC) {
        // 硬超温/超低温不可自愈：永久安全锁存，必须现场排查后复位。
        heater_latch_safety_fault();
        heater_pid_reset(&g_heater_pid);
        heater_apply_control(0U, sample_tick);
        runaway_tracking = false;
        continue;
      }
      // 只恢复瞬态通信故障；永久安全故障（热失控/看门狗/硬超温）绝不由
      // 连续有效采样解锁，只能 MCU 复位。
      if (heater_is_comm_fault_latched()) {
        if (++valid_recovery_samples >= kCommRecoverySamples) {
          heater_clear_comm_fault();
          valid_recovery_samples = 0U;
        }
      } else {
        valid_recovery_samples = 0U;
      }
      if (++heater_div >= kHeaterDivider) {
        heater_div = 0U;
        const float ccr_f = heater_pid_update(&g_heater_pid, temp_c);
        uint16_t ccr = static_cast<uint16_t>(ccr_f);
        if (ccr >= kHeaterRunawayCcr) {
          if (!runaway_tracking) {
            runaway_tracking = true;
            runaway_start_ms = sample_tick;
            runaway_start_temp = temp_c;
          } else if ((uint32_t)(sample_tick - runaway_start_ms) >
              kHeaterRunawayWindowMs) {
            if (temp_c <= runaway_start_temp + 0.5f) {
              // 满占空比 30s 仍无升温：热失控，永久安全锁存。
              heater_latch_safety_fault();
              heater_pid_reset(&g_heater_pid);
              ccr = 0U;
            } else {
              runaway_start_ms = sample_tick;
              runaway_start_temp = temp_c;
            }
          }
        } else {
          runaway_tracking = false;
        }
        // 单一临界区内原子写入 CCR4、心跳时刻与 active，无看门狗空窗。
        heater_apply_control(ccr, sample_tick);
      }
    }
  }
}

bool sensor_task_start(void) {
  if (g_imu_sem != nullptr) {
    return true;
  }

  g_imu_sem = xSemaphoreCreateBinaryStatic(&g_imu_sem_buf);
  if (g_imu_sem == nullptr) {
    return false;
  }
  // xSemaphoreCreateBinaryStatic 初始为空；首个 imu_update 必须由 ACC_INT DRDY 唤醒。
  imu_snapshot_init(&g_imu_snapshot);

  // 共享 DMA 控制器资源已由 main 初始化；BMI088 的阻塞 SPI2 配置归
  // lib/board（IMU 驱动）自持，当前不占用 DMA。
  vTaskSuspendAll();
  TaskHandle_t sensor_handle = xTaskCreateStatic(sensor_task_fn, "sensor",
      kSensorTaskStack, nullptr, kSensorTaskPrio,
      g_sensor_task_stack, &g_sensor_task_tcb);
  if (sensor_handle != nullptr) {
    ram_d1_heap_forbid_task(sensor_handle);
  }
  (void)xTaskResumeAll();
  if (sensor_handle == nullptr) {
    g_imu_sem = nullptr;
    return false;
  }
  return true;
}

bool sensor_task_get_imu_sample(imu_data_t *out, sensor_sample_metadata_t *metadata) {
  taskENTER_CRITICAL();
  const bool copied = imu_snapshot_copy_sample(&g_imu_snapshot, out, metadata);
  taskEXIT_CRITICAL();
  return copied;
}
bool sensor_task_get_temperature(float *out, sensor_sample_metadata_t *metadata) {
  taskENTER_CRITICAL();
  const bool copied = imu_snapshot_copy_temperature(&g_imu_snapshot, out, metadata);
  taskEXIT_CRITICAL();
  return copied;
}

void sensor_task_get_imu_status(bool *ready, bool *gyro_calibrated, float gyro_bias_rad_s[3]) {
  taskENTER_CRITICAL();
  if (ready != nullptr) {
    *ready = g_status_imu_ready;
  }
  if (gyro_calibrated != nullptr) {
    *gyro_calibrated = g_status_gyro_calibrated;
  }
  if (gyro_bias_rad_s != nullptr) {
    gyro_bias_rad_s[0] = g_status_gyro_bias_rad_s[0];
    gyro_bias_rad_s[1] = g_status_gyro_bias_rad_s[1];
    gyro_bias_rad_s[2] = g_status_gyro_bias_rad_s[2];
  }
  taskEXIT_CRITICAL();
}

