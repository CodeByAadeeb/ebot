#include <Arduino.h>
#include <ArduinoOTA.h>
#include <micro_ros_platformio.h>
#include <rmw_microros/rmw_microros.h>
#include "my_functions.h"
#include "driver/pcnt.h"
#include <Adafruit_VL53L0X.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/joint_state.h>
#include <sensor_msgs/msg/range.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <rosidl_runtime_c/string_functions.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>

static char WIFI_SSID[] = "Redmi 12 5G";
static char WIFI_PASSWORD[] = "aadeeb12";
static const char AGENT_IP[] = "10.64.86.23";
static const uint16_t AGENT_PORT = 8888;
const unsigned int timer_timeout_ms = 100;

static rcl_publisher_t wheel_encoder_pub;
static sensor_msgs__msg__JointState encoder_msg;
static rcl_publisher_t servo_pub;
static sensor_msgs__msg__JointState servo_msg;
static rcl_publisher_t scan_pub;
static sensor_msgs__msg__LaserScan scan_msg;

static rclc_support_t support;
static rcl_allocator_t allocator;
static rcl_node_t node;
static rcl_timer_t timer;
static rclc_executor_t executor;

static bool micro_ros_init_failed = false;
static float last_tof_range_m = INFINITY;
static size_t scan_idx = 0;

Adafruit_VL53L0X lox = Adafruit_VL53L0X();
Servo scannerServo;
static constexpr float SERVO_CENTER_DEG = 90.0f;   // Servo angle that points straight forward (+X)
static constexpr float SERVO_MIN_DEG    = 0.0f;    // Physical servo sweep start
static constexpr float SERVO_MAX_DEG    = 180.0f;  // Physical servo sweep end
static constexpr float SERVO_STEP_DEG   = 2.50f;    // Angular step in degrees
static const bool  SERVO_INVERT_YAW = false;   // Set true if higher servo deg = clockwise (-Z yaw)

// Compute scan span relative to SERVO_CENTER_DEG
static float servo_deg_to_scan_angle_rad(float servo_deg) {
  float rel_deg = servo_deg - SERVO_CENTER_DEG;
  if (SERVO_INVERT_YAW) {
    rel_deg = -rel_deg;
  }
  return rel_deg * (float)(M_PI / 180.0);
}

static const float SCAN_ANGLE_MIN_RAD =
    SERVO_INVERT_YAW ? servo_deg_to_scan_angle_rad(SERVO_MAX_DEG)
                     : servo_deg_to_scan_angle_rad(SERVO_MIN_DEG);

static const float SCAN_ANGLE_MAX_RAD =
    SERVO_INVERT_YAW ? servo_deg_to_scan_angle_rad(SERVO_MIN_DEG)
                     : servo_deg_to_scan_angle_rad(SERVO_MAX_DEG);

static const float SCAN_ANGLE_INC_RAD = SERVO_STEP_DEG * (float)(M_PI / 180.0);

static constexpr size_t SCAN_NUM_READINGS =
    static_cast<size_t>((SERVO_MAX_DEG - SERVO_MIN_DEG) / SERVO_STEP_DEG) + 1;

static float scan_ranges[SCAN_NUM_READINGS];
static bool sweep_ready_to_publish = false;
static bool scan_done_at_stop = false;

#define RCSOFTCHECK(fn) do { \
  rcl_ret_t temp_rc = fn; \
  if ((temp_rc != RCL_RET_OK)) { \
    Serial.printf("Warning at %s:%d (rc=%d)\n", __FILE__, __LINE__, (int)temp_rc); \
  } \
} while (0)

#define RCCHECK(fn) do { \
  rcl_ret_t temp_rc = fn; \
  if ((temp_rc != RCL_RET_OK)) { \
    Serial.printf("Error at %s:%d (rc=%d)\n", __FILE__, __LINE__, (int)temp_rc); \
    micro_ros_init_failed = true; \
  } \
} while (0)

static void fill_synced_stamp(builtin_interfaces__msg__Time & stamp) {
  int64_t now_ns = rmw_uros_epoch_nanos();
  if (now_ns > 0) {
    stamp.sec = (int32_t)(now_ns / 1000000000LL);
    stamp.nanosec = (uint32_t)(now_ns % 1000000000LL);
    return;
  }

  int64_t now_ms = rmw_uros_epoch_millis();
  if (now_ms > 0) {
    stamp.sec = (int32_t)(now_ms / 1000LL);
    stamp.nanosec = (uint32_t)((now_ms % 1000LL) * 1000000LL);
    return;
  }

  // Fallback before time sync completes
  unsigned long ms = millis();
  stamp.sec = (int32_t)(ms / 1000UL);
  stamp.nanosec = (uint32_t)((ms % 1000UL) * 1000000UL);
}

void timer_callback(rcl_timer_t * timer, int64_t last_call_time) {
  (void) last_call_time;
  if (timer != NULL) {
    // Inside timer_callback (runs at 10 Hz)
    static uint8_t sync_ticks = 0;
    if (++sync_ticks >= 50) {
        rmw_uros_sync_session(50);
        sync_ticks = 0;
    }

    int32_t current_ticks_left  = 0;
    int32_t current_ticks_right = 0;
    int16_t delta_left  = 0;
    int16_t delta_right = 0;
    uint16_t distance_mm = 0;

    update_left_encoder_signed(current_ticks_left, delta_left);
    update_right_encoder_signed(current_ticks_right, delta_right);
    int16_t dbg_raw_l = 0, dbg_raw_r = 0;
    pcnt_get_counter_value(PCNT_UNIT_0, &dbg_raw_l);
    pcnt_get_counter_value(PCNT_UNIT_1, &dbg_raw_r);

    Serial.printf(
      "[DBG] ms=%lu | rawL=%d rawR=%d | dL=%d dR=%d | ticksL=%ld ticksR=%ld | posL=%.3f posR=%.3f\n",
      (unsigned long)millis(),
      (int)dbg_raw_l,
      (int)dbg_raw_r,
      (int)delta_left,
      (int)delta_right,
      (long)left_signed_ticks,
      (long)right_signed_ticks,
      encoder_msg.position.data[0],
      encoder_msg.position.data[1]
    );

    rosidl_runtime_c__String__assign(&encoder_msg.name.data[0], "left_wheel_joint");
    rosidl_runtime_c__String__assign(&encoder_msg.name.data[1], "right_wheel_joint");
    fill_synced_stamp(encoder_msg.header.stamp);
    encoder_msg.position.data[0] = ((double)current_ticks_left / TICKS_PER_REVOLUTION) * 2.0 * M_PI;
    encoder_msg.position.data[1] = ((double)current_ticks_right / RIGHT_TICKS_PER_REVOLUTION) * 2.0 * M_PI;
    encoder_msg.velocity.data[0] =
      ((double)delta_left / TICKS_PER_REVOLUTION) * 2.0 * M_PI / (timer_timeout_ms / 1000.0);
    encoder_msg.velocity.data[1] =
      ((double)delta_right / RIGHT_TICKS_PER_REVOLUTION) * 2.0 * M_PI / (timer_timeout_ms / 1000.0);

    rosidl_runtime_c__String__assign(&servo_msg.name.data[0], "vl53l0x_joint");
    fill_synced_stamp(servo_msg.header.stamp);
    servo_msg.position.data[0] = (double)(current_servo_angle * (M_PI / 180.0));
    RCSOFTCHECK(rcl_publish(&servo_pub, &servo_msg, NULL));

    RCSOFTCHECK(rcl_publish(&wheel_encoder_pub, &encoder_msg, NULL));
    Serial.printf("Published L pos: %.3f rad | R pos: %.3f rad\n",
                  encoder_msg.position.data[0], encoder_msg.position.data[1]);

    // Rotate the servo for scanning when stationary
    // Unlock single-scan-per-stop when the rover moves; arm once after stopping
    int16_t total_abs_delta = std::abs(delta_left) + std::abs(delta_right);
    if (total_abs_delta > (1.0f / DISTANCE_PER_TICK)) {
      was_moving = true;
      stationary_since_ms = 0;
      perm_to_scan = false;
      scan_done_at_stop = false;
      sweep_ready_to_publish = false;
      waiting_for_settle = false;
    } else {
      if (was_moving) {
        stationary_since_ms = millis();
        was_moving = false;
      }
      if (!scan_done_at_stop && !perm_to_scan) {
        if (stationary_since_ms == 0 ||
            (millis() - stationary_since_ms) >= SCAN_START_DELAY_MS) {
          perm_to_scan = true;
          stationary_since_ms = 0;
          for (size_t i = 0; i < SCAN_NUM_READINGS; ++i) {
            scan_ranges[i] = INFINITY;
          }
        }
      }
    }

    // Step servo, read ToF, and write into the slot corresponding to current_servo_angle
    if (total_abs_delta <= (1.0f / DISTANCE_PER_TICK) && perm_to_scan && !scan_done_at_stop) {
      if (!waiting_for_settle) {
        waiting_for_settle = true;
        servo_step_time = millis();
      } else if (millis() - servo_step_time >= SERVO_SETTLE_MS) {
        if (lox.isRangeComplete()) {

          distance_mm = lox.readRangeResult();

          last_tof_range_m =
              (distance_mm >= 30 && distance_mm <= 2000)
                  ? ((float)distance_mm / 1000.0f)
                  : INFINITY;

          // Calculate the scan array index
          float angle_rad =
              servo_deg_to_scan_angle_rad((float)current_servo_angle);

          long raw_idx = lround(
              (angle_rad - SCAN_ANGLE_MIN_RAD) /
              SCAN_ANGLE_INC_RAD
          );

          if (raw_idx >= 0 &&
              (size_t)raw_idx < SCAN_NUM_READINGS) {

              scan_ranges[(size_t)raw_idx] = last_tof_range_m;
              scan_idx++;
          }

          // Advance only after a successful sensor read
          if (sweepForward) {

              current_servo_angle += SERVO_STEP_DEG;

              if (current_servo_angle >= SERVO_MAX_DEG) {
                  current_servo_angle = SERVO_MAX_DEG;

                  sweepForward = false;
                  perm_to_scan = false;
                  scan_done_at_stop = true;
                  sweep_ready_to_publish = true;
              }

          } else {

              current_servo_angle -= SERVO_STEP_DEG;

              if (current_servo_angle <= SERVO_MIN_DEG) {
                  current_servo_angle = SERVO_MIN_DEG;

                  sweepForward = true;
                  perm_to_scan = false;
                  scan_done_at_stop = true;
                  sweep_ready_to_publish = true;
              }
          }

          scannerServo.write((int)current_servo_angle);

          rosidl_runtime_c__String__assign(
              &servo_msg.name.data[0], "vl53l0x_joint"
          );

          servo_msg.position.data[0] =
              (double)(current_servo_angle * (M_PI / 180.0));

          RCSOFTCHECK(rcl_publish(&servo_pub, &servo_msg, NULL));

          waiting_for_settle = false;
      }

        float angle_rad = servo_deg_to_scan_angle_rad((float)current_servo_angle);
        long raw_idx = lround((angle_rad - SCAN_ANGLE_MIN_RAD) / SCAN_ANGLE_INC_RAD);
        if (raw_idx >= 0 && (size_t)raw_idx < SCAN_NUM_READINGS) {
          scan_ranges[(size_t)raw_idx] = last_tof_range_m;
        }

        if (sweepForward) {
          if (current_servo_angle >= SERVO_MAX_DEG - 0.01f) {
            current_servo_angle = SERVO_MAX_DEG;
            sweepForward = false;
            perm_to_scan = false;
            scan_done_at_stop = true;
            sweep_ready_to_publish = true;
          }
          else {
            current_servo_angle = fminf(current_servo_angle + SERVO_STEP_DEG, SERVO_MAX_DEG);
          }
        } else {
          if (current_servo_angle <= SERVO_MIN_DEG) {
            current_servo_angle = SERVO_MIN_DEG;
            sweepForward = true;
            perm_to_scan = false;
            scan_done_at_stop = true;
            sweep_ready_to_publish = true;
          }
          else {
            current_servo_angle = fmaxf(current_servo_angle - SERVO_STEP_DEG, SERVO_MIN_DEG);
          }
        }

        scannerServo.write(current_servo_angle);
        rosidl_runtime_c__String__assign(&servo_msg.name.data[0], "vl53l0x_joint");
        servo_msg.position.data[0] = (double)(current_servo_angle * (M_PI / 180.0));
        RCSOFTCHECK(rcl_publish(&servo_pub, &servo_msg, NULL));

        waiting_for_settle = false;
      }
    }

    // Publish full sweep array once when this stop's sweep finishes
    if (sweep_ready_to_publish) {
      rosidl_runtime_c__String__assign(&scan_msg.header.frame_id, "vl53l0x_1");
      fill_synced_stamp(scan_msg.header.stamp);
      scan_msg.angle_min = SCAN_ANGLE_MIN_RAD;
      scan_msg.angle_max = SCAN_ANGLE_MAX_RAD;
      scan_msg.angle_increment = SCAN_ANGLE_INC_RAD;
      scan_msg.time_increment = 0.0f;
      scan_msg.scan_time = (float)(timer_timeout_ms / 1000.0);
      scan_msg.range_min = 0.03f;
      scan_msg.range_max = 2.0f;
      scan_msg.ranges.data = scan_ranges;
      scan_msg.ranges.size = SCAN_NUM_READINGS;
      scan_msg.ranges.capacity = SCAN_NUM_READINGS;

      RCSOFTCHECK(rcl_publish(&scan_pub, &scan_msg, NULL));
      sweep_ready_to_publish = false;
    }
    Serial.printf(
      "[SCAN] perm=%d wait=%d fwd=%d ang=%.1f tof=%.2f\n",
      (int)perm_to_scan,
      (int)waiting_for_settle,
      (int)sweepForward,
      (double)current_servo_angle,
      (double)last_tof_range_m
    );

    prev_ticks_left  = current_ticks_left;
    prev_ticks_right = current_ticks_right;

    (void)prev_ticks_left;
    (void)prev_ticks_right;
  }
}

void setup() {
  Serial.begin(115200);
  Serial.printf("[BOOT] millis=%lu\n", (unsigned long)millis());
  delay(1000);

  IPAddress agent_ip;
  agent_ip.fromString(AGENT_IP);

  set_microros_wifi_transports(WIFI_SSID, WIFI_PASSWORD, agent_ip, AGENT_PORT);
  delay(2000);

  Serial.print("ESP32 IP Address: ");
  Serial.println(WiFi.localIP());
  ArduinoOTA.begin();

  allocator = rcl_get_default_allocator();

  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  if (micro_ros_init_failed) return;

  rmw_ret_t sync_rc = rmw_uros_sync_session(1000);
  Serial.printf("rmw_uros_sync_session rc=%d | synced=%d | epoch_ms=%lld\n",
                (int)sync_rc,
                (int)rmw_uros_epoch_synchronized(),
                (long long)rmw_uros_epoch_millis());

  RCCHECK(rclc_node_init_default(&node, "esp32_s3_wifi_pub", "", &support));
  if (micro_ros_init_failed) return;

  if (!sensor_msgs__msg__JointState__init(&encoder_msg) ||
      !sensor_msgs__msg__JointState__init(&servo_msg) ||
      !sensor_msgs__msg__LaserScan__init(&scan_msg)) {
    Serial.println("Failed to initialize ROS messages");
    micro_ros_init_failed = true;
    return;
  }
  rosidl_runtime_c__String__Sequence__init(&encoder_msg.name, 2);
  rosidl_runtime_c__double__Sequence__init(&encoder_msg.position, 2);
  rosidl_runtime_c__double__Sequence__init(&encoder_msg.velocity, 2);
  rosidl_runtime_c__String__Sequence__init(&servo_msg.name, 1);
  rosidl_runtime_c__double__Sequence__init(&servo_msg.position, 1);

  RCCHECK(rclc_publisher_init_default(
    &wheel_encoder_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    "/encoders"));
  if (micro_ros_init_failed) return;

  for (size_t i = 0; i < SCAN_NUM_READINGS; ++i) {
    scan_ranges[i] = INFINITY;
  }

  scan_msg.ranges.data = scan_ranges;
  scan_msg.ranges.size = SCAN_NUM_READINGS;
  scan_msg.ranges.capacity = SCAN_NUM_READINGS;

  RCCHECK(rclc_publisher_init_default(
    &scan_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
    "/scan"));
  if (micro_ros_init_failed) return;

  RCCHECK(rclc_publisher_init_default(
    &servo_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    "/servo_angle"));
  if (micro_ros_init_failed) return;

  RCCHECK(rclc_timer_init_default2(
    &timer,
    &support,
    RCL_MS_TO_NS(timer_timeout_ms),
    timer_callback,
    true));
  if (micro_ros_init_failed) return;

  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));

  init_motor_dir_input_pins();
  init_hardware_pcnt(PCNT_UNIT_0, LEFT_ENCODER_A_PIN, LEFT_ENCODER_B_PIN);
  init_right_single_channel_pcnt(PCNT_UNIT_1, RIGHT_ENCODER_B_PIN);

  Wire.begin();

  if (!lox.begin()) {
    Serial.println("VL53L0X failed to start!");
    while (1);
  }
  // 1. Enable Long Range preset (sets 0.1 MCPS signal limit & 18/14 VCSEL pulse periods)
  lox.configSensor(Adafruit_VL53L0X::VL53L0X_SENSE_LONG_RANGE);
  // 2. Increase timing budget from 33ms to 80ms (fits cleanly inside your 100ms timer_callback)
  lox.setMeasurementTimingBudgetMicroSeconds(80000);

  lox.startRangeContinuous();

  ESP32PWM::allocateTimer(3);
  scannerServo.setPeriodHertz(50);
  int ch = scannerServo.attach(SERVO_PIN, 500, 2400);
  Serial.printf("Servo attach() returned channel: %d\n", ch);
  current_servo_angle = MIN_ANGLE;

  scannerServo.write(MIN_ANGLE);
  current_servo_angle = SERVO_MIN_DEG;
  sweepForward = true;
  scannerServo.write(current_servo_angle);
  scan_done_at_stop = false;
  perm_to_scan = true;
  waiting_for_settle = false;
}

void loop() {
  ArduinoOTA.handle();

  if (micro_ros_init_failed) {
    delay(2000);
    return;
  }
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)));
}