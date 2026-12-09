#include "my_functions.h"

/***********************************************************
 * Robot & Encoder Constants
 */
const float WHEEL_DIAMETER_MM = 68.0;
const float TRACK_WIDTH_MM    = 317.0;

// --- Calculated Constants ---
const float MOTOR_DATASHEET_CPR        = 4680.0;
const float TICKS_PER_REVOLUTION       = MOTOR_DATASHEET_CPR / 2.0; // 2340.0
const float RIGHT_TICKS_PER_REVOLUTION = MOTOR_DATASHEET_CPR / 2.0; // 2340.0
const float DISTANCE_PER_TICK          = (M_PI * WHEEL_DIAMETER_MM) / TICKS_PER_REVOLUTION;
const int8_t LEFT_ENCODER_SIGN         = -1;

// --- Tracking Variables ---
int16_t prev_ticks_left  = 0;
int16_t prev_ticks_right = 0;
int32_t left_signed_ticks  = 0;
int32_t right_signed_ticks = 0;

static int16_t last_raw_left_pcnt  = 0;
static int16_t last_raw_right_pcnt = 0;
static int8_t last_nonzero_dir     = 1;

float total_distance = 0.0;
float current_angle  = 0.0;
float robot_x = 0.0;
float robot_y = 0.0;

// --- Servo ---
const int MIN_ANGLE = 0;     // Semicircle start angle
const int MAX_ANGLE = 180;   // Semicircle end angle
const int STEP_DELAY = 15;
float current_servo_angle = 0.0;
bool sweepForward = true;
float last_scan_x = 0.0;
float last_scan_y = 0.0;
const float MIN_RESCAN_DISTANCE = 150.0;  // mm — tune this
const int x_offset = 54.0;
const int y_offset = 0;
const int SERVO_STEP_SIZE = 5;
const unsigned long SERVO_SETTLE_MS = 70;
bool waiting_for_settle = false;
unsigned long servo_step_time = 0;

// --- Sweep Scan Data Array ---
uint16_t sweep_distances[SWEEP_SAMPLES];
bool is_sweeping = false;
bool perm_to_scan = true;
uint16_t scan_array[ServoArraySize] = {0};
unsigned long stationary_since_ms = 0;
const unsigned long SCAN_START_DELAY_MS = 1200;
bool was_moving = false;

/***********************************************************
 * PCNT init (Full Quadrature for Left Encoder)
 */
void init_hardware_pcnt(pcnt_unit_t unit, int gpio_a, int gpio_b) {
  pinMode(gpio_a, INPUT_PULLUP);
  pinMode(gpio_b, INPUT_PULLUP);

  pcnt_config_t cfg = {
    .pulse_gpio_num = gpio_a,
    .ctrl_gpio_num  = gpio_b,
    .lctrl_mode     = PCNT_MODE_REVERSE,
    .hctrl_mode     = PCNT_MODE_KEEP,
    .pos_mode       = PCNT_COUNT_INC,
    .neg_mode       = PCNT_COUNT_DEC,
    .counter_h_lim  = 32767,
    .counter_l_lim  = -32768,
    .unit           = unit,
    .channel        = PCNT_CHANNEL_0,
  };
  pcnt_unit_config(&cfg);
  pcnt_set_filter_value(unit, 100);
  pcnt_filter_enable(unit);
  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);

  last_raw_left_pcnt = 0;
  left_signed_ticks = 0;
}

/***********************************************************
 * PCNT init (Single-Channel B for Right Encoder)
 */
void init_right_single_channel_pcnt(pcnt_unit_t unit, int gpio_b) {
  pinMode(gpio_b, INPUT_PULLUP);

  pcnt_config_t cfg = {
    .pulse_gpio_num = gpio_b,
    .ctrl_gpio_num  = PCNT_PIN_NOT_USED,
    .lctrl_mode     = PCNT_MODE_KEEP,
    .hctrl_mode     = PCNT_MODE_KEEP,
    .pos_mode       = PCNT_COUNT_INC,
    .neg_mode       = PCNT_COUNT_INC,
    .counter_h_lim  = 32767,
    .counter_l_lim  = -32768,
    .unit           = unit,
    .channel        = PCNT_CHANNEL_0,
  };
  pcnt_unit_config(&cfg);
  pcnt_set_filter_value(unit, 100);
  pcnt_filter_enable(unit);
  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);

  last_raw_right_pcnt = 0;
  right_signed_ticks = 0;
}

/***********************************************************
 * Motor Direction Input Pins from MCU 1 (Pins 10, 11, 12, 13)
 */
void init_motor_dir_input_pins() {
  pinMode(MOTOR_IN1_PIN, INPUT);
  pinMode(MOTOR_IN2_PIN, INPUT);
  pinMode(MOTOR_IN3_PIN, INPUT);
  pinMode(MOTOR_IN4_PIN, INPUT);
}

int8_t get_right_motor_direction() {
  int in3_high_count = 0;
  int in4_high_count = 0;

  for (int i = 0; i < 20; i++) {
    if (digitalRead(MOTOR_IN3_PIN) == HIGH) in3_high_count++;
    if (digitalRead(MOTOR_IN4_PIN) == HIGH) in4_high_count++;
    delayMicroseconds(200);
  }

  if (in3_high_count > 0 && in4_high_count == 0) {
    last_nonzero_dir = -1;
    return -1;
  } else if (in4_high_count > 0 && in3_high_count == 0) {
    last_nonzero_dir = 1;
    return 1;
  }
  return last_nonzero_dir;
}
static const int16_t MAX_TICKS_PER_PERIOD = 5000;

void update_left_encoder_signed(int32_t &current_signed_out, int16_t &delta_signed_out) {
  int16_t raw_pcnt = 0;
  pcnt_get_counter_value(PCNT_UNIT_0, &raw_pcnt);

  int16_t raw_delta = static_cast<int16_t>(raw_pcnt - last_raw_left_pcnt);
  last_raw_left_pcnt = raw_pcnt;

  if (std::abs(raw_delta) > MAX_TICKS_PER_PERIOD) {
    raw_delta = 0;
  }

  int32_t signed_delta = static_cast<int32_t>(raw_delta) * static_cast<int32_t>(LEFT_ENCODER_SIGN);
  left_signed_ticks += signed_delta;

  current_signed_out = left_signed_ticks;
  delta_signed_out = static_cast<int16_t>(signed_delta);
}

void update_right_encoder_signed(int32_t &current_signed_out, int16_t &delta_signed_out) {
  int16_t raw_pcnt = 0;
  pcnt_get_counter_value(PCNT_UNIT_1, &raw_pcnt);

  int16_t raw_delta = static_cast<int16_t>(raw_pcnt - last_raw_right_pcnt);
  last_raw_right_pcnt = raw_pcnt;

  if (std::abs(raw_delta) > MAX_TICKS_PER_PERIOD) {
    raw_delta = 0;
  }

  int8_t dir = get_right_motor_direction();
  int32_t signed_delta = static_cast<int32_t>(raw_delta) * static_cast<int32_t>(dir);

  right_signed_ticks += signed_delta;
  current_signed_out = right_signed_ticks;
  delta_signed_out = static_cast<int16_t>(signed_delta);
}

void reset_left_encoder_tracking() {
  pcnt_counter_clear(PCNT_UNIT_0);
  last_raw_left_pcnt = 0;
  left_signed_ticks = 0;
}

void reset_right_encoder_tracking() {
  pcnt_counter_clear(PCNT_UNIT_1);
  last_raw_right_pcnt = 0;
  right_signed_ticks = 0;
}