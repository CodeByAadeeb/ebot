#ifndef MY_FUNCTIONS_H
#define MY_FUNCTIONS_H
#include <Arduino.h>
#include "driver/pcnt.h"
#include <Wire.h>
#include <cmath>
#include <ESP32Servo.h>

// --- Hardware Configuration ---
#define LEFT_ENCODER_A_PIN  4
#define LEFT_ENCODER_B_PIN  5
#define RIGHT_ENCODER_A_PIN 7   // Dead channel A (unused for counting)
#define RIGHT_ENCODER_B_PIN 14  // Working single-channel B for right encoder
#define SERVO_PIN 17
#define ServoArraySize 37 // 19 for 10 steps, 181 for 1 step, 37 for 5 step

// --- Motor IN Pins from MCU 1 (IN1..IN4) ---
#define MOTOR_IN1_PIN 10
#define MOTOR_IN2_PIN 11
#define MOTOR_IN3_PIN 12
#define MOTOR_IN4_PIN 13

// --- Robot Constants ---
extern const float WHEEL_DIAMETER_MM;
extern const float TRACK_WIDTH_MM;

// --- Calculated Constants ---
extern const float MOTOR_DATASHEET_CPR;
extern const float TICKS_PER_REVOLUTION;
extern const float RIGHT_TICKS_PER_REVOLUTION;
extern const float DISTANCE_PER_TICK;
extern const int8_t LEFT_ENCODER_SIGN;

// --- Tracking Variables ---
extern int16_t prev_ticks_left;
extern int16_t prev_ticks_right;
extern int32_t left_signed_ticks;
extern int32_t right_signed_ticks;
extern float total_distance;
extern float current_angle;
extern float robot_x;
extern float robot_y;

// --- Timing ---
extern unsigned long last_loop_time;
extern const unsigned long LOOP_INTERVAL_MS;

// --- Servo ---
extern const int MIN_ANGLE;     // Semicircle start angle
extern const int MAX_ANGLE;   // Semicircle end angle
extern const int STEP_DELAY;
extern float current_servo_angle;
extern bool sweepForward;
extern float last_scan_x;
extern float last_scan_y;
extern const float MIN_RESCAN_DISTANCE;
extern const int x_offset;
extern const int y_offset;
extern const int SERVO_STEP_SIZE;
extern const unsigned long SERVO_SETTLE_MS;
extern bool waiting_for_settle;
extern unsigned long servo_step_time;

// --- Sweep Scan Data Array ---
const int SWEEP_SAMPLES = 181; // 0 to 180 degrees inclusive
extern uint16_t sweep_distances[SWEEP_SAMPLES];
extern bool is_sweeping;
extern bool perm_to_scan;
extern uint16_t scan_array[ServoArraySize];
extern unsigned long stationary_since_ms;
extern const unsigned long SCAN_START_DELAY_MS;
extern bool was_moving;

void init_hardware_pcnt(pcnt_unit_t unit, int gpio_a, int gpio_b);
void init_right_single_channel_pcnt(pcnt_unit_t unit, int gpio_b);
void init_motor_dir_input_pins();
int8_t get_right_motor_direction();
void update_left_encoder_signed(int32_t &t_signed_out, int16_t &delta_signed_out);
void update_right_encoder_signed(int32_t &t_signed_out, int16_t &delta_signed_out);
void reset_left_encoder_tracking();
void reset_right_encoder_tracking();

#endif // MY_FUNCTIONS_H