#include "api/Common.h"
#include "src/geeWhiz/geeWhiz.h"
#include "src/motor.h"
#include "src/position.h"
#include "src/transfer.h"
#include <Arduino.h>
#include <cstdint>

#define ISR_PERIOD_US 500

#define USE_CUSTOM_BALL_CONTROLLER 3

// ================== Pins ==================
int MOT_PIN = A0; // motor angle sensor
int BAL_PIN = A1; // ball position sensor

int PWM_PIN = D9; // motor PWM
int DIR_PIN = D8; // direction

typedef enum
{
  APP_STATE_CALCULATE_OVERSHOOT,
  APP_STATE_CALCULATE_STICKTION,
  APP_STATE_SINE_WAVE,
  APP_STATE_SQUARE_WAVE,
  APP_STATE_CHARACTERIZE_BALL_SENSOR,
  APP_STATE_GRAVITY_THING,
  APP_STATE_BALL_CONTROL,
  APP_STATE_ESTOP,
} AppState;

static AppState s_app_state;
uint32_t logging_start_us;

// ================== Setup ==================
void setup()
{

  analogReadResolution(14);
  pinMode(A5, OUTPUT); // A5 can be used to measure cycle time using an oscilloscope by connecting the scope to the Arduino Box Motor Leads
  Serial.begin(115200);

  pot_angle_config(MOT_PIN, 3);
  sense_distance_config(BAL_PIN, 3);
  motor_config(PWM_PIN, DIR_PIN);

  delay(300);

  pot_angle_populate();
  motor_init();
  set_control_interval_us(ISR_PERIOD_US); // 2 kHz

  s_app_state = APP_STATE_BALL_CONTROL;
  logging_start_us = micros();
  Serial.println("initialization complete!");
}

// ================== Loop ==================
uint64_t sample = 0;
void loop()
{
  switch (s_app_state)
  {
  case APP_STATE_CALCULATE_OVERSHOOT:
    motor_controller_enable(true);
    calculate_overshoot(1000);
    break;
  case APP_STATE_CALCULATE_STICKTION:
    motor_controller_enable(false);
    calculate_stiction();
    break;
  case APP_STATE_SINE_WAVE:
    motor_controller_enable(true);
    theta_desired_set(0.7 * calculate_sine_wave(8000, 0.0f));
    break;
  case APP_STATE_SQUARE_WAVE:
    motor_controller_enable(true);
    theta_desired_set(0.7 * calculate_square_wave(2000, 0.5, 0.0f));
    break;
  case APP_STATE_CHARACTERIZE_BALL_SENSOR:
  {
    motor_controller_enable(true);
    float theta =
        0.3 * (0.5 * (calculate_square_wave(13 * 1000, 0.1, 0.0f) + 1) -
               0.5 * (calculate_square_wave(13 * 1000, 0.1, 180.0f) + 1));
    theta_desired_set(theta);
    break;
  }
  case APP_STATE_GRAVITY_THING:
  {
    motor_controller_enable(true);

    uint32_t elapsed_us = micros() - logging_start_us;
    if (elapsed_us < 5e6)
    {
      theta_desired_set(0.0);
    }
    else if (elapsed_us < 15e6)
    {
      theta_desired_set(0.2);
    }
    else if (elapsed_us < 25e6)
    {
      theta_desired_set(-0.2);
    }
    else if (elapsed_us < 35e6)
    {
      theta_desired_set(0.3);
    }
    else if (elapsed_us < 45e6)
    {
      theta_desired_set(-0.3);
    }
    else if (elapsed_us < 55e6)
    {
      theta_desired_set(0.4);
    }
    else if (elapsed_us < 65e6)
    {
      theta_desired_set(-0.4);
    }
    else
    {
      theta_desired_set(0.0);
    }

    break;
  }
  case APP_STATE_BALL_CONTROL:
  {
    // set pos_desired to alternate between 0.10 - 0.25, period 20s
    pos_desired_set(0.175 + 0.075 * calculate_square_wave(20000, 0.5, 0.0f));

    ball_controller_enable(true);
    motor_controller_enable(true);

    break;
  }
  case APP_STATE_ESTOP:
    motor_controller_enable(false);
    theta_desired_set(0.7 * calculate_square_wave(2000, 0.5, 0.0f));
    Serial.println("Estopped");
    delay(200);
    break;
  }

  float angle = pot_angle_read_eng();
  float dist = sense_distance_read_eng();
  Serial.print(sample);
  Serial.print(", ");
  Serial.print(micros() - logging_start_us);
  Serial.print(", ");
  Serial.print(theta_desired_get(), 5);
  Serial.print(", ");
  Serial.print(motor_voltage_get(), 5);
  Serial.print(", ");
  Serial.print(angle, 5);
  Serial.print(", ");
  Serial.print(sense_distance_read_raw());
  Serial.print(", ");
  Serial.print(pos_desired_get(), 5);
  Serial.print(", ");
  Serial.print(dist, 8);
  Serial.print(", ");
  Serial.print(0.24f, 5); // upper low limit
  Serial.print(", ");
  Serial.print(0.26f, 5); // upper high limit
  Serial.print(", ");
  Serial.print(0.106f, 5); // lower high limit
  Serial.print(", ");
  Serial.print(0.094f, 5); // lower low limit
  Serial.print(", ");
  Serial.print(0.32f, 5); // OS high limit
  Serial.print(", ");
  Serial.println(0.032f, 5); // OS low limit
}

// ================== Control ISR ==================
static float controller_init_state = 0;
// // [Alex] I don't know how to make the error and output into
// // one state: @Levi if you could figure that out that'd be dope thx
// static float ball_controller_init_error = 0;
// static float ball_controller_init_output = 0;
#if USE_CUSTOM_BALL_CONTROLLER == 1 || USE_CUSTOM_BALL_CONTROLLER == 2 ||      \
    USE_CUSTOM_BALL_CONTROLLER == 3
static float ball_controller_init_state0 = 0;
static float ball_controller_init_state1 = 0;
static float ball_controller_init_state2 = 0;
#else
static float ball_controller_init_state = 0;
#endif
void interval_control_code(void)
{
  sample++;
  pot_angle_populate();
  sense_distance_populate();
  float angle = pot_angle_read_eng();
  float position = sense_distance_read_eng();

  if (abs(angle) > 0.8)
  {
    motor_voltage_no_stick_set(0);
    motor_controller_enable(false);
    s_app_state = APP_STATE_ESTOP;
  }

  if (ball_controller_enabled())
  {
    float pos_desired = pos_desired_get();

#if USE_CUSTOM_BALL_CONTROLLER == 1
    float angle_desired = custom_ball_controller_position_to_motor_angle(
        pos_desired, position, &ball_controller_init_state0,
        &ball_controller_init_state1, &ball_controller_init_state2);
    theta_desired_set(angle_desired);
#elif USE_CUSTOM_BALL_CONTROLLER == 2
    float angle_desired = custom_ball_controller_position_to_motor_angle2(
        pos_desired, position, &ball_controller_init_state0,
        &ball_controller_init_state1, &ball_controller_init_state2);
    theta_desired_set(angle_desired);
#elif USE_CUSTOM_BALL_CONTROLLER == 3
    float angle_desired = custom_ball_controller_position_to_motor_angle3(
        pos_desired, position, &ball_controller_init_state0,
        &ball_controller_init_state1);
    theta_desired_set(angle_desired);
#else
    float angle_desired = ball_controller_position_to_motor_angle(
        pos_desired, position, &ball_controller_init_state);
    theta_desired_set(angle_desired);
#endif
  }
  if (motor_controller_enabled())
  {
    float theta_desired = theta_desired_saturated_get();
    if (abs(theta_desired) > 0.7) {
      theta_desired = 0.7;
    }
    motor_voltage_no_stick_set(motor_controller_theta_to_volt_1(
        theta_desired, angle, &controller_init_state));
  }
}
