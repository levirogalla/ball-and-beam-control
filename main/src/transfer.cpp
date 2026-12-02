#include "transfer.h"

#define ANGLE_SLOPE -3.66300473e-04f
#define ANGLE_INTERCEPT 1.79615437f

#define DISTANCE_SLOPE 0.0000244644f
#define DISTANCE_INTERCEPT 0.0052480995f

#define MOTOR_CONTROLLER_FIRST_ORDER_F0 -1.987525f
#define MOTOR_CONTROLLER_FIRST_ORDER_F1 2.012475f
#define MOTOR_CONTROLLER_FIRST_ORDER_G0 4.8363f
#define MOTOR_CONTROLLER_FIRST_ORDER_G1 -4.9717f

#define DISTANCE_CONTROLLER_FIRST_ORDER_F0 -0.9987508f
#define DISTANCE_CONTROLLER_FIRST_ORDER_F1 1.0f
#define DISTANCE_CONTROLLER_FIRST_ORDER_G0 6.995016f
#define DISTANCE_CONTROLLER_FIRST_ORDER_G1 -6.99624f

#define LPF_FIRST_ORDER_F0 -3059.0f
#define LPF_FIRST_ORDER_F1 3061.0f
#define LPF_FIRST_ORDER_G0 1.0f
#define LPF_FIRST_ORDER_G1 1.0f

#define CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_F0 0.96612477f
#define CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_F1 -1.9658257f
#define CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_F2 1.0f
#define CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_G0 3.0121887f
#define CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_G1 -0.0013367403f
#define CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_G2 -3.0135254f

#define CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_F0 0.99455737f
#define CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_F1 -1.9945461f
#define CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_F2 1.0f
#define CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_G0 0.049215889f
#define CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_G1 -9.3236568e-06f
#define CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_G2 -0.049225212f

#define CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_F0 0.91725631f
#define CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_F1 -1.9154664f
#define CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_F2 1.0f
#define CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_G0 26.122544f
#define CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_G1 -0.018876159f
#define CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_G2 -26.14142f

float pot_angle_raw_to_rad(int v)
{
  return (float)v * ANGLE_SLOPE + ANGLE_INTERCEPT;
}

float sense_distance_raw_to_m(int v)
{
  return (float)v * DISTANCE_SLOPE + DISTANCE_INTERCEPT;
}

float motor_controller_theta_to_volt_0(float theta_target, float theta)
{
  float err = theta_target - theta;
  return err * MOTOR_CONTROLLER_KP;
}

float motor_controller_theta_to_volt_1(float theta_target, float theta,
                                       float *previous_state)
{
  float err = theta_target - theta;
  float state = err - (MOTOR_CONTROLLER_FIRST_ORDER_F0 /
                       MOTOR_CONTROLLER_FIRST_ORDER_F1) *
                          *previous_state;
  float u =
      (MOTOR_CONTROLLER_FIRST_ORDER_G1 / MOTOR_CONTROLLER_FIRST_ORDER_F1) *
          state +
      (MOTOR_CONTROLLER_FIRST_ORDER_G0 / MOTOR_CONTROLLER_FIRST_ORDER_F1) *
          *previous_state;
  *previous_state = state;
  return u;
}

float ball_controller_position_to_motor_angle(float dist_target, float dist,
                                              float *previous_state)
{
  float err = dist_target - dist;
  float state = err - (DISTANCE_CONTROLLER_FIRST_ORDER_F0 /
                       DISTANCE_CONTROLLER_FIRST_ORDER_F1) *
                          *previous_state;
  float u = (DISTANCE_CONTROLLER_FIRST_ORDER_G1 /
             DISTANCE_CONTROLLER_FIRST_ORDER_F1) *
                state +
            (DISTANCE_CONTROLLER_FIRST_ORDER_G0 /
             DISTANCE_CONTROLLER_FIRST_ORDER_F1) *
                *previous_state;
  *previous_state = state;
  return u;
}

static float input_lowpass_filter(float in, float *previous_state)
{
  float state =
      in - (LPF_FIRST_ORDER_F0 / LPF_FIRST_ORDER_F1) * *previous_state;
  float u = (LPF_FIRST_ORDER_G1 / LPF_FIRST_ORDER_F1) * state +
            (LPF_FIRST_ORDER_G0 / LPF_FIRST_ORDER_F1) * *previous_state;
  *previous_state = state;
  return u;
}

// With lowpass
float custom_ball_controller_position_to_motor_angle(float dist_target,
                                                     float dist,
                                                     float *previous_state0,
                                                     float *previous_state1,
                                                     float *previous_state2)
{
  float dist_target_filt = input_lowpass_filter(dist_target, previous_state2);
  float err = dist_target_filt - dist;
  /* previous_state[0] = state[k-1], previous_state[1] = state[k-2] */
  float state = err -
                (CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_F1 /
                 CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_F2) *
                    *previous_state0 -
                (CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_F0 /
                 CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_F2) *
                    *previous_state1;
  float u = (CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_G2 /
             CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_F2) *
                state +
            (CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_G1 /
             CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_F2) *
                *previous_state0 +
            (CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_G0 /
             CUSTOM_DISTANCE_CONTROLLER_SECOND_ORDER_F2) *
                *previous_state1;
  *previous_state1 = *previous_state0;
  *previous_state0 = state;
  return u;
}

// No lowpass
float custom_ball_controller_position_to_motor_angle2(float dist_target,
                                                      float dist,
                                                      float *previous_state0,
                                                      float *previous_state1) {
  float err = dist_target - dist;
  /* *previous_state0 = state[k-1], *previous_state1 = state[k-2] */
  float state = err -
                (CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_F1 /
                 CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_F2) *
                    *previous_state0 -
                (CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_F0 /
                 CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_F2) *
                    *previous_state1;
  float u = (CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_G2 /
             CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_F2) *
                state +
            (CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_G1 /
             CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_F2) *
                *previous_state0 +
            (CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_G0 /
             CUSTOM_DISTANCE_CONTROLLER2_SECOND_ORDER_F2) *
                *previous_state1;
  *previous_state1 = *previous_state0;
  *previous_state0 = state;
  return u;
}

// No lowpass, derived with lowpass
float custom_ball_controller_position_to_motor_angle3(float dist_target,
                                                      float dist,
                                                      float *previous_state0,
                                                      float *previous_state1) {
  float err = dist_target - dist;
  /* *previous_state0 = state[k-1], *previous_state1 = state[k-2] */
  float state = err -
                (CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_F1 /
                 CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_F2) *
                    *previous_state0 -
                (CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_F0 /
                 CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_F2) *
                    *previous_state1;
  float u = (CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_G2 /
             CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_F2) *
                state +
            (CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_G1 /
             CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_F2) *
                *previous_state0 +
            (CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_G0 /
             CUSTOM_DISTANCE_CONTROLLER3_SECOND_ORDER_F2) *
                *previous_state1;
  *previous_state1 = *previous_state0;
  *previous_state0 = state;
  return u;
}

static bool s_enable_motor_control = false;
static bool s_enable_ball_control = false;
void motor_controller_enable(bool enable) { s_enable_motor_control = enable; }
bool motor_controller_enabled() { return s_enable_motor_control; }
void ball_controller_enable(bool enable) { s_enable_ball_control = enable; }
bool ball_controller_enabled() { return s_enable_ball_control; }
