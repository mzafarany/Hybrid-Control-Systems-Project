/*
 * File: Furuta_Pendulum_Control_fixed_data.c
 *
 * Code generated for Simulink model 'Furuta_Pendulum_Control_fixed'.
 *
 * Model version                  : 1.14
 * Simulink Coder version         : 24.2 (R2024b) 21-Jun-2024
 * C/C++ source code generated on : Thu Dec 17 23:23:55 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "Furuta_Pendulum_Control_fixed.h"

/* Block parameters (default storage) */
P_Furuta_Pendulum_Control_fix_T Furuta_Pendulum_Control_fixed_P = {
  /* Variable: K_lqr_hw
   * Referenced by: '<S1>/Gain'
   */
  { -1.5, 32.0, -1.2, 1.1 },

  /* Variable: K_pid_hw
   * Referenced by: '<S1>/PID_state_feedback'
   */
  { -1.0, 26.0, -1.0, 1.0, -0.4 },

  /* Variable: K_pp_hw
   * Referenced by: '<S1>/Gain1'
   */
  { -0.9, 25.0, -1.0, 1.0 },

  /* Variable: M22
   * Referenced by: '<S1>/MATLAB Function'
   */
  1.3959709999999999E-5,

  /* Variable: V_max
   * Referenced by:
   *   '<Root>/Final_Voltage_Sat'
   *   '<S1>/Voltage_Sat'
   *   '<S3>/Volt_to_PWM'
   *   '<S3>/Comp_Sat'
   */
  10.8,

  /* Variable: V_swing
   * Referenced by: '<S1>/MATLAB Function'
   */
  9.8,

  /* Variable: g
   * Referenced by: '<S1>/MATLAB Function'
   */
  9.81,

  /* Variable: hw_enable
   * Referenced by: '<Root>/Start'
   */
  0.0,

  /* Variable: k_arm_sw
   * Referenced by: '<S1>/MATLAB Function'
   */
  { 2.0, 0.0 },

  /* Variable: k_swing
   * Referenced by: '<S1>/MATLAB Function'
   */
  75000.0,

  /* Variable: l1
   * Referenced by: '<S1>/MATLAB Function'
   */
  0.014039999999999999,

  /* Variable: m1
   * Referenced by: '<S1>/MATLAB Function'
   */
  0.018609999999999998,

  /* Variable: stab_mode
   * Referenced by: '<S1>/Stab_Mode_Select'
   */
  1.0,

  /* Variable: th0_limit
   * Referenced by: '<S1>/Chart'
   */
  4.8869219055841224,

  /* Variable: th1_offset
   * Referenced by: '<S2>/Bias'
   */
  0.0,

  /* Mask Parameter: Theta1_Dot_ICPrevScaledInput
   * Referenced by: '<S12>/UD'
   */
  0.0,

  /* Mask Parameter: Theta0_Dot_ICPrevScaledInput
   * Referenced by: '<S11>/UD'
   */
  0.0,

  /* Mask Parameter: in_stabilization_const
   * Referenced by: '<S8>/Constant'
   */
  3.0,

  /* Expression: 0
   * Referenced by: '<S1>/Safe_Stop_0V'
   */
  0.0,

  /* Expression: 0
   * Referenced by: '<S1>/Idle_0V'
   */
  0.0,

  /* Expression: 0
   * Referenced by: '<S9>/Constant'
   */
  0.0,

  /* Expression: 0
   * Referenced by: '<S10>/Constant'
   */
  0.0,

  /* Expression: 2*pi/(4*600)
   * Referenced by: '<S5>/Counts2Rad_1'
   */
  0.0026179938779914941,

  /* Computed Parameter: TSamp_WtEt
   * Referenced by: '<S12>/TSamp'
   */
  500.0,

  /* Expression: [1-a_vel]
   * Referenced by: '<S5>/Theta1_Dot_LPF'
   */
  0.22223232082821098,

  /* Expression: [1 -a_vel]
   * Referenced by: '<S5>/Theta1_Dot_LPF'
   */
  { 1.0, -0.777767679171789 },

  /* Expression: 0
   * Referenced by: '<S5>/Theta1_Dot_LPF'
   */
  0.0,

  /* Expression: 2*pi/(4*224)
   * Referenced by: '<S4>/Counts2Rad_0'
   */
  0.0070124836017629311,

  /* Computed Parameter: TSamp_WtEt_p
   * Referenced by: '<S11>/TSamp'
   */
  500.0,

  /* Expression: [1-a_vel]
   * Referenced by: '<S4>/Theta0_Dot_LPF'
   */
  0.22223232082821098,

  /* Expression: [1 -a_vel]
   * Referenced by: '<S4>/Theta0_Dot_LPF'
   */
  { 1.0, -0.777767679171789 },

  /* Expression: 0
   * Referenced by: '<S4>/Theta0_Dot_LPF'
   */
  0.0,

  /* Computed Parameter: arm_error_integral_gainval
   * Referenced by: '<S1>/arm_error_integral'
   */
  0.002,

  /* Expression: 0
   * Referenced by: '<S1>/arm_error_integral'
   */
  0.0,

  /* Expression: 1.5
   * Referenced by: '<S1>/arm_error_integral'
   */
  1.5,

  /* Expression: -1.5
   * Referenced by: '<S1>/arm_error_integral'
   */
  -1.5,

  /* Expression: 180/pi
   * Referenced by: '<Root>/Rad2Deg_0'
   */
  57.295779513082323,

  /* Expression: 180/pi
   * Referenced by: '<Root>/Rad2Deg_1'
   */
  57.295779513082323
};

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
