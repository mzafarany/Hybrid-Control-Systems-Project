/*
 * File: Furuta_Pendulum_Control_fixed.c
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
#include "Furuta_Pendulum_Control_fixed_types.h"
#include "rtwtypes.h"
#include <math.h>
#include "Furuta_Pendulum_Control_fixed_private.h"
#include "rt_nonfinite.h"
#include "rt_defines.h"

/* Named constants for Chart: '<S1>/Chart' */
#define Furuta_Pendulu_IN_Stabilization (3U)
#define Furuta_Pendulum_Co_IN_Safe_Stop (2U)
#define Furuta_Pendulum_Con_IN_Swing_Up (4U)
#define Furuta_Pendulum_Control_IN_Idle (1U)

/* Block signals (default storage) */
B_Furuta_Pendulum_Control_fix_T Furuta_Pendulum_Control_fixed_B;

/* Block states (default storage) */
DW_Furuta_Pendulum_Control_fi_T Furuta_Pendulum_Control_fixe_DW;

/* Real-time model */
static RT_MODEL_Furuta_Pendulum_Cont_T Furuta_Pendulum_Control_fixe_M_;
RT_MODEL_Furuta_Pendulum_Cont_T *const Furuta_Pendulum_Control_fixe_M =
  &Furuta_Pendulum_Control_fixe_M_;

/* Forward declaration for local functions */
static void Furuta_Pendu_SystemCore_release(codertarget_arduinobase_inter_T *obj);
real_T rt_atan2d_snf(real_T u0, real_T u1)
{
  real_T y;
  int32_T tmp;
  int32_T tmp_0;
  if (rtIsNaN(u0) || rtIsNaN(u1)) {
    y = (rtNaN);
  } else if (rtIsInf(u0) && rtIsInf(u1)) {
    if (u0 > 0.0) {
      tmp = 1;
    } else {
      tmp = -1;
    }

    if (u1 > 0.0) {
      tmp_0 = 1;
    } else {
      tmp_0 = -1;
    }

    y = atan2(tmp, tmp_0);
  } else if (u1 == 0.0) {
    if (u0 > 0.0) {
      y = RT_PI / 2.0;
    } else if (u0 < 0.0) {
      y = -(RT_PI / 2.0);
    } else {
      y = 0.0;
    }
  } else {
    y = atan2(u0, u1);
  }

  return y;
}

static void Furuta_Pendu_SystemCore_release(codertarget_arduinobase_inter_T *obj)
{
  /* Start for MATLABSystem: '<Root>/PWM' */
  if ((obj->isInitialized == 1) && obj->isSetupComplete) {
    obj->PWMDriverObj.MW_PWM_HANDLE = MW_PWM_GetHandle(23U);
    MW_PWM_SetDutyCycle(obj->PWMDriverObj.MW_PWM_HANDLE, -0.0);
    obj->PWMDriverObj.MW_PWM_HANDLE = MW_PWM_GetHandle(23U);
    MW_PWM_Close(obj->PWMDriverObj.MW_PWM_HANDLE);
  }

  /* End of Start for MATLABSystem: '<Root>/PWM' */
}

/* Model step function */
void Furuta_Pendulum_Control_fixed_step(void)
{
  real_T rtb_TSamp;
  real_T rtb_TSamp_h;
  real_T rtb_Volt_to_PWM;
  real_T rtb_Wrap_Theta1;
  real_T rtb_arm_error;
  real_T v;
  int32_T rtb_Encoder_0;
  uint8_T tmp;
  boolean_T rtb_Compare;

  /* MATLABSystem: '<S5>/Encoder' */
  rtb_Encoder_0 = esp32_quad_enc_read(1);

  /* Gain: '<S5>/Counts2Rad_1' incorporates:
   *  DataTypeConversion: '<S5>/Data Type Conversion'
   *  MATLABSystem: '<S5>/Encoder'
   */
  rtb_Volt_to_PWM = Furuta_Pendulum_Control_fixed_P.Counts2Rad_1_Gain * (real_T)
    rtb_Encoder_0;

  /* SampleTimeMath: '<S12>/TSamp'
   *
   * About '<S12>/TSamp':
   *  y = u * K where K = 1 / ( w * Ts )
   *   */
  rtb_TSamp = rtb_Volt_to_PWM * Furuta_Pendulum_Control_fixed_P.TSamp_WtEt;

  /* DiscreteFilter: '<S5>/Theta1_Dot_LPF' incorporates:
   *  Sum: '<S12>/Diff'
   *  UnitDelay: '<S12>/UD'
   *
   * Block description for '<S12>/Diff':
   *
   *  Add in CPU
   *
   * Block description for '<S12>/UD':
   *
   *  Store in Global RAM
   */
  Furuta_Pendulum_Control_fixe_DW.Theta1_Dot_LPF_states = ((rtb_TSamp -
    Furuta_Pendulum_Control_fixe_DW.UD_DSTATE) -
    Furuta_Pendulum_Control_fixed_P.Theta1_Dot_LPF_DenCoef[1] *
    Furuta_Pendulum_Control_fixe_DW.Theta1_Dot_LPF_states) /
    Furuta_Pendulum_Control_fixed_P.Theta1_Dot_LPF_DenCoef[0];

  /* DiscreteFilter: '<S5>/Theta1_Dot_LPF' */
  Furuta_Pendulum_Control_fixed_B.Theta1_Dot_LPF =
    Furuta_Pendulum_Control_fixed_P.Theta1_Dot_LPF_NumCoef *
    Furuta_Pendulum_Control_fixe_DW.Theta1_Dot_LPF_states;

  /* Bias: '<S2>/Bias' */
  rtb_Volt_to_PWM += 3.1415926535897931 -
    Furuta_Pendulum_Control_fixed_P.th1_offset;

  /* Fcn: '<S2>/Wrap_Theta1' */
  rtb_Wrap_Theta1 = rt_atan2d_snf(sin(rtb_Volt_to_PWM), cos(rtb_Volt_to_PWM));

  /* MATLABSystem: '<S4>/Encoder' */
  rtb_Encoder_0 = esp32_quad_enc_read(0);

  /* Gain: '<S4>/Counts2Rad_0' incorporates:
   *  DataTypeConversion: '<S4>/Data Type Conversion'
   *  MATLABSystem: '<S4>/Encoder'
   */
  Furuta_Pendulum_Control_fixed_B.Counts2Rad_0 =
    Furuta_Pendulum_Control_fixed_P.Counts2Rad_0_Gain * (real_T)rtb_Encoder_0;

  /* SampleTimeMath: '<S11>/TSamp'
   *
   * About '<S11>/TSamp':
   *  y = u * K where K = 1 / ( w * Ts )
   *   */
  rtb_TSamp_h = Furuta_Pendulum_Control_fixed_B.Counts2Rad_0 *
    Furuta_Pendulum_Control_fixed_P.TSamp_WtEt_p;

  /* DiscreteFilter: '<S4>/Theta0_Dot_LPF' incorporates:
   *  Sum: '<S11>/Diff'
   *  UnitDelay: '<S11>/UD'
   *
   * Block description for '<S11>/Diff':
   *
   *  Add in CPU
   *
   * Block description for '<S11>/UD':
   *
   *  Store in Global RAM
   */
  Furuta_Pendulum_Control_fixe_DW.Theta0_Dot_LPF_states = ((rtb_TSamp_h -
    Furuta_Pendulum_Control_fixe_DW.UD_DSTATE_h) -
    Furuta_Pendulum_Control_fixed_P.Theta0_Dot_LPF_DenCoef[1] *
    Furuta_Pendulum_Control_fixe_DW.Theta0_Dot_LPF_states) /
    Furuta_Pendulum_Control_fixed_P.Theta0_Dot_LPF_DenCoef[0];

  /* DiscreteFilter: '<S4>/Theta0_Dot_LPF' */
  Furuta_Pendulum_Control_fixed_B.Theta0_Dot_LPF =
    Furuta_Pendulum_Control_fixed_P.Theta0_Dot_LPF_NumCoef *
    Furuta_Pendulum_Control_fixe_DW.Theta0_Dot_LPF_states;

  /* Constant: '<Root>/Start' */
  Furuta_Pendulum_Control_fixed_B.Start =
    Furuta_Pendulum_Control_fixed_P.hw_enable;

  /* MATLAB Function: '<S1>/MATLAB Function' */
  Furuta_Pendulum_Control_fixed_B.theta1_w = rt_atan2d_snf(sin(rtb_Wrap_Theta1),
    cos(rtb_Wrap_Theta1));
  if (Furuta_Pendulum_Control_fixed_B.Counts2Rad_0 > 1.7453292519943295) {
    Furuta_Pendulum_Control_fixe_DW.dir_sw = -1.0;
  } else if (Furuta_Pendulum_Control_fixed_B.Counts2Rad_0 < -1.7453292519943295)
  {
    Furuta_Pendulum_Control_fixe_DW.dir_sw = 1.0;
  }

  /* Constant: '<S1>/Stab_Mode_Select' */
  Furuta_Pendulum_Control_fixed_B.Stab_Mode_Select =
    Furuta_Pendulum_Control_fixed_P.stab_mode;

  /* Chart: '<S1>/Chart' */
  if (Furuta_Pendulum_Control_fixe_DW.is_active_c3_Furuta_Pendulum_Co == 0) {
    Furuta_Pendulum_Control_fixe_DW.is_active_c3_Furuta_Pendulum_Co = 1U;
    Furuta_Pendulum_Control_fixe_DW.is_c3_Furuta_Pendulum_Control_f =
      Furuta_Pendulum_Control_IN_Idle;
    Furuta_Pendulum_Control_fixed_B.mode = 6.0;
  } else {
    switch (Furuta_Pendulum_Control_fixe_DW.is_c3_Furuta_Pendulum_Control_f) {
     case Furuta_Pendulum_Control_IN_Idle:
      if (Furuta_Pendulum_Control_fixed_B.Start > 0.5) {
        Furuta_Pendulum_Control_fixe_DW.is_c3_Furuta_Pendulum_Control_f =
          Furuta_Pendulum_Con_IN_Swing_Up;
        Furuta_Pendulum_Control_fixed_B.mode = 4.0;
      }
      break;

     case Furuta_Pendulum_Co_IN_Safe_Stop:
      if ((Furuta_Pendulum_Control_fixed_B.Start <= 0.5) && (fabs
           (Furuta_Pendulum_Control_fixed_B.Counts2Rad_0) < 0.9 *
           Furuta_Pendulum_Control_fixed_P.th0_limit)) {
        Furuta_Pendulum_Control_fixe_DW.is_c3_Furuta_Pendulum_Control_f =
          Furuta_Pendulum_Control_IN_Idle;
        Furuta_Pendulum_Control_fixed_B.mode = 6.0;
      }
      break;

     case Furuta_Pendulu_IN_Stabilization:
      if (fabs(Furuta_Pendulum_Control_fixed_B.Counts2Rad_0) >
          Furuta_Pendulum_Control_fixed_P.th0_limit) {
        Furuta_Pendulum_Control_fixe_DW.is_c3_Furuta_Pendulum_Control_f =
          Furuta_Pendulum_Co_IN_Safe_Stop;
        Furuta_Pendulum_Control_fixed_B.mode = 5.0;
      } else if (Furuta_Pendulum_Control_fixed_B.Start <= 0.5) {
        Furuta_Pendulum_Control_fixe_DW.is_c3_Furuta_Pendulum_Control_f =
          Furuta_Pendulum_Control_IN_Idle;
        Furuta_Pendulum_Control_fixed_B.mode = 6.0;
      } else if (fabs(Furuta_Pendulum_Control_fixed_B.theta1_w) > 0.45) {
        Furuta_Pendulum_Control_fixe_DW.is_c3_Furuta_Pendulum_Control_f =
          Furuta_Pendulum_Con_IN_Swing_Up;
        Furuta_Pendulum_Control_fixed_B.mode = 4.0;
      } else {
        Furuta_Pendulum_Control_fixed_B.mode =
          Furuta_Pendulum_Control_fixed_B.Stab_Mode_Select;
        Furuta_Pendulum_Control_fixed_B.th0_ref *= 0.996;
      }
      break;

     default:
      /* case IN_Swing_Up: */
      if (fabs(Furuta_Pendulum_Control_fixed_B.Counts2Rad_0) >
          Furuta_Pendulum_Control_fixed_P.th0_limit) {
        Furuta_Pendulum_Control_fixe_DW.is_c3_Furuta_Pendulum_Control_f =
          Furuta_Pendulum_Co_IN_Safe_Stop;
        Furuta_Pendulum_Control_fixed_B.mode = 5.0;
      } else if (Furuta_Pendulum_Control_fixed_B.Start <= 0.5) {
        Furuta_Pendulum_Control_fixe_DW.is_c3_Furuta_Pendulum_Control_f =
          Furuta_Pendulum_Control_IN_Idle;
        Furuta_Pendulum_Control_fixed_B.mode = 6.0;
      } else if ((fabs(Furuta_Pendulum_Control_fixed_B.theta1_w) < 0.38) &&
                 ((fabs(Furuta_Pendulum_Control_fixed_B.Theta1_Dot_LPF) < 5.0) &&
                  (fabs(Furuta_Pendulum_Control_fixed_B.Theta0_Dot_LPF) < 8.0)))
      {
        Furuta_Pendulum_Control_fixe_DW.is_c3_Furuta_Pendulum_Control_f =
          Furuta_Pendulu_IN_Stabilization;
        Furuta_Pendulum_Control_fixed_B.mode =
          Furuta_Pendulum_Control_fixed_B.Stab_Mode_Select;
        Furuta_Pendulum_Control_fixed_B.th0_ref =
          Furuta_Pendulum_Control_fixed_B.Counts2Rad_0;
      }
      break;
    }
  }

  /* End of Chart: '<S1>/Chart' */

  /* Sum: '<S1>/arm_error' */
  rtb_arm_error = Furuta_Pendulum_Control_fixed_B.Counts2Rad_0 -
    Furuta_Pendulum_Control_fixed_B.th0_ref;

  /* RelationalOperator: '<S8>/Compare' incorporates:
   *  Constant: '<S8>/Constant'
   */
  rtb_Compare = (Furuta_Pendulum_Control_fixed_B.mode ==
                 Furuta_Pendulum_Control_fixed_P.in_stabilization_const);

  /* DiscreteIntegrator: '<S1>/arm_error_integral' */
  if (rtb_Compare &&
      (Furuta_Pendulum_Control_fixe_DW.arm_error_integral_PrevResetSta <= 0)) {
    Furuta_Pendulum_Control_fixe_DW.arm_error_integral_DSTATE =
      Furuta_Pendulum_Control_fixed_P.arm_error_integral_IC;
  }

  /* MultiPortSwitch: '<S1>/Multiport Switch' incorporates:
   *  Constant: '<S1>/Idle_0V'
   *  Constant: '<S1>/Safe_Stop_0V'
   *  Gain: '<S1>/Gain'
   *  Gain: '<S1>/Gain1'
   *  SignalConversion generated from: '<S1>/Gain'
   */
  switch ((int32_T)Furuta_Pendulum_Control_fixed_B.mode) {
   case 1:
    rtb_Volt_to_PWM = ((-Furuta_Pendulum_Control_fixed_P.K_lqr_hw[0] *
                        rtb_arm_error +
                        -Furuta_Pendulum_Control_fixed_P.K_lqr_hw[1] *
                        rtb_Wrap_Theta1) +
                       -Furuta_Pendulum_Control_fixed_P.K_lqr_hw[2] *
                       Furuta_Pendulum_Control_fixed_B.Theta0_Dot_LPF) +
      -Furuta_Pendulum_Control_fixed_P.K_lqr_hw[3] *
      Furuta_Pendulum_Control_fixed_B.Theta1_Dot_LPF;
    break;

   case 2:
    rtb_Volt_to_PWM = ((-Furuta_Pendulum_Control_fixed_P.K_pp_hw[0] *
                        rtb_arm_error +
                        -Furuta_Pendulum_Control_fixed_P.K_pp_hw[1] *
                        rtb_Wrap_Theta1) +
                       -Furuta_Pendulum_Control_fixed_P.K_pp_hw[2] *
                       Furuta_Pendulum_Control_fixed_B.Theta0_Dot_LPF) +
      -Furuta_Pendulum_Control_fixed_P.K_pp_hw[3] *
      Furuta_Pendulum_Control_fixed_B.Theta1_Dot_LPF;
    break;

   case 3:
    /* SignalConversion generated from: '<S1>/PID_state_feedback' incorporates:
     *  DiscreteIntegrator: '<S1>/arm_error_integral'
     */
    Furuta_Pendulum_Control_fixed_B.rtb_arm_error_m[0] = rtb_arm_error;
    Furuta_Pendulum_Control_fixed_B.rtb_arm_error_m[1] = rtb_Wrap_Theta1;
    Furuta_Pendulum_Control_fixed_B.rtb_arm_error_m[2] =
      Furuta_Pendulum_Control_fixed_B.Theta0_Dot_LPF;
    Furuta_Pendulum_Control_fixed_B.rtb_arm_error_m[3] =
      Furuta_Pendulum_Control_fixed_B.Theta1_Dot_LPF;
    Furuta_Pendulum_Control_fixed_B.rtb_arm_error_m[4] =
      Furuta_Pendulum_Control_fixe_DW.arm_error_integral_DSTATE;

    /* Gain: '<S1>/PID_state_feedback' */
    rtb_Volt_to_PWM = 0.0;
    for (rtb_Encoder_0 = 0; rtb_Encoder_0 < 5; rtb_Encoder_0++) {
      rtb_Volt_to_PWM += -Furuta_Pendulum_Control_fixed_P.K_pid_hw[rtb_Encoder_0]
        * Furuta_Pendulum_Control_fixed_B.rtb_arm_error_m[rtb_Encoder_0];
    }

    /* End of Gain: '<S1>/PID_state_feedback' */
    break;

   case 4:
    /* MATLAB Function: '<S1>/MATLAB Function' */
    if (fabs(Furuta_Pendulum_Control_fixed_B.theta1_w) < 0.95993108859688125) {
      rtb_Volt_to_PWM = 0.0;
    } else if (Furuta_Pendulum_Control_fixed_P.m1 *
               Furuta_Pendulum_Control_fixed_P.g *
               Furuta_Pendulum_Control_fixed_P.l1 * (cos
                (Furuta_Pendulum_Control_fixed_B.theta1_w) - 1.0) + 0.5 *
               Furuta_Pendulum_Control_fixed_P.M22 *
               (Furuta_Pendulum_Control_fixed_B.Theta1_Dot_LPF *
                Furuta_Pendulum_Control_fixed_B.Theta1_Dot_LPF) > 0.0) {
      rtb_Volt_to_PWM = 0.0;
    } else {
      rtb_Volt_to_PWM = Furuta_Pendulum_Control_fixe_DW.dir_sw *
        Furuta_Pendulum_Control_fixed_P.V_swing;
    }
    break;

   case 5:
    rtb_Volt_to_PWM = Furuta_Pendulum_Control_fixed_P.Safe_Stop_0V_Value;
    break;

   default:
    rtb_Volt_to_PWM = Furuta_Pendulum_Control_fixed_P.Idle_0V_Value;
    break;
  }

  /* End of MultiPortSwitch: '<S1>/Multiport Switch' */

  /* Product: '<S1>/Gate_And_Capture' */
  Furuta_Pendulum_Control_fixed_B.Final_Voltage_Sat =
    Furuta_Pendulum_Control_fixed_B.Start * rtb_Volt_to_PWM;

  /* Saturate: '<S1>/Voltage_Sat' */
  if (Furuta_Pendulum_Control_fixed_B.Final_Voltage_Sat >
      Furuta_Pendulum_Control_fixed_P.V_max) {
    /* Product: '<S1>/Gate_And_Capture' */
    Furuta_Pendulum_Control_fixed_B.Final_Voltage_Sat =
      Furuta_Pendulum_Control_fixed_P.V_max;
  } else if (Furuta_Pendulum_Control_fixed_B.Final_Voltage_Sat <
             -Furuta_Pendulum_Control_fixed_P.V_max) {
    /* Product: '<S1>/Gate_And_Capture' */
    Furuta_Pendulum_Control_fixed_B.Final_Voltage_Sat =
      -Furuta_Pendulum_Control_fixed_P.V_max;
  }

  /* End of Saturate: '<S1>/Voltage_Sat' */

  /* Saturate: '<Root>/Final_Voltage_Sat' */
  if (Furuta_Pendulum_Control_fixed_B.Final_Voltage_Sat >
      Furuta_Pendulum_Control_fixed_P.V_max) {
    /* Product: '<S1>/Gate_And_Capture' incorporates:
     *  Saturate: '<Root>/Final_Voltage_Sat'
     */
    Furuta_Pendulum_Control_fixed_B.Final_Voltage_Sat =
      Furuta_Pendulum_Control_fixed_P.V_max;
  } else if (Furuta_Pendulum_Control_fixed_B.Final_Voltage_Sat <
             -Furuta_Pendulum_Control_fixed_P.V_max) {
    /* Product: '<S1>/Gate_And_Capture' incorporates:
     *  Saturate: '<Root>/Final_Voltage_Sat'
     */
    Furuta_Pendulum_Control_fixed_B.Final_Voltage_Sat =
      -Furuta_Pendulum_Control_fixed_P.V_max;
  }

  /* End of Saturate: '<Root>/Final_Voltage_Sat' */

  /* Fcn: '<S3>/DeadZone_Comp' */
  Furuta_Pendulum_Control_fixed_B.Comp_Sat = tanh
    (Furuta_Pendulum_Control_fixed_B.Final_Voltage_Sat / 0.55) * 0.0 +
    Furuta_Pendulum_Control_fixed_B.Final_Voltage_Sat;

  /* Saturate: '<S3>/Comp_Sat' */
  if (Furuta_Pendulum_Control_fixed_B.Comp_Sat >
      Furuta_Pendulum_Control_fixed_P.V_max) {
    /* Fcn: '<S3>/DeadZone_Comp' incorporates:
     *  Saturate: '<S3>/Comp_Sat'
     */
    Furuta_Pendulum_Control_fixed_B.Comp_Sat =
      Furuta_Pendulum_Control_fixed_P.V_max;
  } else if (Furuta_Pendulum_Control_fixed_B.Comp_Sat <
             -Furuta_Pendulum_Control_fixed_P.V_max) {
    /* Fcn: '<S3>/DeadZone_Comp' incorporates:
     *  Saturate: '<S3>/Comp_Sat'
     */
    Furuta_Pendulum_Control_fixed_B.Comp_Sat =
      -Furuta_Pendulum_Control_fixed_P.V_max;
  }

  /* End of Saturate: '<S3>/Comp_Sat' */

  /* MATLABSystem: '<Root>/Digital Output' incorporates:
   *  Constant: '<S9>/Constant'
   *  RelationalOperator: '<S9>/Compare'
   */
  writeDigitalPin(22, (uint8_T)(Furuta_Pendulum_Control_fixed_B.Comp_Sat >
    Furuta_Pendulum_Control_fixed_P.Constant_Value));

  /* MATLABSystem: '<Root>/Digital Output1' incorporates:
   *  Constant: '<S10>/Constant'
   *  RelationalOperator: '<S10>/Compare'
   */
  writeDigitalPin(21, (uint8_T)(Furuta_Pendulum_Control_fixed_B.Comp_Sat <
    Furuta_Pendulum_Control_fixed_P.Constant_Value_m));

  /* Gain: '<S3>/Volt_to_PWM' incorporates:
   *  Abs: '<S3>/Abs_Volt'
   */
  rtb_Volt_to_PWM = 255.0 / Furuta_Pendulum_Control_fixed_P.V_max * fabs
    (Furuta_Pendulum_Control_fixed_B.Comp_Sat);

  /* DataTypeConversion: '<S3>/PWM_uint8' */
  v = fabs(rtb_Volt_to_PWM);
  if (v < 4.503599627370496E+15) {
    if (v >= 0.5) {
      rtb_Volt_to_PWM = floor(rtb_Volt_to_PWM + 0.5);
    } else {
      rtb_Volt_to_PWM *= 0.0;
    }
  }

  /* MATLABSystem: '<Root>/PWM' */
  Furuta_Pendulum_Control_fixe_DW.obj_o.PWMDriverObj.MW_PWM_HANDLE =
    MW_PWM_GetHandle(23U);

  /* DataTypeConversion: '<S3>/PWM_uint8' */
  if (rtb_Volt_to_PWM < 256.0) {
    if (rtb_Volt_to_PWM >= 0.0) {
      tmp = (uint8_T)rtb_Volt_to_PWM;
    } else {
      tmp = 0U;
    }
  } else {
    tmp = MAX_uint8_T;
  }

  /* MATLABSystem: '<Root>/PWM' incorporates:
   *  DataTypeConversion: '<S3>/PWM_uint8'
   */
  MW_PWM_SetDutyCycle
    (Furuta_Pendulum_Control_fixe_DW.obj_o.PWMDriverObj.MW_PWM_HANDLE, -((real_T)
      tmp * 255.0 / 255.0));

  /* Gain: '<Root>/Rad2Deg_0' */
  Furuta_Pendulum_Control_fixed_B.Rad2Deg_0 =
    Furuta_Pendulum_Control_fixed_P.Rad2Deg_0_Gain *
    Furuta_Pendulum_Control_fixed_B.Counts2Rad_0;

  /* Gain: '<Root>/Rad2Deg_1' */
  Furuta_Pendulum_Control_fixed_B.Rad2Deg_1 =
    Furuta_Pendulum_Control_fixed_P.Rad2Deg_1_Gain * rtb_Wrap_Theta1;

  /* Update for UnitDelay: '<S12>/UD'
   *
   * Block description for '<S12>/UD':
   *
   *  Store in Global RAM
   */
  Furuta_Pendulum_Control_fixe_DW.UD_DSTATE = rtb_TSamp;

  /* Update for UnitDelay: '<S11>/UD'
   *
   * Block description for '<S11>/UD':
   *
   *  Store in Global RAM
   */
  Furuta_Pendulum_Control_fixe_DW.UD_DSTATE_h = rtb_TSamp_h;

  /* Update for DiscreteIntegrator: '<S1>/arm_error_integral' */
  Furuta_Pendulum_Control_fixe_DW.arm_error_integral_DSTATE +=
    Furuta_Pendulum_Control_fixed_P.arm_error_integral_gainval * rtb_arm_error;
  if (Furuta_Pendulum_Control_fixe_DW.arm_error_integral_DSTATE >
      Furuta_Pendulum_Control_fixed_P.arm_error_integral_UpperSat) {
    Furuta_Pendulum_Control_fixe_DW.arm_error_integral_DSTATE =
      Furuta_Pendulum_Control_fixed_P.arm_error_integral_UpperSat;
  } else if (Furuta_Pendulum_Control_fixe_DW.arm_error_integral_DSTATE <
             Furuta_Pendulum_Control_fixed_P.arm_error_integral_LowerSat) {
    Furuta_Pendulum_Control_fixe_DW.arm_error_integral_DSTATE =
      Furuta_Pendulum_Control_fixed_P.arm_error_integral_LowerSat;
  }

  Furuta_Pendulum_Control_fixe_DW.arm_error_integral_PrevResetSta = (int8_T)
    rtb_Compare;

  /* End of Update for DiscreteIntegrator: '<S1>/arm_error_integral' */

  /* Update absolute time for base rate */
  /* The "clockTick0" counts the number of times the code of this task has
   * been executed. The absolute time is the multiplication of "clockTick0"
   * and "Timing.stepSize0". Size of "clockTick0" ensures timer will not
   * overflow during the application lifespan selected.
   */
  Furuta_Pendulum_Control_fixe_M->Timing.taskTime0 =
    ((time_T)(++Furuta_Pendulum_Control_fixe_M->Timing.clockTick0)) *
    Furuta_Pendulum_Control_fixe_M->Timing.stepSize0;
}

/* Model initialize function */
void Furuta_Pendulum_Control_fixed_initialize(void)
{
  /* Registration code */

  /* initialize non-finites */
  rt_InitInfAndNaN(sizeof(real_T));
  rtmSetTFinal(Furuta_Pendulum_Control_fixe_M, -1);
  Furuta_Pendulum_Control_fixe_M->Timing.stepSize0 = 0.002;

  /* External mode info */
  Furuta_Pendulum_Control_fixe_M->Sizes.checksums[0] = (569299359U);
  Furuta_Pendulum_Control_fixe_M->Sizes.checksums[1] = (3844088995U);
  Furuta_Pendulum_Control_fixe_M->Sizes.checksums[2] = (3371958215U);
  Furuta_Pendulum_Control_fixe_M->Sizes.checksums[3] = (1105016160U);

  {
    static const sysRanDType rtAlwaysEnabled = SUBSYS_RAN_BC_ENABLE;
    static RTWExtModeInfo rt_ExtModeInfo;
    static const sysRanDType *systemRan[13];
    Furuta_Pendulum_Control_fixe_M->extModeInfo = (&rt_ExtModeInfo);
    rteiSetSubSystemActiveVectorAddresses(&rt_ExtModeInfo, systemRan);
    systemRan[0] = &rtAlwaysEnabled;
    systemRan[1] = &rtAlwaysEnabled;
    systemRan[2] = &rtAlwaysEnabled;
    systemRan[3] = &rtAlwaysEnabled;
    systemRan[4] = &rtAlwaysEnabled;
    systemRan[5] = &rtAlwaysEnabled;
    systemRan[6] = &rtAlwaysEnabled;
    systemRan[7] = &rtAlwaysEnabled;
    systemRan[8] = &rtAlwaysEnabled;
    systemRan[9] = &rtAlwaysEnabled;
    systemRan[10] = &rtAlwaysEnabled;
    systemRan[11] = &rtAlwaysEnabled;
    systemRan[12] = &rtAlwaysEnabled;
    rteiSetModelMappingInfoPtr(Furuta_Pendulum_Control_fixe_M->extModeInfo,
      &Furuta_Pendulum_Control_fixe_M->SpecialInfo.mappingInfo);
    rteiSetChecksumsPtr(Furuta_Pendulum_Control_fixe_M->extModeInfo,
                        Furuta_Pendulum_Control_fixe_M->Sizes.checksums);
    rteiSetTPtr(Furuta_Pendulum_Control_fixe_M->extModeInfo, rtmGetTPtr
                (Furuta_Pendulum_Control_fixe_M));
  }

  /* Start for Constant: '<Root>/Start' */
  Furuta_Pendulum_Control_fixed_B.Start =
    Furuta_Pendulum_Control_fixed_P.hw_enable;

  /* Start for Constant: '<S1>/Stab_Mode_Select' */
  Furuta_Pendulum_Control_fixed_B.Stab_Mode_Select =
    Furuta_Pendulum_Control_fixed_P.stab_mode;

  /* InitializeConditions for UnitDelay: '<S12>/UD'
   *
   * Block description for '<S12>/UD':
   *
   *  Store in Global RAM
   */
  Furuta_Pendulum_Control_fixe_DW.UD_DSTATE =
    Furuta_Pendulum_Control_fixed_P.Theta1_Dot_ICPrevScaledInput;

  /* InitializeConditions for DiscreteFilter: '<S5>/Theta1_Dot_LPF' */
  Furuta_Pendulum_Control_fixe_DW.Theta1_Dot_LPF_states =
    Furuta_Pendulum_Control_fixed_P.Theta1_Dot_LPF_InitialStates;

  /* InitializeConditions for UnitDelay: '<S11>/UD'
   *
   * Block description for '<S11>/UD':
   *
   *  Store in Global RAM
   */
  Furuta_Pendulum_Control_fixe_DW.UD_DSTATE_h =
    Furuta_Pendulum_Control_fixed_P.Theta0_Dot_ICPrevScaledInput;

  /* InitializeConditions for DiscreteFilter: '<S4>/Theta0_Dot_LPF' */
  Furuta_Pendulum_Control_fixe_DW.Theta0_Dot_LPF_states =
    Furuta_Pendulum_Control_fixed_P.Theta0_Dot_LPF_InitialStates;

  /* InitializeConditions for DiscreteIntegrator: '<S1>/arm_error_integral' */
  Furuta_Pendulum_Control_fixe_DW.arm_error_integral_DSTATE =
    Furuta_Pendulum_Control_fixed_P.arm_error_integral_IC;
  Furuta_Pendulum_Control_fixe_DW.arm_error_integral_PrevResetSta = 2;

  /* SystemInitialize for MATLAB Function: '<S1>/MATLAB Function' */
  Furuta_Pendulum_Control_fixe_DW.dir_sw = 1.0;

  /* Start for MATLABSystem: '<S5>/Encoder' */
  Furuta_Pendulum_Control_fixe_DW.obj_p.matlabCodegenIsDeleted = false;
  Furuta_Pendulum_Control_fixe_DW.obj_p.isInitialized = 1;
  esp32_quad_enc_init(1, 16, 17);
  Furuta_Pendulum_Control_fixe_DW.obj_p.isSetupComplete = true;

  /* Start for MATLABSystem: '<S4>/Encoder' */
  Furuta_Pendulum_Control_fixe_DW.obj_d.matlabCodegenIsDeleted = false;
  Furuta_Pendulum_Control_fixe_DW.obj_d.isInitialized = 1;
  esp32_quad_enc_init(0, 19, 18);
  Furuta_Pendulum_Control_fixe_DW.obj_d.isSetupComplete = true;

  /* Start for MATLABSystem: '<Root>/Digital Output' */
  Furuta_Pendulum_Control_fixe_DW.obj_a.matlabCodegenIsDeleted = false;
  Furuta_Pendulum_Control_fixe_DW.obj_a.isInitialized = 1;
  digitalIOSetup(22, 1);
  Furuta_Pendulum_Control_fixe_DW.obj_a.isSetupComplete = true;

  /* Start for MATLABSystem: '<Root>/Digital Output1' */
  Furuta_Pendulum_Control_fixe_DW.obj.matlabCodegenIsDeleted = false;
  Furuta_Pendulum_Control_fixe_DW.obj.isInitialized = 1;
  digitalIOSetup(21, 1);
  Furuta_Pendulum_Control_fixe_DW.obj.isSetupComplete = true;

  /* Start for MATLABSystem: '<Root>/PWM' */
  Furuta_Pendulum_Control_fixe_DW.obj_o.matlabCodegenIsDeleted = false;
  Furuta_Pendulum_Control_fixe_DW.obj_o.isInitialized = 1;
  Furuta_Pendulum_Control_fixe_DW.obj_o.PWMDriverObj.MW_PWM_HANDLE = MW_PWM_Open
    (23U, 2000.0, 255.0);
  Furuta_Pendulum_Control_fixe_DW.obj_o.isSetupComplete = true;
}

/* Model terminate function */
void Furuta_Pendulum_Control_fixed_terminate(void)
{
  /* Terminate for MATLABSystem: '<S5>/Encoder' */
  if (!Furuta_Pendulum_Control_fixe_DW.obj_p.matlabCodegenIsDeleted) {
    Furuta_Pendulum_Control_fixe_DW.obj_p.matlabCodegenIsDeleted = true;
    if ((Furuta_Pendulum_Control_fixe_DW.obj_p.isInitialized == 1) &&
        Furuta_Pendulum_Control_fixe_DW.obj_p.isSetupComplete) {
      esp32_quad_enc_release(1);
    }
  }

  /* End of Terminate for MATLABSystem: '<S5>/Encoder' */

  /* Terminate for MATLABSystem: '<S4>/Encoder' */
  if (!Furuta_Pendulum_Control_fixe_DW.obj_d.matlabCodegenIsDeleted) {
    Furuta_Pendulum_Control_fixe_DW.obj_d.matlabCodegenIsDeleted = true;
    if ((Furuta_Pendulum_Control_fixe_DW.obj_d.isInitialized == 1) &&
        Furuta_Pendulum_Control_fixe_DW.obj_d.isSetupComplete) {
      esp32_quad_enc_release(0);
    }
  }

  /* End of Terminate for MATLABSystem: '<S4>/Encoder' */

  /* Terminate for MATLABSystem: '<Root>/Digital Output' */
  if (!Furuta_Pendulum_Control_fixe_DW.obj_a.matlabCodegenIsDeleted) {
    Furuta_Pendulum_Control_fixe_DW.obj_a.matlabCodegenIsDeleted = true;
  }

  /* End of Terminate for MATLABSystem: '<Root>/Digital Output' */

  /* Terminate for MATLABSystem: '<Root>/Digital Output1' */
  if (!Furuta_Pendulum_Control_fixe_DW.obj.matlabCodegenIsDeleted) {
    Furuta_Pendulum_Control_fixe_DW.obj.matlabCodegenIsDeleted = true;
  }

  /* End of Terminate for MATLABSystem: '<Root>/Digital Output1' */
  /* Terminate for MATLABSystem: '<Root>/PWM' */
  if (!Furuta_Pendulum_Control_fixe_DW.obj_o.matlabCodegenIsDeleted) {
    Furuta_Pendulum_Control_fixe_DW.obj_o.matlabCodegenIsDeleted = true;
    Furuta_Pendu_SystemCore_release(&Furuta_Pendulum_Control_fixe_DW.obj_o);
  }

  /* End of Terminate for MATLABSystem: '<Root>/PWM' */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
