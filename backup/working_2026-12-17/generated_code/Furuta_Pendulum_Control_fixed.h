/*
 * File: Furuta_Pendulum_Control_fixed.h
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

#ifndef Furuta_Pendulum_Control_fixed_h_
#define Furuta_Pendulum_Control_fixed_h_
#ifndef Furuta_Pendulum_Control_fixed_COMMON_INCLUDES_
#define Furuta_Pendulum_Control_fixed_COMMON_INCLUDES_
#include "rtwtypes.h"
#include "rtw_extmode.h"
#include "sysran_types.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"
#include "MW_arduino_digitalio.h"
#include "MW_PWM.h"
#include "esp32_quad_encoder.h"
#endif                      /* Furuta_Pendulum_Control_fixed_COMMON_INCLUDES_ */

#include "Furuta_Pendulum_Control_fixed_types.h"
#include "rtGetNaN.h"
#include "rt_nonfinite.h"
#include <stddef.h>

/* Macros for accessing real-time model data structure */
#ifndef rtmGetFinalTime
#define rtmGetFinalTime(rtm)           ((rtm)->Timing.tFinal)
#endif

#ifndef rtmGetRTWExtModeInfo
#define rtmGetRTWExtModeInfo(rtm)      ((rtm)->extModeInfo)
#endif

#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

#ifndef rtmGetStopRequested
#define rtmGetStopRequested(rtm)       ((rtm)->Timing.stopRequestedFlag)
#endif

#ifndef rtmSetStopRequested
#define rtmSetStopRequested(rtm, val)  ((rtm)->Timing.stopRequestedFlag = (val))
#endif

#ifndef rtmGetStopRequestedPtr
#define rtmGetStopRequestedPtr(rtm)    (&((rtm)->Timing.stopRequestedFlag))
#endif

#ifndef rtmGetT
#define rtmGetT(rtm)                   ((rtm)->Timing.taskTime0)
#endif

#ifndef rtmGetTFinal
#define rtmGetTFinal(rtm)              ((rtm)->Timing.tFinal)
#endif

#ifndef rtmGetTPtr
#define rtmGetTPtr(rtm)                (&(rtm)->Timing.taskTime0)
#endif

#define Furuta_Pendulum_Control_fixed_M (Furuta_Pendulum_Control_fixe_M)

/* Block signals (default storage) */
typedef struct {
  real_T rtb_arm_error_m[5];
  real_T Theta1_Dot_LPF;               /* '<S5>/Theta1_Dot_LPF' */
  real_T Counts2Rad_0;                 /* '<S4>/Counts2Rad_0' */
  real_T Theta0_Dot_LPF;               /* '<S4>/Theta0_Dot_LPF' */
  real_T Start;                        /* '<Root>/Start' */
  real_T Stab_Mode_Select;             /* '<S1>/Stab_Mode_Select' */
  real_T Final_Voltage_Sat;            /* '<Root>/Final_Voltage_Sat' */
  real_T Comp_Sat;                     /* '<S3>/Comp_Sat' */
  real_T Rad2Deg_0;                    /* '<Root>/Rad2Deg_0' */
  real_T Rad2Deg_1;                    /* '<Root>/Rad2Deg_1' */
  real_T theta1_w;                     /* '<S1>/MATLAB Function' */
  real_T mode;                         /* '<S1>/Chart' */
  real_T th0_ref;                      /* '<S1>/Chart' */
} B_Furuta_Pendulum_Control_fix_T;

/* Block states (default storage) for system '<Root>' */
typedef struct {
  codertarget_arduinobase_block_T obj; /* '<Root>/Digital Output1' */
  codertarget_arduinobase_block_T obj_a;/* '<Root>/Digital Output' */
  codertarget_arduinobase_inter_T obj_o;/* '<Root>/PWM' */
  ESP32QuadEncoder_Furuta_Pendu_T obj_p;/* '<S5>/Encoder' */
  ESP32QuadEncoder_Furuta_Pendu_T obj_d;/* '<S4>/Encoder' */
  real_T UD_DSTATE;                    /* '<S12>/UD' */
  real_T Theta1_Dot_LPF_states;        /* '<S5>/Theta1_Dot_LPF' */
  real_T UD_DSTATE_h;                  /* '<S11>/UD' */
  real_T Theta0_Dot_LPF_states;        /* '<S4>/Theta0_Dot_LPF' */
  real_T arm_error_integral_DSTATE;    /* '<S1>/arm_error_integral' */
  real_T dir_sw;                       /* '<S1>/MATLAB Function' */
  struct {
    void *LoggedData;
  } Voltage_Scope_PWORK;               /* '<Root>/Voltage_Scope' */

  struct {
    void *LoggedData;
  } Theta0_Deg_Scope_PWORK;            /* '<Root>/Theta0_Deg_Scope' */

  struct {
    void *LoggedData;
  } Theta1_Deg_Scope_PWORK;            /* '<Root>/Theta1_Deg_Scope' */

  uint32_T is_c3_Furuta_Pendulum_Control_f;/* '<S1>/Chart' */
  int8_T arm_error_integral_PrevResetSta;/* '<S1>/arm_error_integral' */
  uint8_T is_active_c3_Furuta_Pendulum_Co;/* '<S1>/Chart' */
} DW_Furuta_Pendulum_Control_fi_T;

/* Parameters (default storage) */
struct P_Furuta_Pendulum_Control_fix_T_ {
  real_T K_lqr_hw[4];                  /* Variable: K_lqr_hw
                                        * Referenced by: '<S1>/Gain'
                                        */
  real_T K_pid_hw[5];                  /* Variable: K_pid_hw
                                        * Referenced by: '<S1>/PID_state_feedback'
                                        */
  real_T K_pp_hw[4];                   /* Variable: K_pp_hw
                                        * Referenced by: '<S1>/Gain1'
                                        */
  real_T M22;                          /* Variable: M22
                                        * Referenced by: '<S1>/MATLAB Function'
                                        */
  real_T V_max;                        /* Variable: V_max
                                        * Referenced by:
                                        *   '<Root>/Final_Voltage_Sat'
                                        *   '<S1>/Voltage_Sat'
                                        *   '<S3>/Volt_to_PWM'
                                        *   '<S3>/Comp_Sat'
                                        */
  real_T V_swing;                      /* Variable: V_swing
                                        * Referenced by: '<S1>/MATLAB Function'
                                        */
  real_T g;                            /* Variable: g
                                        * Referenced by: '<S1>/MATLAB Function'
                                        */
  real_T hw_enable;                    /* Variable: hw_enable
                                        * Referenced by: '<Root>/Start'
                                        */
  real_T k_arm_sw[2];                  /* Variable: k_arm_sw
                                        * Referenced by: '<S1>/MATLAB Function'
                                        */
  real_T k_swing;                      /* Variable: k_swing
                                        * Referenced by: '<S1>/MATLAB Function'
                                        */
  real_T l1;                           /* Variable: l1
                                        * Referenced by: '<S1>/MATLAB Function'
                                        */
  real_T m1;                           /* Variable: m1
                                        * Referenced by: '<S1>/MATLAB Function'
                                        */
  real_T stab_mode;                    /* Variable: stab_mode
                                        * Referenced by: '<S1>/Stab_Mode_Select'
                                        */
  real_T th0_limit;                    /* Variable: th0_limit
                                        * Referenced by: '<S1>/Chart'
                                        */
  real_T th1_offset;                   /* Variable: th1_offset
                                        * Referenced by: '<S2>/Bias'
                                        */
  real_T Theta1_Dot_ICPrevScaledInput;
                                 /* Mask Parameter: Theta1_Dot_ICPrevScaledInput
                                  * Referenced by: '<S12>/UD'
                                  */
  real_T Theta0_Dot_ICPrevScaledInput;
                                 /* Mask Parameter: Theta0_Dot_ICPrevScaledInput
                                  * Referenced by: '<S11>/UD'
                                  */
  real_T in_stabilization_const;       /* Mask Parameter: in_stabilization_const
                                        * Referenced by: '<S8>/Constant'
                                        */
  real_T Safe_Stop_0V_Value;           /* Expression: 0
                                        * Referenced by: '<S1>/Safe_Stop_0V'
                                        */
  real_T Idle_0V_Value;                /* Expression: 0
                                        * Referenced by: '<S1>/Idle_0V'
                                        */
  real_T Constant_Value;               /* Expression: 0
                                        * Referenced by: '<S9>/Constant'
                                        */
  real_T Constant_Value_m;             /* Expression: 0
                                        * Referenced by: '<S10>/Constant'
                                        */
  real_T Counts2Rad_1_Gain;            /* Expression: 2*pi/(4*600)
                                        * Referenced by: '<S5>/Counts2Rad_1'
                                        */
  real_T TSamp_WtEt;                   /* Computed Parameter: TSamp_WtEt
                                        * Referenced by: '<S12>/TSamp'
                                        */
  real_T Theta1_Dot_LPF_NumCoef;       /* Expression: [1-a_vel]
                                        * Referenced by: '<S5>/Theta1_Dot_LPF'
                                        */
  real_T Theta1_Dot_LPF_DenCoef[2];    /* Expression: [1 -a_vel]
                                        * Referenced by: '<S5>/Theta1_Dot_LPF'
                                        */
  real_T Theta1_Dot_LPF_InitialStates; /* Expression: 0
                                        * Referenced by: '<S5>/Theta1_Dot_LPF'
                                        */
  real_T Counts2Rad_0_Gain;            /* Expression: 2*pi/(4*224)
                                        * Referenced by: '<S4>/Counts2Rad_0'
                                        */
  real_T TSamp_WtEt_p;                 /* Computed Parameter: TSamp_WtEt_p
                                        * Referenced by: '<S11>/TSamp'
                                        */
  real_T Theta0_Dot_LPF_NumCoef;       /* Expression: [1-a_vel]
                                        * Referenced by: '<S4>/Theta0_Dot_LPF'
                                        */
  real_T Theta0_Dot_LPF_DenCoef[2];    /* Expression: [1 -a_vel]
                                        * Referenced by: '<S4>/Theta0_Dot_LPF'
                                        */
  real_T Theta0_Dot_LPF_InitialStates; /* Expression: 0
                                        * Referenced by: '<S4>/Theta0_Dot_LPF'
                                        */
  real_T arm_error_integral_gainval;
                               /* Computed Parameter: arm_error_integral_gainval
                                * Referenced by: '<S1>/arm_error_integral'
                                */
  real_T arm_error_integral_IC;        /* Expression: 0
                                        * Referenced by: '<S1>/arm_error_integral'
                                        */
  real_T arm_error_integral_UpperSat;  /* Expression: 1.5
                                        * Referenced by: '<S1>/arm_error_integral'
                                        */
  real_T arm_error_integral_LowerSat;  /* Expression: -1.5
                                        * Referenced by: '<S1>/arm_error_integral'
                                        */
  real_T Rad2Deg_0_Gain;               /* Expression: 180/pi
                                        * Referenced by: '<Root>/Rad2Deg_0'
                                        */
  real_T Rad2Deg_1_Gain;               /* Expression: 180/pi
                                        * Referenced by: '<Root>/Rad2Deg_1'
                                        */
};

/* Real-time Model Data Structure */
struct tag_RTM_Furuta_Pendulum_Contr_T {
  const char_T *errorStatus;
  RTWExtModeInfo *extModeInfo;

  /*
   * Sizes:
   * The following substructure contains sizes information
   * for many of the model attributes such as inputs, outputs,
   * dwork, sample times, etc.
   */
  struct {
    uint32_T checksums[4];
  } Sizes;

  /*
   * SpecialInfo:
   * The following substructure contains special information
   * related to other components that are dependent on RTW.
   */
  struct {
    const void *mappingInfo;
  } SpecialInfo;

  /*
   * Timing:
   * The following substructure contains information regarding
   * the timing information for the model.
   */
  struct {
    time_T taskTime0;
    uint32_T clockTick0;
    time_T stepSize0;
    time_T tFinal;
    boolean_T stopRequestedFlag;
  } Timing;
};

/* Block parameters (default storage) */
extern P_Furuta_Pendulum_Control_fix_T Furuta_Pendulum_Control_fixed_P;

/* Block signals (default storage) */
extern B_Furuta_Pendulum_Control_fix_T Furuta_Pendulum_Control_fixed_B;

/* Block states (default storage) */
extern DW_Furuta_Pendulum_Control_fi_T Furuta_Pendulum_Control_fixe_DW;

/* Model entry point functions */
extern void Furuta_Pendulum_Control_fixed_initialize(void);
extern void Furuta_Pendulum_Control_fixed_step(void);
extern void Furuta_Pendulum_Control_fixed_terminate(void);

/* Real-time Model object */
extern RT_MODEL_Furuta_Pendulum_Cont_T *const Furuta_Pendulum_Control_fixe_M;
extern volatile boolean_T stopRequested;
extern volatile boolean_T runModel;

/*-
 * These blocks were eliminated from the model due to optimizations:
 *
 * Block '<S11>/Data Type Duplicate' : Unused code path elimination
 * Block '<S12>/Data Type Duplicate' : Unused code path elimination
 */

/*-
 * The generated code includes comments that allow you to trace directly
 * back to the appropriate location in the model.  The basic format
 * is <system>/block_name, where system is the system number (uniquely
 * assigned by Simulink) and block_name is the name of the block.
 *
 * Use the MATLAB hilite_system command to trace the generated code back
 * to the model.  For example,
 *
 * hilite_system('<S3>')    - opens system 3
 * hilite_system('<S3>/Kp') - opens and selects block Kp which resides in S3
 *
 * Here is the system hierarchy for this model
 *
 * '<Root>' : 'Furuta_Pendulum_Control_fixed'
 * '<S1>'   : 'Furuta_Pendulum_Control_fixed/Controller'
 * '<S2>'   : 'Furuta_Pendulum_Control_fixed/State_Assembler'
 * '<S3>'   : 'Furuta_Pendulum_Control_fixed/motor_drive'
 * '<S4>'   : 'Furuta_Pendulum_Control_fixed/motor_encoder'
 * '<S5>'   : 'Furuta_Pendulum_Control_fixed/pendulum_encoder'
 * '<S6>'   : 'Furuta_Pendulum_Control_fixed/Controller/Chart'
 * '<S7>'   : 'Furuta_Pendulum_Control_fixed/Controller/MATLAB Function'
 * '<S8>'   : 'Furuta_Pendulum_Control_fixed/Controller/in_stabilization'
 * '<S9>'   : 'Furuta_Pendulum_Control_fixed/motor_drive/IN1_High'
 * '<S10>'  : 'Furuta_Pendulum_Control_fixed/motor_drive/IN2_High'
 * '<S11>'  : 'Furuta_Pendulum_Control_fixed/motor_encoder/Theta0_Dot'
 * '<S12>'  : 'Furuta_Pendulum_Control_fixed/pendulum_encoder/Theta1_Dot'
 */
#endif                                 /* Furuta_Pendulum_Control_fixed_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
