/*
 * File: Furuta_Pendulum_Control_fixed_private.h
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

#ifndef Furuta_Pendulum_Control_fixed_private_h_
#define Furuta_Pendulum_Control_fixed_private_h_
#include "rtwtypes.h"
#include "multiword_types.h"
#include "Furuta_Pendulum_Control_fixed_types.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"

/* Private macros used by the generated code to access rtModel */
#ifndef rtmSetTFinal
#define rtmSetTFinal(rtm, val)         ((rtm)->Timing.tFinal = (val))
#endif

extern real_T rt_atan2d_snf(real_T u0, real_T u1);

#endif                            /* Furuta_Pendulum_Control_fixed_private_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
