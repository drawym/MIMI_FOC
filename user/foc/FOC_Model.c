/*
 * File: FOC_Model.c
 *
 * Code generated for Simulink model 'FOC_Model'.
 *
 * Model version                  : 9.27
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Thu Dec  3 22:46:32 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives:
 *    1. Execution efficiency
 *    2. RAM efficiency
 * Validation result: Not run
 */

#include "FOC_Model.h"
#include "rtwtypes.h"
#include <math.h>
#include <float.h>
#include "math.h"

/* Named constants for Chart: '<S2>/Chart' */
#define IN_AlignStage                  ((uint8_T)1U)
#define IN_IDLE                        ((uint8_T)2U)
#define IN_RunStage                    ((uint8_T)3U)
#define IN_RunStage1                   ((uint8_T)4U)

/* Exported block signals */
real32_T Motor_state;                  /* '<S2>/Chart' */
real32_T SpeedFd;                      /* '<S128>/Gain' */

/* Exported data definition */

/* Definition for custom storage class: Struct */
CurrKPKI_type CurrKPKI = {
  /* CurrKi */
  2040.0F,

  /* CurrKp */
  0.688F
};

motor_type motor = {
  /* Pn */
  7.0F
};

spd_kpki_type spd_kpki = {
  /* spd_ki */
  0.003F,

  /* spd_kp */
  0.0004F
};

/* Block signals and states (default storage) */
DW rtDW;

/* External inputs (root inport signals with default storage) */
ExtU rtU;

/* External outputs (root outports fed by signals with default storage) */
ExtY rtY;

/* Real-time model */
static RT_MODEL rtM_;
RT_MODEL *const rtM = &rtM_;
extern real_T rt_modd_snf(real_T u0, real_T u1);
static void SVPWM(real32_T rtu_Valpha, real32_T rtu_Vbeta, real32_T rtu_v_bus,
                  real32_T rty_tABC[3]);
static void rate_scheduler(void);
static real_T rtGetNaN(void);
static real32_T rtGetNaNF(void);
extern real_T rtInf;
extern real_T rtMinusInf;
extern real_T rtNaN;
extern real32_T rtInfF;
extern real32_T rtMinusInfF;
extern real32_T rtNaNF;
static boolean_T rtIsInf(real_T value);
static boolean_T rtIsInfF(real32_T value);
static boolean_T rtIsNaN(real_T value);
static boolean_T rtIsNaNF(real32_T value);
real_T rtNaN = -(real_T)NAN;
real_T rtInf = (real_T)INFINITY;
real_T rtMinusInf = -(real_T)INFINITY;
real32_T rtNaNF = -(real32_T)NAN;
real32_T rtInfF = (real32_T)INFINITY;
real32_T rtMinusInfF = -(real32_T)INFINITY;

/* Return rtNaN needed by the generated code. */
static real_T rtGetNaN(void)
{
  return rtNaN;
}

/* Return rtNaNF needed by the generated code. */
static real32_T rtGetNaNF(void)
{
  return rtNaNF;
}

/* Test if value is infinite */
static boolean_T rtIsInf(real_T value)
{
  return (boolean_T)isinf(value);
}

/* Test if single-precision value is infinite */
static boolean_T rtIsInfF(real32_T value)
{
  return (boolean_T)isinf(value);
}

/* Test if value is not a number */
static boolean_T rtIsNaN(real_T value)
{
  return (boolean_T)(isnan(value) != 0);
}

/* Test if single-precision value is not a number */
static boolean_T rtIsNaNF(real32_T value)
{
  return (boolean_T)(isnan(value) != 0);
}

/*
 *         This function updates active task flag for each subrate.
 *         The function is called at model base rate, hence the
 *         generated code self-manages all its subrates.
 */
static void rate_scheduler(void)
{
  /* Compute which subrates run during the next base time step.  Subrates
   * are an integer multiple of the base rate counter.  Therefore, the subtask
   * counter is reset when it reaches its limit (zero means run).
   */
  (rtM->Timing.TaskCounters.TID[1])++;
  if ((rtM->Timing.TaskCounters.TID[1]) > 9) {/* Sample time: [0.001s, 0.0s] */
    rtM->Timing.TaskCounters.TID[1] = 0;
  }
}

/* Output and update for atomic system: '<S2>/SVPWM' */
static void SVPWM(real32_T rtu_Valpha, real32_T rtu_Vbeta, real32_T rtu_v_bus,
                  real32_T rty_tABC[3])
{
  real32_T rtb_Min;
  real32_T rtb_Sum1_a;
  real32_T rtb_Sum_o;

  /* Gain: '<S15>/Gain' */
  rtb_Min = -0.5F * rtu_Valpha;

  /* Gain: '<S15>/Gain1' */
  rtb_Sum1_a = 0.866025388F * rtu_Vbeta;

  /* Sum: '<S15>/Sum' */
  rtb_Sum_o = rtb_Min + rtb_Sum1_a;

  /* Sum: '<S15>/Sum1' */
  rtb_Sum1_a = rtb_Min - rtb_Sum1_a;

  /* Gain: '<S16>/Gain' incorporates:
   *  MinMax: '<S16>/Min'
   *  MinMax: '<S16>/Min1'
   *  Sum: '<S16>/Sum'
   */
  rtb_Min = (fminf(fminf(rtu_Valpha, rtb_Sum_o), rtb_Sum1_a) + fmaxf(fmaxf
              (rtu_Valpha, rtb_Sum_o), rtb_Sum1_a)) * -0.5F;

  /* Sum: '<S13>/Sum' */
  rty_tABC[0] = rtb_Min + rtu_Valpha;
  rty_tABC[1] = rtb_Min + rtb_Sum_o;
  rty_tABC[2] = rtb_Min + rtb_Sum1_a;

  /* Gain: '<S13>/PWM_HalfPeriod' incorporates:
   *  Constant: '<S13>/Constant'
   *  Gain: '<S13>/Gain'
   *  Product: '<S13>/Divide'
   *  Sum: '<S13>/Sum1'
   */
  rty_tABC[0] = (-rty_tABC[0] / rtu_v_bus + 0.5F) * 14400.0F;
  rty_tABC[1] = (-rty_tABC[1] / rtu_v_bus + 0.5F) * 14400.0F;
  rty_tABC[2] = (-rty_tABC[2] / rtu_v_bus + 0.5F) * 14400.0F;
}

real_T rt_modd_snf(real_T u0, real_T u1)
{
  real_T y;
  y = u0;
  if (u1 == 0.0) {
    if (u0 == 0.0) {
      y = u1;
    }
  } else if (rtIsNaN(u0) || rtIsNaN(u1) || rtIsInf(u0)) {
    y = (rtNaN);
  } else if (u0 == 0.0) {
    y = 0.0 / u1;
  } else if (rtIsInf(u1)) {
    if ((u1 < 0.0) != (u0 < 0.0)) {
      y = u1;
    }
  } else {
    boolean_T yEq;
    y = fmod(u0, u1);
    yEq = (y == 0.0);
    if ((!yEq) && (u1 > floor(u1))) {
      real_T q;
      q = fabs(u0 / u1);
      yEq = !(fabs(q - floor(q + 0.5)) > DBL_EPSILON * q);
    }

    if (yEq) {
      y = u1 * 0.0;
    } else if ((u0 < 0.0) != (u1 < 0.0)) {
      y += u1;
    }
  }

  return y;
}

/* Model step function */
void FOC_Model_step(void)
{
  real_T UnitDelay;
  real32_T Integrator;
  real32_T rtb_Add1_o;
  real32_T rtb_Gain2;
  real32_T rtb_IntegralGain;
  real32_T rtb_Integrator_f;
  real32_T rtb_Merge1;
  real32_T rtb_Saturation_c;
  real32_T rtb_Sum;
  real32_T rtb_Switch;
  uint32_T speedloop_ELAPS_T;
  int8_T tmp;
  int8_T tmp_0;
  boolean_T rtb_AND3_j;

  /* Outputs for Atomic SubSystem: '<Root>/FOC_Model' */
  if (rtM->Timing.TaskCounters.TID[1] == 0) {
    /* FunctionCallGenerator: '<S1>/Function-Call Generator' incorporates:
     *  SubSystem: '<S1>/speedloop'
     */
    if (rtDW.speedloop_RESET_ELAPS_T) {
      speedloop_ELAPS_T = 0U;
    } else {
      speedloop_ELAPS_T = rtM->Timing.clockTick1 - rtDW.speedloop_PREV_T;
    }

    rtDW.speedloop_PREV_T = rtM->Timing.clockTick1;
    rtDW.speedloop_RESET_ELAPS_T = false;

    /* Sum: '<S3>/Sum2' incorporates:
     *  Inport: '<Root>/SpeedFd_in'
     *  Inport: '<Root>/SpeedRef'
     */
    rtb_IntegralGain = rtU.SpeedRef - rtU.SpeedFd_in;

    /* DiscreteIntegrator: '<S165>/Integrator' incorporates:
     *  UnitDelay: '<S1>/Unit Delay'
     */
    if (rtDW.Integrator_SYSTEM_ENABLE != 0) {
      /* DiscreteIntegrator: '<S165>/Integrator' */
      Integrator = rtDW.Integrator_DSTATE_h;
    } else if ((rtDW.SpeedReset != 0.0) || (rtDW.Integrator_PrevResetState != 0))
    {
      /* DiscreteIntegrator: '<S165>/Integrator' */
      Integrator = 0.0F;                   /* was 0.2831F: empty-load handover bump */
    } else {
      /* DiscreteIntegrator: '<S165>/Integrator' */
      Integrator = (real32_T)(0.001 * (real_T)speedloop_ELAPS_T
        * rtDW.Integrator_PREV_U) + rtDW.Integrator_DSTATE_h;
    }

    /* End of DiscreteIntegrator: '<S165>/Integrator' */

    /* Sum: '<S174>/Sum' incorporates:
     *  Gain: '<S170>/Proportional Gain'
     */
    rtb_Merge1 = spd_kpki.spd_kp * rtb_IntegralGain + Integrator;

    /* Saturate: '<S172>/Saturation' incorporates:
     *  DeadZone: '<S157>/DeadZone'
     */
    if (rtb_Merge1 > 0.8F) {
      /* Saturate: '<S172>/Saturation' */
      rtDW.Saturation = 0.8F;
      rtb_Merge1 -= 0.8F;
    } else {
      if (rtb_Merge1 < -0.8F) {
        /* Saturate: '<S172>/Saturation' */
        rtDW.Saturation = -0.8F;
      } else {
        /* Saturate: '<S172>/Saturation' */
        rtDW.Saturation = rtb_Merge1;
      }

      if (rtb_Merge1 >= -0.8F) {
        rtb_Merge1 = 0.0F;
      } else {
        rtb_Merge1 -= -0.8F;
      }
    }

    /* End of Saturate: '<S172>/Saturation' */

    /* Gain: '<S162>/Integral Gain' */
    rtb_IntegralGain *= spd_kpki.spd_ki;

    /* Switch: '<S155>/Switch1' incorporates:
     *  Constant: '<S155>/Clamping_zero'
     *  Constant: '<S155>/Constant'
     *  Constant: '<S155>/Constant2'
     *  RelationalOperator: '<S155>/fix for DT propagation issue'
     */
    if (rtb_Merge1 > 0.0F) {
      tmp = 1;
    } else {
      tmp = -1;
    }

    /* Switch: '<S155>/Switch2' incorporates:
     *  Constant: '<S155>/Clamping_zero'
     *  Constant: '<S155>/Constant3'
     *  Constant: '<S155>/Constant4'
     *  RelationalOperator: '<S155>/fix for DT propagation issue1'
     */
    if (rtb_IntegralGain > 0.0F) {
      tmp_0 = 1;
    } else {
      tmp_0 = -1;
    }

    /* Logic: '<S155>/AND3' incorporates:
     *  Constant: '<S155>/Clamping_zero'
     *  RelationalOperator: '<S155>/Equal1'
     *  RelationalOperator: '<S155>/Relational Operator'
     *  Switch: '<S155>/Switch1'
     *  Switch: '<S155>/Switch2'
     */
    rtb_AND3_j = ((rtb_Merge1 != 0.0F) && (tmp == tmp_0));

    /* Sum: '<S128>/Sum1' incorporates:
     *  Inport: '<Root>/Encoder_Theta'
     *  UnitDelay: '<S128>/Unit Delay'
     */
    rtb_Merge1 = rtU.Encoder_Theta - rtDW.UnitDelay_DSTATE_g;

    /* If: '<S183>/If1' incorporates:
     *  Constant: '<S185>/2pi'
     *  Constant: '<S186>/2pi'
     *  Gain: '<S128>/Gain'
     *  Gain: '<S128>/Gain1'
     *  Gain: '<S184>/Gain'
     *  Gain: '<S185>/Gain'
     *  Gain: '<S186>/Gain'
     *  Sum: '<S185>/Subtract1'
     *  Sum: '<S186>/Subtract1'
     */
    if (rtb_Merge1 > 4.2F) {
      /* Outputs for IfAction SubSystem: '<S183>/If Action Subsystem2' incorporates:
       *  ActionPort: '<S185>/Action Port'
       */
      rtb_Merge1 = (rtb_Merge1 - 6.28318501F) * 1000.0F;

      /* End of Outputs for SubSystem: '<S183>/If Action Subsystem2' */
    } else if (rtb_Merge1 < -4.2F) {
      /* Outputs for IfAction SubSystem: '<S183>/If Action Subsystem3' incorporates:
       *  ActionPort: '<S186>/Action Port'
       */
      rtb_Merge1 = (rtb_Merge1 + 6.28318501F) * 1000.0F;

      /* End of Outputs for SubSystem: '<S183>/If Action Subsystem3' */
    } else {
      /* Outputs for IfAction SubSystem: '<S183>/If Action Subsystem1' incorporates:
       *  ActionPort: '<S184>/Action Port'
       */
      rtb_Merge1 *= 1000.0F;

      /* End of Outputs for SubSystem: '<S183>/If Action Subsystem1' */
    }

    SpeedFd = 1.0F / motor.Pn * (9.54929638F * rtb_Merge1);

    /* End of If: '<S183>/If1' */

    /* Update for DiscreteIntegrator: '<S165>/Integrator' incorporates:
     *  UnitDelay: '<S1>/Unit Delay'
     */
    rtDW.Integrator_SYSTEM_ENABLE = 0U;
    rtDW.Integrator_DSTATE_h = Integrator;
    if (rtDW.SpeedReset > 0.0) {
      rtDW.Integrator_PrevResetState = 1;
    } else if (rtDW.SpeedReset < 0.0) {
      rtDW.Integrator_PrevResetState = -1;
    } else if (rtDW.SpeedReset == 0.0) {
      rtDW.Integrator_PrevResetState = 0;
    } else {
      rtDW.Integrator_PrevResetState = 2;
    }

    /* Switch: '<S155>/Switch' */
    if (rtb_AND3_j) {
      /* Update for DiscreteIntegrator: '<S165>/Integrator' incorporates:
       *  Constant: '<S155>/Constant1'
       */
      rtDW.Integrator_PREV_U = 0.0F;
    } else {
      /* Update for DiscreteIntegrator: '<S165>/Integrator' */
      rtDW.Integrator_PREV_U = rtb_IntegralGain;
    }

    /* End of Switch: '<S155>/Switch' */

    /* Update for UnitDelay: '<S128>/Unit Delay' incorporates:
     *  Inport: '<Root>/Encoder_Theta'
     */
    rtDW.UnitDelay_DSTATE_g = rtU.Encoder_Theta;

    /* End of Outputs for FunctionCallGenerator: '<S1>/Function-Call Generator' */
  }

  /* Outputs for Atomic SubSystem: '<S1>/currloop' */
  /* Chart: '<S2>/Chart' incorporates:
   *  Inport: '<Root>/Motor_OnOff'
   */
  if (rtDW.temporalCounter_i1 < 32767) {
    rtDW.temporalCounter_i1++;
  }

  if (rtDW.is_active_c3_FOC_Model == 0) {
    rtDW.is_active_c3_FOC_Model = 1U;
    rtDW.is_c3_FOC_Model = IN_IDLE;
  } else {
    switch (rtDW.is_c3_FOC_Model) {
     case IN_AlignStage:
      if (rtDW.temporalCounter_i1 >= 5000) {    /* Align 5000 x 100us = 0.5s; keep in sync with Chart after(5000,tick) */
        rtDW.temporalCounter_i1 = 0U;
        rtDW.is_c3_FOC_Model = IN_RunStage;
      } else if (rtU.Motor_OnOff == 0.0F) {
        rtDW.is_c3_FOC_Model = IN_IDLE;
      } else {
        Motor_state = 2.0F;
        rtDW.SpeedReset = 1.0;
      }
      break;

     case IN_IDLE:
      if (rtU.Motor_OnOff == 1.0F) {
        rtDW.temporalCounter_i1 = 0U;
        rtDW.is_c3_FOC_Model = IN_AlignStage;
      } else {
        Motor_state = 1.0F;
        rtDW.SpeedReset = 1.0;
      }
      break;

     case IN_RunStage:
      if (rtU.Motor_OnOff == 0.0F) {
        rtDW.is_c3_FOC_Model = IN_IDLE;
      } else if (rtDW.temporalCounter_i1 >= 22000) { /* I/f 22000 x 100us = 2.2s; keep in sync with Chart after(22000,tick) */
        rtDW.is_c3_FOC_Model = IN_RunStage1;
      } else {
        Motor_state = 3.0F;
        rtDW.SpeedReset = 1.0;
      }
      break;

     default:
      /* case IN_RunStage1: */
      Motor_state = 4.0F;
      rtDW.SpeedReset = 0.0;
      break;
    }
  }

  /* End of Chart: '<S2>/Chart' */

  /* RelationalOperator: '<S7>/Compare' incorporates:
   *  Constant: '<S7>/Constant'
   */
  rtb_AND3_j = (Motor_state == 3.0F);

  /* DiscreteIntegrator: '<S2>/Discrete-Time Integrator1' */
  if (rtb_AND3_j && (rtDW.DiscreteTimeIntegrator1_PrevRes <= 0)) {
    rtDW.DiscreteTimeIntegrator1_DSTATE = 0.0;
  }

  /* SwitchCase: '<S2>/Switch Case' */
  switch ((int32_T)Motor_state) {
   case 1:
    /* Outputs for IfAction SubSystem: '<S2>/If Action Subsystem' incorporates:
     *  ActionPort: '<S8>/Action Port'
     */
    /* Merge: '<S2>/Merge' incorporates:
     *  Constant: '<S8>/Constant'
     *  SignalConversion generated from: '<S8>/theta_fd'
     */
    rtDW.Merge = 0.0F;

    /* Merge: '<S2>/Merge1' incorporates:
     *  Constant: '<S8>/Constant1'
     *  SignalConversion generated from: '<S8>/iq_ref'
     */
    rtDW.Merge1 = 0.0F;

    /* Merge: '<S2>/Merge2' incorporates:
     *  Constant: '<S8>/Constant2'
     *  SignalConversion generated from: '<S8>/id_ref'
     */
    rtDW.Merge2 = 0.0F;

    /* End of Outputs for SubSystem: '<S2>/If Action Subsystem' */
    break;

   case 2:
    /* Outputs for IfAction SubSystem: '<S2>/If Action Subsystem1' incorporates:
     *  ActionPort: '<S9>/Action Port'
     */
    /* Merge: '<S2>/Merge' incorporates:
     *  Constant: '<S9>/Constant'
     *  SignalConversion generated from: '<S9>/theta_fd'
     */
    rtDW.Merge = 0.0F;

    /* Merge: '<S2>/Merge1' incorporates:
     *  Constant: '<S9>/Constant1'
     *  SignalConversion generated from: '<S9>/iq_ref'
     */
    rtDW.Merge1 = 0.0F;

    /* Merge: '<S2>/Merge2' incorporates:
     *  Constant: '<S9>/Constant2'
     *  SignalConversion generated from: '<S9>/id_ref'
     */
    rtDW.Merge2 = 0.5F;                    /* Align id_ref: was 1.0A, model now 0.5A rated */

    /* End of Outputs for SubSystem: '<S2>/If Action Subsystem1' */
    break;

   case 3:
    /* Outputs for IfAction SubSystem: '<S2>/If Action Subsystem3' incorporates:
     *  ActionPort: '<S11>/Action Port'
     */
    /* Merge: '<S2>/Merge1' incorporates:
     *  Constant: '<S11>/Constant1'
     *  SignalConversion generated from: '<S11>/iq_ref'
     */
    rtDW.Merge1 = 0.3F;

    /* Merge: '<S2>/Merge2' incorporates:
     *  Constant: '<S11>/Constant2'
     *  SignalConversion generated from: '<S11>/id_ref'
     */
    rtDW.Merge2 = 0.0F;

    /* Merge: '<S2>/Merge' incorporates:
     *  Constant: '<S2>/Constant1'
     *  DataTypeConversion: '<S2>/DTC_Theta2Single'
     *  DiscreteIntegrator: '<S2>/Discrete-Time Integrator1'
     *  Math: '<S2>/Math Function'
     *  SignalConversion generated from: '<S11>/Encoder_Theta'
     */
    rtDW.Merge = (real32_T)rt_modd_snf(rtDW.DiscreteTimeIntegrator1_DSTATE,
      6.2831853071795862);

    /* End of Outputs for SubSystem: '<S2>/If Action Subsystem3' */
    break;

   case 4:
    /* Outputs for IfAction SubSystem: '<S2>/If Action Subsystem2' incorporates:
     *  ActionPort: '<S10>/Action Port'
     */
    /* Merge: '<S2>/Merge2' incorporates:
     *  Constant: '<S10>/Constant2'
     *  SignalConversion generated from: '<S10>/id_ref'
     */
    rtDW.Merge2 = 0.0F;

    /* Merge: '<S2>/Merge' incorporates:
     *  Inport: '<Root>/Encoder_Theta'
     *  SignalConversion generated from: '<S10>/Encoder_Theta'
     */
    rtDW.Merge = rtU.Encoder_Theta;

    /* Merge: '<S2>/Merge1' incorporates:
     *  SignalConversion generated from: '<S10>/iq'
     */
    rtDW.Merge1 = rtDW.Saturation;

    /* End of Outputs for SubSystem: '<S2>/If Action Subsystem2' */
    break;
  }

  /* End of SwitchCase: '<S2>/Switch Case' */

  /* Trigonometry: '<S2>/SinCos' */
  rtb_IntegralGain = sinf(rtDW.Merge);

  /* Trigonometry: '<S2>/SinCos1' */
  Integrator = cosf(rtDW.Merge);

  /* Outputs for Atomic SubSystem: '<S2>/Clark' */
  /* Sum: '<S6>/Add1' incorporates:
   *  Gain: '<S6>/Gain'
   *  Gain: '<S6>/Gain1'
   *  Inport: '<Root>/ia'
   *  Inport: '<Root>/ib'
   *  Inport: '<Root>/ic'
   *  Sum: '<S6>/Add'
   */
  rtb_Add1_o = 0.666666687F * rtU.ia - (rtU.ib + rtU.ic) * 0.333333343F;

  /* Gain: '<S6>/Gain2' incorporates:
   *  Inport: '<Root>/ib'
   *  Inport: '<Root>/ic'
   *  Sum: '<S6>/Add2'
   */
  rtb_Gain2 = (rtU.ib - rtU.ic) * 0.577350259F;

  /* End of Outputs for SubSystem: '<S2>/Clark' */

  /* Outputs for Atomic SubSystem: '<S2>/idq_Controller' */
  /* Outputs for Atomic SubSystem: '<S2>/Park' */
  /* Sum: '<S14>/Sum1' incorporates:
   *  Product: '<S12>/Product'
   *  Product: '<S12>/Product1'
   *  Sum: '<S12>/Add'
   */
  rtb_Sum = rtDW.Merge2 - (rtb_Add1_o * Integrator + rtb_Gain2 *
    rtb_IntegralGain);

  /* End of Outputs for SubSystem: '<S2>/Park' */

  /* Sum: '<S64>/Sum' incorporates:
   *  Constant: '<S14>/Constant3'
   *  DiscreteIntegrator: '<S55>/Integrator'
   *  Product: '<S60>/PProd Out'
   */
  rtb_Merge1 = rtb_Sum * CurrKPKI.CurrKp + rtDW.Integrator_DSTATE;

  /* DeadZone: '<S47>/DeadZone' */
  if (rtb_Merge1 > 6.23538303F) {
    rtb_Integrator_f = rtb_Merge1 - 6.23538303F;
  } else if (rtb_Merge1 >= -6.23538303F) {
    rtb_Integrator_f = 0.0F;
  } else {
    rtb_Integrator_f = rtb_Merge1 - -6.23538303F;
  }

  /* End of DeadZone: '<S47>/DeadZone' */

  /* Product: '<S52>/IProd Out' incorporates:
   *  Constant: '<S14>/Constant4'
   */
  rtb_Sum *= CurrKPKI.CurrKi;

  /* Switch: '<S45>/Switch1' incorporates:
   *  Constant: '<S45>/Clamping_zero'
   *  Constant: '<S45>/Constant'
   *  Constant: '<S45>/Constant2'
   *  RelationalOperator: '<S45>/fix for DT propagation issue'
   */
  if (rtb_Integrator_f > 0.0F) {
    tmp = 1;
  } else {
    tmp = -1;
  }

  /* Switch: '<S45>/Switch2' incorporates:
   *  Constant: '<S45>/Clamping_zero'
   *  Constant: '<S45>/Constant3'
   *  Constant: '<S45>/Constant4'
   *  RelationalOperator: '<S45>/fix for DT propagation issue1'
   */
  if (rtb_Sum > 0.0F) {
    tmp_0 = 1;
  } else {
    tmp_0 = -1;
  }

  /* Switch: '<S45>/Switch' incorporates:
   *  Constant: '<S45>/Clamping_zero'
   *  Constant: '<S45>/Constant1'
   *  Logic: '<S45>/AND3'
   *  RelationalOperator: '<S45>/Equal1'
   *  RelationalOperator: '<S45>/Relational Operator'
   *  Switch: '<S45>/Switch1'
   *  Switch: '<S45>/Switch2'
   */
  if ((rtb_Integrator_f != 0.0F) && (tmp == tmp_0)) {
    rtb_Switch = 0.0F;
  } else {
    rtb_Switch = rtb_Sum;
  }

  /* End of Switch: '<S45>/Switch' */

  /* Saturate: '<S62>/Saturation' */
  if (rtb_Merge1 > 6.23538303F) {
    rtb_Saturation_c = 6.23538303F;
  } else if (rtb_Merge1 < -6.23538303F) {
    rtb_Saturation_c = -6.23538303F;
  } else {
    rtb_Saturation_c = rtb_Merge1;
  }

  /* End of Saturate: '<S62>/Saturation' */

  /* Outputs for Atomic SubSystem: '<S2>/Park' */
  /* Sum: '<S14>/Sum7' incorporates:
   *  Product: '<S12>/Product2'
   *  Product: '<S12>/Product3'
   *  Sum: '<S12>/Add1'
   */
  rtb_Integrator_f = rtDW.Merge1 - (rtb_Gain2 * Integrator - rtb_Add1_o *
    rtb_IntegralGain);

  /* End of Outputs for SubSystem: '<S2>/Park' */

  /* Product: '<S106>/IProd Out' incorporates:
   *  Constant: '<S14>/Constant2'
   */
  rtb_Merge1 = rtb_Integrator_f * CurrKPKI.CurrKi;

  /* Sum: '<S118>/Sum' incorporates:
   *  Constant: '<S14>/Constant1'
   *  DiscreteIntegrator: '<S109>/Integrator'
   *  Product: '<S114>/PProd Out'
   */
  rtb_Sum = rtb_Integrator_f * CurrKPKI.CurrKp + rtDW.Integrator_DSTATE_b;

  /* DeadZone: '<S101>/DeadZone' incorporates:
   *  Saturate: '<S116>/Saturation'
   */
  if (rtb_Sum > 6.23538303F) {
    rtb_Add1_o = rtb_Sum - 6.23538303F;
    rtb_Sum = 6.23538303F;
  } else {
    if (rtb_Sum >= -6.23538303F) {
      rtb_Add1_o = 0.0F;
    } else {
      rtb_Add1_o = rtb_Sum - -6.23538303F;
    }

    if (rtb_Sum < -6.23538303F) {
      rtb_Sum = -6.23538303F;
    }
  }

  /* End of DeadZone: '<S101>/DeadZone' */

  /* Update for DiscreteIntegrator: '<S55>/Integrator' */
  rtDW.Integrator_DSTATE += 0.0001F * rtb_Switch;

  /* Switch: '<S99>/Switch1' incorporates:
   *  Constant: '<S99>/Clamping_zero'
   *  Constant: '<S99>/Constant'
   *  Constant: '<S99>/Constant2'
   *  RelationalOperator: '<S99>/fix for DT propagation issue'
   */
  if (rtb_Add1_o > 0.0F) {
    tmp = 1;
  } else {
    tmp = -1;
  }

  /* Switch: '<S99>/Switch2' incorporates:
   *  Constant: '<S99>/Clamping_zero'
   *  Constant: '<S99>/Constant3'
   *  Constant: '<S99>/Constant4'
   *  RelationalOperator: '<S99>/fix for DT propagation issue1'
   */
  if (rtb_Merge1 > 0.0F) {
    tmp_0 = 1;
  } else {
    tmp_0 = -1;
  }

  /* Switch: '<S99>/Switch' incorporates:
   *  Constant: '<S99>/Clamping_zero'
   *  Constant: '<S99>/Constant1'
   *  Logic: '<S99>/AND3'
   *  RelationalOperator: '<S99>/Equal1'
   *  RelationalOperator: '<S99>/Relational Operator'
   *  Switch: '<S99>/Switch1'
   *  Switch: '<S99>/Switch2'
   */
  if ((rtb_Add1_o != 0.0F) && (tmp == tmp_0)) {
    rtb_Merge1 = 0.0F;
  }

  /* Update for DiscreteIntegrator: '<S109>/Integrator' incorporates:
   *  Switch: '<S99>/Switch'
   */
  rtDW.Integrator_DSTATE_b += 0.0001F * rtb_Merge1;

  /* End of Outputs for SubSystem: '<S2>/idq_Controller' */

  /* Outputs for Atomic SubSystem: '<S2>/SVPWM' */
  /* Outputs for Atomic SubSystem: '<S2>/AntiPark' */
  /* Sum: '<S4>/Add' incorporates:
   *  Inport: '<Root>/v_bus'
   *  Outport: '<Root>/tABC'
   *  Product: '<S4>/Product'
   *  Product: '<S4>/Product1'
   *  Product: '<S4>/Product2'
   *  Product: '<S4>/Product3'
   *  Sum: '<S4>/Add1'
   */
  SVPWM(rtb_Saturation_c * Integrator - rtb_Sum * rtb_IntegralGain,
        rtb_Saturation_c * rtb_IntegralGain + rtb_Sum * Integrator, rtU.v_bus,
        rtY.tABC);

  /* End of Outputs for SubSystem: '<S2>/AntiPark' */
  /* End of Outputs for SubSystem: '<S2>/SVPWM' */

  /* DiscreteIntegrator: '<S2>/Discrete-Time Integrator' */
  if (rtb_AND3_j && (rtDW.DiscreteTimeIntegrator_PrevRese <= 0)) {
    rtDW.DiscreteTimeIntegrator_DSTATE = 0.0;
  }

  /* Saturate: '<S2>/Saturation' incorporates:
   *  DiscreteIntegrator: '<S2>/Discrete-Time Integrator'
   */
  if (rtDW.DiscreteTimeIntegrator_DSTATE > 200.0) {
    UnitDelay = 200.0;
  } else if (rtDW.DiscreteTimeIntegrator_DSTATE < -200.0) {
    UnitDelay = -200.0;
  } else {
    UnitDelay = rtDW.DiscreteTimeIntegrator_DSTATE;
  }

  /* Update for DiscreteIntegrator: '<S2>/Discrete-Time Integrator1' incorporates:
   *  Saturate: '<S2>/Saturation'
   */
  rtDW.DiscreteTimeIntegrator1_DSTATE += 0.0001 * UnitDelay;
  rtDW.DiscreteTimeIntegrator1_PrevRes = (int8_T)rtb_AND3_j;

  /* Update for DiscreteIntegrator: '<S2>/Discrete-Time Integrator' incorporates:
   *  Constant: '<S2>/Constant2'
   *  DiscreteIntegrator: '<S2>/Discrete-Time Integrator1'
   */
  rtDW.DiscreteTimeIntegrator_DSTATE += 0.002;
  rtDW.DiscreteTimeIntegrator_PrevRese = (int8_T)rtb_AND3_j;

  /* End of Outputs for SubSystem: '<S1>/currloop' */
  /* End of Outputs for SubSystem: '<Root>/FOC_Model' */
  if (rtM->Timing.TaskCounters.TID[1] == 0) {
    /* Update absolute timer for sample time: [0.001s, 0.0s] */
    /* The "clockTick1" counts the number of times the code of this task has
     * been executed. The resolution of this integer timer is 0.001, which is the step size
     * of the task. Size of "clockTick1" ensures timer will not overflow during the
     * application lifespan selected.
     */
    rtM->Timing.clockTick1++;
  }

  rate_scheduler();
}

/* Model initialize function */
void FOC_Model_initialize(void)
{
  /* SystemInitialize for Atomic SubSystem: '<Root>/FOC_Model' */
  /* SystemInitialize for FunctionCallGenerator: '<S1>/Function-Call Generator' incorporates:
   *  SubSystem: '<S1>/speedloop'
   */
  /* InitializeConditions for DiscreteIntegrator: '<S165>/Integrator' */
  rtDW.Integrator_DSTATE_h = 0.0F;         /* was 0.2831F */

  /* End of SystemInitialize for FunctionCallGenerator: '<S1>/Function-Call Generator' */

  /* SystemInitialize for Atomic SubSystem: '<S1>/currloop' */
  /* InitializeConditions for DiscreteIntegrator: '<S2>/Discrete-Time Integrator1' */
  rtDW.DiscreteTimeIntegrator1_PrevRes = 2;

  /* InitializeConditions for DiscreteIntegrator: '<S2>/Discrete-Time Integrator' */
  rtDW.DiscreteTimeIntegrator_PrevRese = 2;

  /* End of SystemInitialize for SubSystem: '<S1>/currloop' */
  /* End of SystemInitialize for SubSystem: '<Root>/FOC_Model' */

  /* Enable for Atomic SubSystem: '<Root>/FOC_Model' */
  /* Enable for FunctionCallGenerator: '<S1>/Function-Call Generator' incorporates:
   *  SubSystem: '<S1>/speedloop'
   */
  rtDW.speedloop_RESET_ELAPS_T = true;

  /* Enable for DiscreteIntegrator: '<S165>/Integrator' */
  rtDW.Integrator_SYSTEM_ENABLE = 1U;

  /* End of Enable for FunctionCallGenerator: '<S1>/Function-Call Generator' */
  /* End of Enable for SubSystem: '<Root>/FOC_Model' */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
