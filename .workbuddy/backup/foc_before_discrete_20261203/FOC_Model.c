/*
 * File: FOC_Model.c
 *
 * Code generated for Simulink model 'FOC_Model'.
 *
 * Model version                  : 9.27
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Wed Dec  2 23:30:28 2026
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
#include "zero_crossing_types.h"
#include <float.h>
#include "math.h"

/* Named constants for Chart: '<S2>/Chart' */
#define IN_AlignStage                  ((uint8_T)1U)
#define IN_IDLE                        ((uint8_T)2U)
#define IN_RunStage                    ((uint8_T)3U)
#define IN_RunStage1                   ((uint8_T)4U)

/* Private macros used by the generated code to access rtModel */
#ifndef rtmIsMajorTimeStep
#define rtmIsMajorTimeStep(rtm)        (((rtm)->Timing.simTimeStep) == MAJOR_TIME_STEP)
#endif

#ifndef rtmIsMinorTimeStep
#define rtmIsMinorTimeStep(rtm)        (((rtm)->Timing.simTimeStep) == MINOR_TIME_STEP)
#endif

#ifndef rtmSetTPtr
#define rtmSetTPtr(rtm, val)           ((rtm)->Timing.t = (val))
#endif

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
  0.00208F,

  /* spd_kp */
  0.00026F
};

/* Continuous states */
X rtX;

/* Disabled State Vector */
XDis rtXDis;

/* Block signals and states (default storage) */
DW rtDW;

/* Previous zero-crossings (trigger) states */
PrevZCX rtPrevZCX;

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

/* private model entry point functions */
extern void FOC_Model_derivatives(void);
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
  (rtM->Timing.TaskCounters.TID[2])++;
  if ((rtM->Timing.TaskCounters.TID[2]) > 9) {/* Sample time: [0.001s, 0.0s] */
    rtM->Timing.TaskCounters.TID[2] = 0;
  }
}

/*
 * This function updates continuous states using the ODE3 fixed-step
 * solver algorithm
 */
static void rt_ertODEUpdateContinuousStates(RTWSolverInfo *si )
{
  /* Solver Matrices */
  static const real_T rt_ODE3_A[3] = {
    1.0/2.0, 3.0/4.0, 1.0
  };

  static const real_T rt_ODE3_B[3][3] = {
    { 1.0/2.0, 0.0, 0.0 },

    { 0.0, 3.0/4.0, 0.0 },

    { 2.0/9.0, 1.0/3.0, 4.0/9.0 }
  };

  time_T t = rtsiGetT(si);
  time_T tnew = rtsiGetSolverStopTime(si);
  time_T h = rtsiGetStepSize(si);
  real_T *x = rtsiGetContStates(si);
  ODE3_IntgData *id = (ODE3_IntgData *)rtsiGetSolverData(si);
  real_T *y = id->y;
  real_T *f0 = id->f[0];
  real_T *f1 = id->f[1];
  real_T *f2 = id->f[2];
  real_T hB[3];
  int_T i;
  int_T nXc = 2;
  rtsiSetSimTimeStep(si,MINOR_TIME_STEP);

  /* Save the state values at time t in y, we'll use x as ynew. */
  (void) memcpy(y, x,
                (uint_T)nXc*sizeof(real_T));

  /* Assumes that rtsiSetT and ModelOutputs are up-to-date */
  /* f0 = f(t,y) */
  rtsiSetdX(si, f0);
  FOC_Model_derivatives();

  /* f(:,2) = feval(odefile, t + hA(1), y + f*hB(:,1), args(:)(*)); */
  hB[0] = h * rt_ODE3_B[0][0];
  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (f0[i]*hB[0]);
  }

  rtsiSetT(si, t + h*rt_ODE3_A[0]);
  rtsiSetdX(si, f1);
  FOC_Model_step();
  FOC_Model_derivatives();

  /* f(:,3) = feval(odefile, t + hA(2), y + f*hB(:,2), args(:)(*)); */
  for (i = 0; i <= 1; i++) {
    hB[i] = h * rt_ODE3_B[1][i];
  }

  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (f0[i]*hB[0] + f1[i]*hB[1]);
  }

  rtsiSetT(si, t + h*rt_ODE3_A[1]);
  rtsiSetdX(si, f2);
  FOC_Model_step();
  FOC_Model_derivatives();

  /* tnew = t + hA(3);
     ynew = y + f*hB(:,3); */
  for (i = 0; i <= 2; i++) {
    hB[i] = h * rt_ODE3_B[2][i];
  }

  for (i = 0; i < nXc; i++) {
    x[i] = y[i] + (f0[i]*hB[0] + f1[i]*hB[1] + f2[i]*hB[2]);
  }

  rtsiSetT(si, tnew);
  rtsiSetSimTimeStep(si,MAJOR_TIME_STEP);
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

  /* Sum: '<S15>/Sum1' incorporates:
   *  Gain: '<S15>/Gain1'
   */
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
  real32_T Integrator;
  real32_T rtb_Add1_o;
  real32_T rtb_Gain2;
  real32_T rtb_IntegralGain;
  real32_T rtb_Integrator_bw;
  real32_T rtb_Merge1;
  real32_T rtb_Saturation;
  real32_T rtb_Sum;
  real32_T rtb_Switch;
  uint32_T speedloop_ELAPS_T;
  int8_T rtAction;
  int8_T tmp_0;
  boolean_T didZcEventOccur;
  boolean_T rtb_AND3_j;
  boolean_T tmp;
  if (rtmIsMajorTimeStep(rtM)) {
    /* set solver stop time */
    rtsiSetSolverStopTime(&rtM->solverInfo,((rtM->Timing.clockTick0+1)*
      rtM->Timing.stepSize0));
  }                                    /* end MajorTimeStep */

  /* Update absolute time of base rate at minor time step */
  if (rtmIsMinorTimeStep(rtM)) {
    rtM->Timing.t[0] = rtsiGetT(&rtM->solverInfo);
  }

  /* Outputs for Atomic SubSystem: '<Root>/FOC_Model' */
  if (rtmIsMajorTimeStep(rtM) &&
      rtM->Timing.TaskCounters.TID[1] == 0) {
    /* UnitDelay: '<S1>/Unit Delay' */
    rtDW.UnitDelay = rtDW.UnitDelay_DSTATE;
  }

  if (rtmIsMajorTimeStep(rtM) &&
      rtM->Timing.TaskCounters.TID[2] == 0) {
    /* FunctionCallGenerator: '<S1>/Function-Call Generator' incorporates:
     *  SubSystem: '<S1>/speedloop'
     */
    if (rtDW.speedloop_RESET_ELAPS_T) {
      speedloop_ELAPS_T = 0U;
    } else {
      speedloop_ELAPS_T = rtM->Timing.clockTick2 - rtDW.speedloop_PREV_T;
    }

    rtDW.speedloop_PREV_T = rtM->Timing.clockTick2;
    rtDW.speedloop_RESET_ELAPS_T = false;

    /* Sum: '<S3>/Sum2' incorporates:
     *  Inport: '<Root>/SpeedFd_in'
     *  Inport: '<Root>/SpeedRef'
     */
    rtb_IntegralGain = rtU.SpeedRef - rtU.SpeedFd_in;

    /* DiscreteIntegrator: '<S165>/Integrator' */
    if (rtDW.Integrator_SYSTEM_ENABLE != 0) {
      /* DiscreteIntegrator: '<S165>/Integrator' */
      Integrator = rtDW.Integrator_DSTATE_h;
    } else if ((rtDW.UnitDelay != 0.0) || (rtDW.Integrator_PrevResetState != 0))
    {
      /* DiscreteIntegrator: '<S165>/Integrator' */
      Integrator = 0.2831F;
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
    if (rtb_Merge1 > 2.0F) {
      /* Saturate: '<S172>/Saturation' */
      rtDW.Saturation_j = 2.0F;
      rtb_Merge1 -= 2.0F;
    } else {
      if (rtb_Merge1 < -2.0F) {
        /* Saturate: '<S172>/Saturation' */
        rtDW.Saturation_j = -2.0F;
      } else {
        /* Saturate: '<S172>/Saturation' */
        rtDW.Saturation_j = rtb_Merge1;
      }

      if (rtb_Merge1 >= -2.0F) {
        rtb_Merge1 = 0.0F;
      } else {
        rtb_Merge1 -= -2.0F;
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
      rtAction = 1;
    } else {
      rtAction = -1;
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
    rtb_AND3_j = ((rtb_Merge1 != 0.0F) && (rtAction == tmp_0));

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

    /* Update for DiscreteIntegrator: '<S165>/Integrator' */
    rtDW.Integrator_SYSTEM_ENABLE = 0U;
    rtDW.Integrator_DSTATE_h = Integrator;
    if (rtDW.UnitDelay > 0.0) {
      rtDW.Integrator_PrevResetState = 1;
    } else if (rtDW.UnitDelay < 0.0) {
      rtDW.Integrator_PrevResetState = -1;
    } else if (rtDW.UnitDelay == 0.0) {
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
  rtb_AND3_j = (rtmIsMajorTimeStep(rtM) &&
                rtM->Timing.TaskCounters.TID[1] == 0);
  if (rtb_AND3_j) {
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
        if (rtDW.temporalCounter_i1 >= 3000) {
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
        } else if (rtDW.temporalCounter_i1 >= 17000) {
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
    rtDW.Compare = (Motor_state == 3.0F);
  }

  /* SwitchCase: '<S2>/Switch Case' incorporates:
   *  Integrator: '<S2>/Integrator'
   *  Integrator: '<S2>/Integrator1'
   */
  tmp = rtsiIsModeUpdateTimeStep(&rtM->solverInfo);

  /* Integrator: '<S2>/Integrator1' */
  if (tmp) {
    didZcEventOccur = (rtDW.Compare && (rtPrevZCX.Integrator1_Reset_ZCE !=
      POS_ZCSIG));
    rtPrevZCX.Integrator1_Reset_ZCE = rtDW.Compare;

    /* evaluate zero-crossings */
    if (didZcEventOccur) {
      rtX.Integrator1_CSTATE = 0.0;
    }
  }

  if (rtb_AND3_j) {
    /* SwitchCase: '<S2>/Switch Case' */
    rtAction = -1;
    if (tmp) {
      switch ((int32_T)Motor_state) {
       case 1:
        rtAction = 0;
        break;

       case 2:
        rtAction = 1;
        break;

       case 3:
        rtAction = 2;
        break;

       case 4:
        rtAction = 3;
        break;
      }

      rtDW.SwitchCase_ActiveSubsystem = rtAction;
    } else {
      rtAction = rtDW.SwitchCase_ActiveSubsystem;
    }

    switch (rtAction) {
     case 0:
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

     case 1:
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
      rtDW.Merge2 = 1.0F;

      /* End of Outputs for SubSystem: '<S2>/If Action Subsystem1' */
      break;

     case 2:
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
       *  Integrator: '<S2>/Integrator1'
       *  Math: '<S2>/Math Function'
       *  SignalConversion generated from: '<S11>/Encoder_Theta'
       */
      rtDW.Merge = (real32_T)rt_modd_snf(rtX.Integrator1_CSTATE,
        6.2831853071795862);

      /* End of Outputs for SubSystem: '<S2>/If Action Subsystem3' */
      break;

     case 3:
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
      rtDW.Merge1 = rtDW.Saturation_j;

      /* End of Outputs for SubSystem: '<S2>/If Action Subsystem2' */
      break;
    }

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
      rtb_Integrator_bw = rtb_Merge1 - 6.23538303F;
    } else if (rtb_Merge1 >= -6.23538303F) {
      rtb_Integrator_bw = 0.0F;
    } else {
      rtb_Integrator_bw = rtb_Merge1 - -6.23538303F;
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
    if (rtb_Integrator_bw > 0.0F) {
      rtAction = 1;
    } else {
      rtAction = -1;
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
    if ((rtb_Integrator_bw != 0.0F) && (rtAction == tmp_0)) {
      rtb_Switch = 0.0F;
    } else {
      rtb_Switch = rtb_Sum;
    }

    /* End of Switch: '<S45>/Switch' */

    /* Saturate: '<S62>/Saturation' */
    if (rtb_Merge1 > 6.23538303F) {
      rtb_Saturation = 6.23538303F;
    } else if (rtb_Merge1 < -6.23538303F) {
      rtb_Saturation = -6.23538303F;
    } else {
      rtb_Saturation = rtb_Merge1;
    }

    /* End of Saturate: '<S62>/Saturation' */

    /* Outputs for Atomic SubSystem: '<S2>/Park' */
    /* Sum: '<S14>/Sum7' incorporates:
     *  Product: '<S12>/Product2'
     *  Product: '<S12>/Product3'
     *  Sum: '<S12>/Add1'
     */
    rtb_Integrator_bw = rtDW.Merge1 - (rtb_Gain2 * Integrator - rtb_Add1_o *
      rtb_IntegralGain);

    /* End of Outputs for SubSystem: '<S2>/Park' */

    /* Product: '<S106>/IProd Out' incorporates:
     *  Constant: '<S14>/Constant2'
     */
    rtb_Merge1 = rtb_Integrator_bw * CurrKPKI.CurrKi;

    /* Sum: '<S118>/Sum' incorporates:
     *  Constant: '<S14>/Constant1'
     *  DiscreteIntegrator: '<S109>/Integrator'
     *  Product: '<S114>/PProd Out'
     */
    rtb_Sum = rtb_Integrator_bw * CurrKPKI.CurrKp + rtDW.Integrator_DSTATE_b;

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
      rtAction = 1;
    } else {
      rtAction = -1;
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
    if ((rtb_Add1_o != 0.0F) && (rtAction == tmp_0)) {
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
    SVPWM(rtb_Saturation * Integrator - rtb_Sum * rtb_IntegralGain,
          rtb_Saturation * rtb_IntegralGain + rtb_Sum * Integrator, rtU.v_bus,
          rtY.tABC);

    /* End of Outputs for SubSystem: '<S2>/AntiPark' */
    /* End of Outputs for SubSystem: '<S2>/SVPWM' */
  }

  /* Integrator: '<S2>/Integrator' */
  if (tmp) {
    didZcEventOccur = (rtDW.Compare && (rtPrevZCX.Integrator_Reset_ZCE !=
      POS_ZCSIG));
    rtPrevZCX.Integrator_Reset_ZCE = rtDW.Compare;

    /* evaluate zero-crossings */
    if (didZcEventOccur) {
      rtX.Integrator_CSTATE = 0.0;
    }
  }

  /* Saturate: '<S2>/Saturation' incorporates:
   *  Integrator: '<S2>/Integrator'
   */
  if (rtX.Integrator_CSTATE > 200.0) {
    /* Saturate: '<S2>/Saturation' */
    rtDW.Saturation = 200.0;
  } else if (rtX.Integrator_CSTATE < -200.0) {
    /* Saturate: '<S2>/Saturation' */
    rtDW.Saturation = -200.0;
  } else {
    /* Saturate: '<S2>/Saturation' */
    rtDW.Saturation = rtX.Integrator_CSTATE;
  }

  /* End of Saturate: '<S2>/Saturation' */
  /* End of Outputs for SubSystem: '<S1>/currloop' */
  /* End of Outputs for SubSystem: '<Root>/FOC_Model' */
  if (rtmIsMajorTimeStep(rtM)) {
    /* Update for Atomic SubSystem: '<Root>/FOC_Model' */
    if (rtmIsMajorTimeStep(rtM) &&
        rtM->Timing.TaskCounters.TID[1] == 0) {
      /* Update for UnitDelay: '<S1>/Unit Delay' */
      rtDW.UnitDelay_DSTATE = rtDW.SpeedReset;
    }

    /* End of Update for SubSystem: '<Root>/FOC_Model' */
  }                                    /* end MajorTimeStep */

  if (rtmIsMajorTimeStep(rtM)) {
    rt_ertODEUpdateContinuousStates(&rtM->solverInfo);

    /* Update absolute time for base rate */
    /* The "clockTick0" counts the number of times the code of this task has
     * been executed. The absolute time is the multiplication of "clockTick0"
     * and "Timing.stepSize0". Size of "clockTick0" ensures timer will not
     * overflow during the application lifespan selected.
     */
    ++rtM->Timing.clockTick0;
    rtM->Timing.t[0] = rtsiGetSolverStopTime(&rtM->solverInfo);

    {
      /* Update absolute timer for sample time: [0.0001s, 0.0s] */
      /* The "clockTick1" counts the number of times the code of this task has
       * been executed. The resolution of this integer timer is 0.0001, which is the step size
       * of the task. Size of "clockTick1" ensures timer will not overflow during the
       * application lifespan selected.
       */
      rtM->Timing.clockTick1++;
    }

    if (rtmIsMajorTimeStep(rtM) &&
        rtM->Timing.TaskCounters.TID[2] == 0) {
      /* Update absolute timer for sample time: [0.001s, 0.0s] */
      /* The "clockTick2" counts the number of times the code of this task has
       * been executed. The resolution of this integer timer is 0.001, which is the step size
       * of the task. Size of "clockTick2" ensures timer will not overflow during the
       * application lifespan selected.
       */
      rtM->Timing.clockTick2++;
    }

    rate_scheduler();
  }                                    /* end MajorTimeStep */
}

/* Derivatives for root system: '<Root>' */
void FOC_Model_derivatives(void)
{
  XDot *_rtXdot;
  _rtXdot = ((XDot *) rtM->derivs);

  /* Derivatives for Atomic SubSystem: '<Root>/FOC_Model' */
  /* Derivatives for Atomic SubSystem: '<S1>/currloop' */
  /* Derivatives for Integrator: '<S2>/Integrator1' */
  _rtXdot->Integrator1_CSTATE = rtDW.Saturation;

  /* Derivatives for Integrator: '<S2>/Integrator' incorporates:
   *  Constant: '<S2>/Constant2'
   */
  _rtXdot->Integrator_CSTATE = 20.0;

  /* End of Derivatives for SubSystem: '<S1>/currloop' */
  /* End of Derivatives for SubSystem: '<Root>/FOC_Model' */
}

/* Model initialize function */
void FOC_Model_initialize(void)
{
  /* Registration code */
  {
    /* Setup solver object */
    rtsiSetSimTimeStepPtr(&rtM->solverInfo, &rtM->Timing.simTimeStep);
    rtsiSetTPtr(&rtM->solverInfo, &rtmGetTPtr(rtM));
    rtsiSetStepSizePtr(&rtM->solverInfo, &rtM->Timing.stepSize0);
    rtsiSetdXPtr(&rtM->solverInfo, &rtM->derivs);
    rtsiSetContStatesPtr(&rtM->solverInfo, (real_T **) &rtM->contStates);
    rtsiSetNumContStatesPtr(&rtM->solverInfo, &rtM->Sizes.numContStates);
    rtsiSetNumPeriodicContStatesPtr(&rtM->solverInfo,
      &rtM->Sizes.numPeriodicContStates);
    rtsiSetPeriodicContStateIndicesPtr(&rtM->solverInfo,
      &rtM->periodicContStateIndices);
    rtsiSetPeriodicContStateRangesPtr(&rtM->solverInfo,
      &rtM->periodicContStateRanges);
    rtsiSetContStateDisabledPtr(&rtM->solverInfo, (boolean_T**)
      &rtM->contStateDisabled);
    rtsiSetErrorStatusPtr(&rtM->solverInfo, (&rtmGetErrorStatus(rtM)));
    rtsiSetRTModelPtr(&rtM->solverInfo, rtM);
  }

  rtsiSetSimTimeStep(&rtM->solverInfo, MAJOR_TIME_STEP);
  rtsiSetIsMinorTimeStepWithModeChange(&rtM->solverInfo, false);
  rtsiSetIsContModeFrozen(&rtM->solverInfo, false);
  rtM->intgData.y = rtM->odeY;
  rtM->intgData.f[0] = rtM->odeF[0];
  rtM->intgData.f[1] = rtM->odeF[1];
  rtM->intgData.f[2] = rtM->odeF[2];
  rtM->contStates = ((X *) &rtX);
  rtM->contStateDisabled = ((XDis *) &rtXDis);
  rtM->Timing.tStart = (0.0);
  rtsiSetSolverData(&rtM->solverInfo, (void *)&rtM->intgData);
  rtsiSetSolverName(&rtM->solverInfo,"ode3");
  rtmSetTPtr(rtM, &rtM->Timing.tArray[0]);
  rtM->Timing.stepSize0 = 0.0001;
  rtPrevZCX.Integrator1_Reset_ZCE = UNINITIALIZED_ZCSIG;
  rtPrevZCX.Integrator_Reset_ZCE = UNINITIALIZED_ZCSIG;

  /* SystemInitialize for Atomic SubSystem: '<Root>/FOC_Model' */
  /* SystemInitialize for FunctionCallGenerator: '<S1>/Function-Call Generator' incorporates:
   *  SubSystem: '<S1>/speedloop'
   */
  /* InitializeConditions for DiscreteIntegrator: '<S165>/Integrator' */
  rtDW.Integrator_DSTATE_h = 0.2831F;

  /* End of SystemInitialize for FunctionCallGenerator: '<S1>/Function-Call Generator' */

  /* SystemInitialize for Atomic SubSystem: '<S1>/currloop' */
  /* Start for SwitchCase: '<S2>/Switch Case' */
  rtDW.SwitchCase_ActiveSubsystem = -1;

  /* InitializeConditions for Integrator: '<S2>/Integrator1' */
  rtX.Integrator1_CSTATE = 0.0;

  /* InitializeConditions for Integrator: '<S2>/Integrator' */
  rtX.Integrator_CSTATE = 0.0;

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
