/*
 * File: FOC_Model.c
 *
 * Code generated for Simulink model 'FOC_Model'.
 *
 * Model version                  : 9.8
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Sun Nov 22 19:47:20 2026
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

/* Named constants for Chart: '<S2>/Chart' */
#define IN_AlignStage                  ((uint8_T)1U)
#define IN_IDLE                        ((uint8_T)2U)
#define IN_RunStage                    ((uint8_T)3U)

/* Exported block signals */
real32_T Motor_state;                  /* '<S2>/Chart' */
real32_T SpeedFd;                      /* '<S126>/Gain' */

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

/* Block signals and states (default storage) */
DW rtDW;

/* External inputs (root inport signals with default storage) */
ExtU rtU;

/* External outputs (root outports fed by signals with default storage) */
ExtY rtY;

/* Real-time model */
static RT_MODEL rtM_;
RT_MODEL *const rtM = &rtM_;
static void SVPWM(real32_T rtu_Valpha, real32_T rtu_Vbeta, real32_T rtu_v_bus,
                  real32_T rty_tABC[3]);
static void rate_scheduler(void);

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

  /* Gain: '<S13>/Gain' */
  rtb_Min = -0.5F * rtu_Valpha;

  /* Gain: '<S13>/Gain1' */
  rtb_Sum1_a = 0.866025388F * rtu_Vbeta;

  /* Sum: '<S13>/Sum' */
  rtb_Sum_o = rtb_Min + rtb_Sum1_a;

  /* Sum: '<S13>/Sum1' */
  rtb_Sum1_a = rtb_Min - rtb_Sum1_a;

  /* Gain: '<S14>/Gain' incorporates:
   *  MinMax: '<S14>/Min'
   *  MinMax: '<S14>/Min1'
   *  Sum: '<S14>/Sum'
   */
  rtb_Min = (fminf(fminf(rtu_Valpha, rtb_Sum_o), rtb_Sum1_a) + fmaxf(fmaxf
              (rtu_Valpha, rtb_Sum_o), rtb_Sum1_a)) * -0.5F;

  /* Sum: '<S11>/Sum' */
  rty_tABC[0] = rtb_Min + rtu_Valpha;
  rty_tABC[1] = rtb_Min + rtb_Sum_o;
  rty_tABC[2] = rtb_Min + rtb_Sum1_a;

  /* Gain: '<S11>/PWM_HalfPeriod' incorporates:
   *  Constant: '<S11>/Constant'
   *  Gain: '<S11>/Gain'
   *  Product: '<S11>/Divide'
   *  Sum: '<S11>/Sum1'
   */
  rty_tABC[0] = (-rty_tABC[0] / rtu_v_bus + 0.5F) * 14400.0F;
  rty_tABC[1] = (-rty_tABC[1] / rtu_v_bus + 0.5F) * 14400.0F;
  rty_tABC[2] = (-rty_tABC[2] / rtu_v_bus + 0.5F) * 14400.0F;
}

/* Model step function */
void FOC_Model_step(void)
{
  real32_T Integrator;
  real32_T rtb_DeadZone;
  real32_T rtb_IProdOut;
  real32_T rtb_IntegralGain;
  real32_T rtb_Integrator_f;
  real32_T rtb_Merge1;
  real32_T rtb_Saturation;
  real32_T rtb_Saturation_k;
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

    /* DiscreteIntegrator: '<S163>/Integrator' incorporates:
     *  UnitDelay: '<S1>/Unit Delay'
     */
    if (rtDW.Integrator_SYSTEM_ENABLE != 0) {
      /* DiscreteIntegrator: '<S163>/Integrator' */
      Integrator = rtDW.Integrator_DSTATE_h;
    } else if ((rtDW.SpeedReset > 0.0) && (rtDW.Integrator_PrevResetState <= 0))
    {
      /* DiscreteIntegrator: '<S163>/Integrator' */
      Integrator = 0.0F;
    } else {
      /* DiscreteIntegrator: '<S163>/Integrator' */
      Integrator = (real32_T)(0.001 * (real_T)speedloop_ELAPS_T
        * rtDW.Integrator_PREV_U) + rtDW.Integrator_DSTATE_h;
    }

    /* End of DiscreteIntegrator: '<S163>/Integrator' */

    /* Sum: '<S172>/Sum' incorporates:
     *  Gain: '<S168>/Proportional Gain'
     */
    rtb_Merge1 = spd_kpki.spd_kp * rtb_IntegralGain + Integrator;

    /* Saturate: '<S170>/Saturation' incorporates:
     *  DeadZone: '<S155>/DeadZone'
     */
    if (rtb_Merge1 > 2.0F) {
      /* Saturate: '<S170>/Saturation' */
      rtDW.Saturation = 2.0F;
      rtb_Merge1 -= 2.0F;
    } else {
      if (rtb_Merge1 < -2.0F) {
        /* Saturate: '<S170>/Saturation' */
        rtDW.Saturation = -2.0F;
      } else {
        /* Saturate: '<S170>/Saturation' */
        rtDW.Saturation = rtb_Merge1;
      }

      if (rtb_Merge1 >= -2.0F) {
        rtb_Merge1 = 0.0F;
      } else {
        rtb_Merge1 -= -2.0F;
      }
    }

    /* End of Saturate: '<S170>/Saturation' */

    /* Gain: '<S160>/Integral Gain' */
    rtb_IntegralGain *= spd_kpki.spd_ki;

    /* Switch: '<S153>/Switch1' incorporates:
     *  Constant: '<S153>/Clamping_zero'
     *  Constant: '<S153>/Constant'
     *  Constant: '<S153>/Constant2'
     *  RelationalOperator: '<S153>/fix for DT propagation issue'
     */
    if (rtb_Merge1 > 0.0F) {
      tmp = 1;
    } else {
      tmp = -1;
    }

    /* Switch: '<S153>/Switch2' incorporates:
     *  Constant: '<S153>/Clamping_zero'
     *  Constant: '<S153>/Constant3'
     *  Constant: '<S153>/Constant4'
     *  RelationalOperator: '<S153>/fix for DT propagation issue1'
     */
    if (rtb_IntegralGain > 0.0F) {
      tmp_0 = 1;
    } else {
      tmp_0 = -1;
    }

    /* Logic: '<S153>/AND3' incorporates:
     *  Constant: '<S153>/Clamping_zero'
     *  RelationalOperator: '<S153>/Equal1'
     *  RelationalOperator: '<S153>/Relational Operator'
     *  Switch: '<S153>/Switch1'
     *  Switch: '<S153>/Switch2'
     */
    rtb_AND3_j = ((rtb_Merge1 != 0.0F) && (tmp == tmp_0));

    /* Sum: '<S126>/Sum1' incorporates:
     *  Inport: '<Root>/Encoder_Theta'
     *  UnitDelay: '<S126>/Unit Delay'
     */
    rtb_Merge1 = rtU.Encoder_Theta - rtDW.UnitDelay_DSTATE_g;

    /* If: '<S181>/If1' incorporates:
     *  Constant: '<S183>/2pi'
     *  Constant: '<S184>/2pi'
     *  Gain: '<S126>/Gain'
     *  Gain: '<S126>/Gain1'
     *  Gain: '<S182>/Gain'
     *  Gain: '<S183>/Gain'
     *  Gain: '<S184>/Gain'
     *  Sum: '<S183>/Subtract1'
     *  Sum: '<S184>/Subtract1'
     */
    if (rtb_Merge1 > 4.2F) {
      /* Outputs for IfAction SubSystem: '<S181>/If Action Subsystem2' incorporates:
       *  ActionPort: '<S183>/Action Port'
       */
      rtb_Merge1 = (rtb_Merge1 - 6.28318501F) * 1000.0F;

      /* End of Outputs for SubSystem: '<S181>/If Action Subsystem2' */
    } else if (rtb_Merge1 < -4.2F) {
      /* Outputs for IfAction SubSystem: '<S181>/If Action Subsystem3' incorporates:
       *  ActionPort: '<S184>/Action Port'
       */
      rtb_Merge1 = (rtb_Merge1 + 6.28318501F) * 1000.0F;

      /* End of Outputs for SubSystem: '<S181>/If Action Subsystem3' */
    } else {
      /* Outputs for IfAction SubSystem: '<S181>/If Action Subsystem1' incorporates:
       *  ActionPort: '<S182>/Action Port'
       */
      rtb_Merge1 *= 1000.0F;

      /* End of Outputs for SubSystem: '<S181>/If Action Subsystem1' */
    }

    SpeedFd = 1.0F / motor.Pn * (9.54929638F * rtb_Merge1);

    /* End of If: '<S181>/If1' */

    /* Update for DiscreteIntegrator: '<S163>/Integrator' incorporates:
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

    /* Switch: '<S153>/Switch' */
    if (rtb_AND3_j) {
      /* Update for DiscreteIntegrator: '<S163>/Integrator' incorporates:
       *  Constant: '<S153>/Constant1'
       */
      rtDW.Integrator_PREV_U = 0.0F;
    } else {
      /* Update for DiscreteIntegrator: '<S163>/Integrator' */
      rtDW.Integrator_PREV_U = rtb_IntegralGain;
    }

    /* End of Switch: '<S153>/Switch' */

    /* Update for UnitDelay: '<S126>/Unit Delay' incorporates:
     *  Inport: '<Root>/Encoder_Theta'
     */
    rtDW.UnitDelay_DSTATE_g = rtU.Encoder_Theta;

    /* End of Outputs for FunctionCallGenerator: '<S1>/Function-Call Generator' */
  }

  /* Outputs for Atomic SubSystem: '<S1>/currloop' */
  /* Chart: '<S2>/Chart' incorporates:
   *  Inport: '<Root>/Motor_OnOff'
   */
  if (rtDW.temporalCounter_i1 < 2047) {
    rtDW.temporalCounter_i1++;
  }

  if (rtDW.is_active_c3_FOC_Model == 0) {
    rtDW.is_active_c3_FOC_Model = 1U;
    rtDW.is_c3_FOC_Model = IN_IDLE;
  } else {
    switch (rtDW.is_c3_FOC_Model) {
     case IN_AlignStage:
      if (rtDW.temporalCounter_i1 >= 2000) {
        rtDW.is_c3_FOC_Model = IN_RunStage;
      } else if (rtU.Motor_OnOff == 0.0F) {
        rtDW.is_c3_FOC_Model = IN_IDLE;
      } else {
        Motor_state = 2.0F;
      }
      break;

     case IN_IDLE:
      if (rtU.Motor_OnOff == 1.0F) {
        rtDW.temporalCounter_i1 = 0U;
        rtDW.is_c3_FOC_Model = IN_AlignStage;
        rtDW.SpeedReset = 0.0;
      } else {
        Motor_state = 1.0F;
      }
      break;

     default:
      /* case IN_RunStage: */
      if (rtU.Motor_OnOff == 0.0F) {
        rtDW.is_c3_FOC_Model = IN_IDLE;
      } else {
        Motor_state = 3.0F;
        rtDW.SpeedReset = 1.0;
      }
      break;
    }
  }

  /* End of Chart: '<S2>/Chart' */

  /* SwitchCase: '<S2>/Switch Case' */
  switch ((int32_T)Motor_state) {
   case 1:
    /* Outputs for IfAction SubSystem: '<S2>/If Action Subsystem' incorporates:
     *  ActionPort: '<S7>/Action Port'
     */
    /* Merge: '<S2>/Merge' incorporates:
     *  Constant: '<S7>/Constant'
     *  SignalConversion generated from: '<S7>/theta_fd'
     */
    rtDW.Merge = 0.0F;

    /* Merge: '<S2>/Merge1' incorporates:
     *  Constant: '<S7>/Constant1'
     *  SignalConversion generated from: '<S7>/iq_ref'
     */
    rtDW.Merge1 = 0.0F;

    /* Merge: '<S2>/Merge2' incorporates:
     *  Constant: '<S7>/Constant2'
     *  SignalConversion generated from: '<S7>/id_ref'
     */
    rtDW.Merge2 = 0.0F;

    /* End of Outputs for SubSystem: '<S2>/If Action Subsystem' */
    break;

   case 2:
    /* Outputs for IfAction SubSystem: '<S2>/If Action Subsystem1' incorporates:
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
    rtDW.Merge2 = 2.0F;

    /* End of Outputs for SubSystem: '<S2>/If Action Subsystem1' */
    break;

   case 3:
    /* Outputs for IfAction SubSystem: '<S2>/If Action Subsystem2' incorporates:
     *  ActionPort: '<S9>/Action Port'
     */
    /* Merge: '<S2>/Merge2' incorporates:
     *  Constant: '<S9>/Constant2'
     *  SignalConversion generated from: '<S9>/id_ref'
     */
    rtDW.Merge2 = 0.0F;

    /* Merge: '<S2>/Merge' incorporates:
     *  Inport: '<Root>/Encoder_Theta'
     *  SignalConversion generated from: '<S9>/Encoder_Theta'
     */
    rtDW.Merge = rtU.Encoder_Theta;

    /* Merge: '<S2>/Merge1' incorporates:
     *  SignalConversion generated from: '<S9>/iq'
     */
    rtDW.Merge1 = rtDW.Saturation;

    /* End of Outputs for SubSystem: '<S2>/If Action Subsystem2' */
    break;
  }

  /* End of SwitchCase: '<S2>/Switch Case' */

  /* Trigonometry: '<S2>/SinCos1' */
  rtb_IntegralGain = cosf(rtDW.Merge);

  /* Sum: '<S6>/Add1' incorporates:
   *  Gain: '<S6>/Gain'
   *  Gain: '<S6>/Gain1'
   *  Inport: '<Root>/ia'
   *  Inport: '<Root>/ib'
   *  Inport: '<Root>/ic'
   *  Sum: '<S6>/Add'
   */
  rtb_Integrator_f = 0.666666687F * rtU.ia - (rtU.ib + rtU.ic) * 0.333333343F;

  /* Gain: '<S6>/Gain2' incorporates:
   *  Inport: '<Root>/ib'
   *  Inport: '<Root>/ic'
   *  Sum: '<S6>/Add2'
   */
  Integrator = (rtU.ib - rtU.ic) * 0.577350259F;

  /* Trigonometry: '<S2>/SinCos' */
  rtb_Merge1 = sinf(rtDW.Merge);

  /* Sum: '<S12>/Sum1' incorporates:
   *  Product: '<S10>/Product'
   *  Product: '<S10>/Product1'
   *  Sum: '<S10>/Add'
   */
  rtb_IProdOut = rtDW.Merge2 - (rtb_Integrator_f * rtb_IntegralGain + Integrator
    * rtb_Merge1);

  /* Sum: '<S62>/Sum' incorporates:
   *  Constant: '<S12>/Constant3'
   *  DiscreteIntegrator: '<S53>/Integrator'
   *  Product: '<S58>/PProd Out'
   */
  rtb_DeadZone = rtb_IProdOut * CurrKPKI.CurrKp + rtDW.Integrator_DSTATE;

  /* Saturate: '<S60>/Saturation' */
  if (rtb_DeadZone > 6.23538303F) {
    rtb_Saturation = 6.23538303F;
  } else if (rtb_DeadZone < -6.23538303F) {
    rtb_Saturation = -6.23538303F;
  } else {
    rtb_Saturation = rtb_DeadZone;
  }

  /* End of Saturate: '<S60>/Saturation' */

  /* Sum: '<S12>/Sum7' incorporates:
   *  Product: '<S10>/Product2'
   *  Product: '<S10>/Product3'
   *  Sum: '<S10>/Add1'
   */
  Integrator = rtDW.Merge1 - (Integrator * rtb_IntegralGain - rtb_Integrator_f *
    rtb_Merge1);

  /* Sum: '<S116>/Sum' incorporates:
   *  Constant: '<S12>/Constant1'
   *  DiscreteIntegrator: '<S107>/Integrator'
   *  Product: '<S112>/PProd Out'
   */
  rtb_Integrator_f = Integrator * CurrKPKI.CurrKp + rtDW.Integrator_DSTATE_b;

  /* Saturate: '<S114>/Saturation' */
  if (rtb_Integrator_f > 6.23538303F) {
    rtb_Saturation_k = 6.23538303F;
  } else if (rtb_Integrator_f < -6.23538303F) {
    rtb_Saturation_k = -6.23538303F;
  } else {
    rtb_Saturation_k = rtb_Integrator_f;
  }

  /* End of Saturate: '<S114>/Saturation' */

  /* Outputs for Atomic SubSystem: '<S2>/SVPWM' */
  /* Sum: '<S4>/Add' incorporates:
   *  Inport: '<Root>/v_bus'
   *  Outport: '<Root>/tABC'
   *  Product: '<S4>/Product'
   *  Product: '<S4>/Product1'
   *  Product: '<S4>/Product2'
   *  Product: '<S4>/Product3'
   *  Sum: '<S4>/Add1'
   */
  SVPWM(rtb_Saturation * rtb_IntegralGain - rtb_Saturation_k * rtb_Merge1,
        rtb_Saturation * rtb_Merge1 + rtb_Saturation_k * rtb_IntegralGain,
        rtU.v_bus, rtY.tABC);

  /* End of Outputs for SubSystem: '<S2>/SVPWM' */

  /* DeadZone: '<S99>/DeadZone' */
  if (rtb_Integrator_f > 6.23538303F) {
    rtb_Integrator_f -= 6.23538303F;
  } else if (rtb_Integrator_f >= -6.23538303F) {
    rtb_Integrator_f = 0.0F;
  } else {
    rtb_Integrator_f -= -6.23538303F;
  }

  /* End of DeadZone: '<S99>/DeadZone' */

  /* Product: '<S104>/IProd Out' incorporates:
   *  Constant: '<S12>/Constant2'
   */
  Integrator *= CurrKPKI.CurrKi;

  /* DeadZone: '<S45>/DeadZone' */
  if (rtb_DeadZone > 6.23538303F) {
    rtb_DeadZone -= 6.23538303F;
  } else if (rtb_DeadZone >= -6.23538303F) {
    rtb_DeadZone = 0.0F;
  } else {
    rtb_DeadZone -= -6.23538303F;
  }

  /* End of DeadZone: '<S45>/DeadZone' */

  /* Product: '<S50>/IProd Out' incorporates:
   *  Constant: '<S12>/Constant4'
   */
  rtb_IProdOut *= CurrKPKI.CurrKi;

  /* Switch: '<S43>/Switch1' incorporates:
   *  Constant: '<S43>/Clamping_zero'
   *  Constant: '<S43>/Constant'
   *  Constant: '<S43>/Constant2'
   *  RelationalOperator: '<S43>/fix for DT propagation issue'
   */
  if (rtb_DeadZone > 0.0F) {
    tmp = 1;
  } else {
    tmp = -1;
  }

  /* Switch: '<S43>/Switch2' incorporates:
   *  Constant: '<S43>/Clamping_zero'
   *  Constant: '<S43>/Constant3'
   *  Constant: '<S43>/Constant4'
   *  RelationalOperator: '<S43>/fix for DT propagation issue1'
   */
  if (rtb_IProdOut > 0.0F) {
    tmp_0 = 1;
  } else {
    tmp_0 = -1;
  }

  /* Switch: '<S43>/Switch' incorporates:
   *  Constant: '<S43>/Clamping_zero'
   *  Constant: '<S43>/Constant1'
   *  Logic: '<S43>/AND3'
   *  RelationalOperator: '<S43>/Equal1'
   *  RelationalOperator: '<S43>/Relational Operator'
   *  Switch: '<S43>/Switch1'
   *  Switch: '<S43>/Switch2'
   */
  if ((rtb_DeadZone != 0.0F) && (tmp == tmp_0)) {
    rtb_IProdOut = 0.0F;
  }

  /* Update for DiscreteIntegrator: '<S53>/Integrator' incorporates:
   *  Switch: '<S43>/Switch'
   */
  rtDW.Integrator_DSTATE += 0.0001F * rtb_IProdOut;

  /* Switch: '<S97>/Switch1' incorporates:
   *  Constant: '<S97>/Clamping_zero'
   *  Constant: '<S97>/Constant'
   *  Constant: '<S97>/Constant2'
   *  RelationalOperator: '<S97>/fix for DT propagation issue'
   */
  if (rtb_Integrator_f > 0.0F) {
    tmp = 1;
  } else {
    tmp = -1;
  }

  /* Switch: '<S97>/Switch2' incorporates:
   *  Constant: '<S97>/Clamping_zero'
   *  Constant: '<S97>/Constant3'
   *  Constant: '<S97>/Constant4'
   *  RelationalOperator: '<S97>/fix for DT propagation issue1'
   */
  if (Integrator > 0.0F) {
    tmp_0 = 1;
  } else {
    tmp_0 = -1;
  }

  /* Switch: '<S97>/Switch' incorporates:
   *  Constant: '<S97>/Clamping_zero'
   *  Constant: '<S97>/Constant1'
   *  Logic: '<S97>/AND3'
   *  RelationalOperator: '<S97>/Equal1'
   *  RelationalOperator: '<S97>/Relational Operator'
   *  Switch: '<S97>/Switch1'
   *  Switch: '<S97>/Switch2'
   */
  if ((rtb_Integrator_f != 0.0F) && (tmp == tmp_0)) {
    Integrator = 0.0F;
  }

  /* Update for DiscreteIntegrator: '<S107>/Integrator' incorporates:
   *  Switch: '<S97>/Switch'
   */
  rtDW.Integrator_DSTATE_b += 0.0001F * Integrator;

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
  /* InitializeConditions for DiscreteIntegrator: '<S163>/Integrator' */
  rtDW.Integrator_PrevResetState = 2;

  /* End of SystemInitialize for FunctionCallGenerator: '<S1>/Function-Call Generator' */
  /* End of SystemInitialize for SubSystem: '<Root>/FOC_Model' */

  /* Enable for Atomic SubSystem: '<Root>/FOC_Model' */
  /* Enable for FunctionCallGenerator: '<S1>/Function-Call Generator' incorporates:
   *  SubSystem: '<S1>/speedloop'
   */
  rtDW.speedloop_RESET_ELAPS_T = true;

  /* Enable for DiscreteIntegrator: '<S163>/Integrator' */
  rtDW.Integrator_SYSTEM_ENABLE = 1U;

  /* End of Enable for FunctionCallGenerator: '<S1>/Function-Call Generator' */
  /* End of Enable for SubSystem: '<Root>/FOC_Model' */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
