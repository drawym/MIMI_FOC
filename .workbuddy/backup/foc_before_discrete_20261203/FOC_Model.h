/*
 * File: FOC_Model.h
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

#ifndef FOC_Model_h_
#define FOC_Model_h_
#ifndef FOC_Model_COMMON_INCLUDES_
#define FOC_Model_COMMON_INCLUDES_
#include "rtwtypes.h"
#include "rtw_continuous.h"
#include "rtw_solver.h"
#include "math.h"
#endif                                 /* FOC_Model_COMMON_INCLUDES_ */

#include <string.h>
#include "zero_crossing_types.h"

/* Macros for accessing real-time model data structure */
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
#define rtmGetT(rtm)                   (rtmGetTPtr((rtm))[0])
#endif

#ifndef rtmGetTPtr
#define rtmGetTPtr(rtm)                ((rtm)->Timing.t)
#endif

#ifndef rtmGetTStart
#define rtmGetTStart(rtm)              ((rtm)->Timing.tStart)
#endif

/* Forward declaration for rtModel */
typedef struct tag_RTM RT_MODEL;

/* Block signals and states (default storage) for system '<Root>' */
typedef struct {
  real_T UnitDelay;                    /* '<S1>/Unit Delay' */
  real_T Saturation;                   /* '<S2>/Saturation' */
  real_T SpeedReset;                   /* '<S2>/Chart' */
  real_T UnitDelay_DSTATE;             /* '<S1>/Unit Delay' */
  real32_T Merge;                      /* '<S2>/Merge' */
  real32_T Merge1;                     /* '<S2>/Merge1' */
  real32_T Merge2;                     /* '<S2>/Merge2' */
  real32_T Saturation_j;               /* '<S172>/Saturation' */
  real32_T Integrator_DSTATE;          /* '<S55>/Integrator' */
  real32_T Integrator_DSTATE_b;        /* '<S109>/Integrator' */
  real32_T Integrator_DSTATE_h;        /* '<S165>/Integrator' */
  real32_T UnitDelay_DSTATE_g;         /* '<S128>/Unit Delay' */
  real32_T Integrator_PREV_U;          /* '<S165>/Integrator' */
  uint32_T speedloop_PREV_T;           /* '<S1>/speedloop' */
  uint16_T temporalCounter_i1;         /* '<S2>/Chart' */
  int8_T SwitchCase_ActiveSubsystem;   /* '<S2>/Switch Case' */
  int8_T Integrator_PrevResetState;    /* '<S165>/Integrator' */
  uint8_T is_active_c3_FOC_Model;      /* '<S2>/Chart' */
  uint8_T is_c3_FOC_Model;             /* '<S2>/Chart' */
  uint8_T Integrator_SYSTEM_ENABLE;    /* '<S165>/Integrator' */
  boolean_T Compare;                   /* '<S7>/Compare' */
  boolean_T speedloop_RESET_ELAPS_T;   /* '<S1>/speedloop' */
} DW;

/* Continuous states (default storage) */
typedef struct {
  real_T Integrator1_CSTATE;           /* '<S2>/Integrator1' */
  real_T Integrator_CSTATE;            /* '<S2>/Integrator' */
} X;

/* State derivatives (default storage) */
typedef struct {
  real_T Integrator1_CSTATE;           /* '<S2>/Integrator1' */
  real_T Integrator_CSTATE;            /* '<S2>/Integrator' */
} XDot;

/* State disabled  */
typedef struct {
  boolean_T Integrator1_CSTATE;        /* '<S2>/Integrator1' */
  boolean_T Integrator_CSTATE;         /* '<S2>/Integrator' */
} XDis;

/* Zero-crossing (trigger) state */
typedef struct {
  ZCSigState Integrator1_Reset_ZCE;    /* '<S2>/Integrator1' */
  ZCSigState Integrator_Reset_ZCE;     /* '<S2>/Integrator' */
} PrevZCX;

#ifndef ODE3_INTG
#define ODE3_INTG

/* ODE3 Integration Data */
typedef struct {
  real_T *y;                           /* output */
  real_T *f[3];                        /* derivatives */
} ODE3_IntgData;

#endif

/* External inputs (root inport signals with default storage) */
typedef struct {
  real32_T ia;                         /* '<Root>/ia' */
  real32_T ib;                         /* '<Root>/ib' */
  real32_T ic;                         /* '<Root>/ic' */
  real32_T v_bus;                      /* '<Root>/v_bus' */
  real32_T Motor_OnOff;                /* '<Root>/Motor_OnOff' */
  real32_T SpeedRef;                   /* '<Root>/SpeedRef' */
  real32_T Encoder_Theta;              /* '<Root>/Encoder_Theta' */
  real32_T SpeedFd_in;                 /* '<Root>/SpeedFd_in' */
} ExtU;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  real32_T tABC[3];                    /* '<Root>/tABC' */
} ExtY;

/* Type definition for custom storage class: Struct */
typedef struct CurrKPKI_tag {
  real32_T CurrKi;                     /* Referenced by:
                                        * '<S14>/Constant2'
                                        * '<S14>/Constant4'
                                        */
  real32_T CurrKp;                     /* Referenced by:
                                        * '<S14>/Constant1'
                                        * '<S14>/Constant3'
                                        */
} CurrKPKI_type;

typedef struct motor_tag {
  real32_T Pn;                         /* Referenced by: '<S128>/Gain' */
} motor_type;

typedef struct spd_kpki_tag {
  real32_T spd_ki;                   /* Referenced by: '<S162>/Integral Gain' */
  real32_T spd_kp;               /* Referenced by: '<S170>/Proportional Gain' */
} spd_kpki_type;

/* Real-time Model Data Structure */
struct tag_RTM {
  const char_T *errorStatus;
  RTWSolverInfo solverInfo;
  X *contStates;
  int_T *periodicContStateIndices;
  real_T *periodicContStateRanges;
  real_T *derivs;
  XDis *contStateDisabled;
  boolean_T zCCacheNeedsReset;
  boolean_T derivCacheNeedsReset;
  boolean_T CTOutputIncnstWithState;
  real_T odeY[2];
  real_T odeF[3][2];
  ODE3_IntgData intgData;

  /*
   * Sizes:
   * The following substructure contains sizes information
   * for many of the model attributes such as inputs, outputs,
   * dwork, sample times, etc.
   */
  struct {
    int_T numContStates;
    int_T numPeriodicContStates;
    int_T numSampTimes;
  } Sizes;

  /*
   * Timing:
   * The following substructure contains information regarding
   * the timing information for the model.
   */
  struct {
    uint32_T clockTick0;
    time_T stepSize0;
    uint32_T clockTick1;
    uint32_T clockTick2;
    struct {
      uint8_T TID[3];
    } TaskCounters;

    time_T tStart;
    SimTimeStep simTimeStep;
    boolean_T stopRequestedFlag;
    time_T *t;
    time_T tArray[3];
  } Timing;
};

/* Continuous states (default storage) */
extern X rtX;

/* Disabled states (default storage) */
extern XDis rtXDis;

/* Block signals and states (default storage) */
extern DW rtDW;

/* Zero-crossing (trigger) state */
extern PrevZCX rtPrevZCX;

/* External inputs (root inport signals with default storage) */
extern ExtU rtU;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY rtY;

/*
 * Exported Global Signals
 *
 * Note: Exported global signals are block signals with an exported global
 * storage class designation.  Code generation will declare the memory for
 * these signals and export their symbols.
 *
 */
extern real32_T Motor_state;           /* '<S2>/Chart' */
extern real32_T SpeedFd;               /* '<S128>/Gain' */

/* Model entry point functions */
extern void FOC_Model_initialize(void);
extern void FOC_Model_step(void);

/* Exported data declaration */

/* Declaration for custom storage class: Struct */
extern CurrKPKI_type CurrKPKI;
extern motor_type motor;
extern spd_kpki_type spd_kpki;

/* Real-time Model object */
extern RT_MODEL *const rtM;

/*-
 * These blocks were eliminated from the model due to optimizations:
 *
 * Block '<S1>/Scope2' : Unused code path elimination
 * Block '<S2>/Scope1' : Unused code path elimination
 * Block '<S2>/Scope10' : Unused code path elimination
 * Block '<S2>/Scope11' : Unused code path elimination
 * Block '<S2>/Scope2' : Unused code path elimination
 * Block '<S2>/Scope3' : Unused code path elimination
 * Block '<S2>/Scope4' : Unused code path elimination
 * Block '<S2>/Scope5' : Unused code path elimination
 * Block '<S2>/Scope6' : Unused code path elimination
 * Block '<S2>/Scope7' : Unused code path elimination
 * Block '<S2>/Scope8' : Unused code path elimination
 * Block '<S2>/Scope9' : Unused code path elimination
 * Block '<S14>/Scope' : Unused code path elimination
 * Block '<S3>/Scope' : Unused code path elimination
 * Block '<S3>/Scope1' : Unused code path elimination
 * Block '<S183>/Scope' : Unused code path elimination
 * Block '<S128>/Scope' : Unused code path elimination
 * Block '<S128>/Scope1' : Unused code path elimination
 * Block '<S2>/Data Type Conversion3' : Eliminate redundant data type conversion
 * Block '<S2>/Data Type Conversion4' : Eliminate redundant data type conversion
 */

/*-
 * The generated code includes comments that allow you to trace directly
 * back to the appropriate location in the model.  The basic format
 * is <system>/block_name, where system is the system number (uniquely
 * assigned by Simulink) and block_name is the name of the block.
 *
 * Note that this particular code originates from a subsystem build,
 * and has its own system numbers different from the parent model.
 * Refer to the system hierarchy for this subsystem below, and use the
 * MATLAB hilite_system command to trace the generated code back
 * to the parent model.  For example,
 *
 * hilite_system('speedloop/FOC_Model')    - opens subsystem speedloop/FOC_Model
 * hilite_system('speedloop/FOC_Model/Kp') - opens and selects block Kp
 *
 * Here is the system hierarchy for this model
 *
 * '<Root>' : 'speedloop'
 * '<S1>'   : 'speedloop/FOC_Model'
 * '<S2>'   : 'speedloop/FOC_Model/currloop'
 * '<S3>'   : 'speedloop/FOC_Model/speedloop'
 * '<S4>'   : 'speedloop/FOC_Model/currloop/AntiPark'
 * '<S5>'   : 'speedloop/FOC_Model/currloop/Chart'
 * '<S6>'   : 'speedloop/FOC_Model/currloop/Clark'
 * '<S7>'   : 'speedloop/FOC_Model/currloop/Cmp_MotorState3'
 * '<S8>'   : 'speedloop/FOC_Model/currloop/If Action Subsystem'
 * '<S9>'   : 'speedloop/FOC_Model/currloop/If Action Subsystem1'
 * '<S10>'  : 'speedloop/FOC_Model/currloop/If Action Subsystem2'
 * '<S11>'  : 'speedloop/FOC_Model/currloop/If Action Subsystem3'
 * '<S12>'  : 'speedloop/FOC_Model/currloop/Park'
 * '<S13>'  : 'speedloop/FOC_Model/currloop/SVPWM'
 * '<S14>'  : 'speedloop/FOC_Model/currloop/idq_Controller'
 * '<S15>'  : 'speedloop/FOC_Model/currloop/SVPWM/AntiClark'
 * '<S16>'  : 'speedloop/FOC_Model/currloop/SVPWM/ei_t'
 * '<S17>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1'
 * '<S18>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2'
 * '<S19>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Anti-windup'
 * '<S20>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/D Gain'
 * '<S21>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/External Derivative'
 * '<S22>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Filter'
 * '<S23>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Filter ICs'
 * '<S24>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/I Gain'
 * '<S25>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Ideal P Gain'
 * '<S26>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Ideal P Gain Fdbk'
 * '<S27>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Integrator'
 * '<S28>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Integrator ICs'
 * '<S29>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/N Copy'
 * '<S30>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/N Gain'
 * '<S31>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/P Copy'
 * '<S32>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Parallel P Gain'
 * '<S33>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Reset Signal'
 * '<S34>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Saturation'
 * '<S35>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Saturation Fdbk'
 * '<S36>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Sum'
 * '<S37>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Sum Fdbk'
 * '<S38>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Tracking Mode'
 * '<S39>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Tracking Mode Sum'
 * '<S40>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Tsamp - Integral'
 * '<S41>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Tsamp - Ngain'
 * '<S42>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/postSat Signal'
 * '<S43>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/preInt Signal'
 * '<S44>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/preSat Signal'
 * '<S45>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Anti-windup/Disc. Clamping Parallel'
 * '<S46>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Anti-windup/Disc. Clamping Parallel/Dead Zone'
 * '<S47>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Anti-windup/Disc. Clamping Parallel/Dead Zone/Enabled'
 * '<S48>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/D Gain/Disabled'
 * '<S49>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/External Derivative/Disabled'
 * '<S50>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Filter/Disabled'
 * '<S51>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Filter ICs/Disabled'
 * '<S52>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/I Gain/External Parameters'
 * '<S53>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Ideal P Gain/Passthrough'
 * '<S54>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Ideal P Gain Fdbk/Disabled'
 * '<S55>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Integrator/Discrete'
 * '<S56>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Integrator ICs/Internal IC'
 * '<S57>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/N Copy/Disabled wSignal Specification'
 * '<S58>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/N Gain/Disabled'
 * '<S59>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/P Copy/Disabled'
 * '<S60>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Parallel P Gain/External Parameters'
 * '<S61>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Reset Signal/Disabled'
 * '<S62>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Saturation/Enabled'
 * '<S63>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Saturation Fdbk/Disabled'
 * '<S64>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Sum/Sum_PI'
 * '<S65>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Sum Fdbk/Disabled'
 * '<S66>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Tracking Mode/Disabled'
 * '<S67>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Tracking Mode Sum/Passthrough'
 * '<S68>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Tsamp - Integral/TsSignalSpecification'
 * '<S69>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/Tsamp - Ngain/Passthrough'
 * '<S70>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/postSat Signal/Forward_Path'
 * '<S71>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/preInt Signal/Internal PreInt'
 * '<S72>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller1/preSat Signal/Forward_Path'
 * '<S73>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Anti-windup'
 * '<S74>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/D Gain'
 * '<S75>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/External Derivative'
 * '<S76>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Filter'
 * '<S77>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Filter ICs'
 * '<S78>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/I Gain'
 * '<S79>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Ideal P Gain'
 * '<S80>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Ideal P Gain Fdbk'
 * '<S81>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Integrator'
 * '<S82>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Integrator ICs'
 * '<S83>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/N Copy'
 * '<S84>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/N Gain'
 * '<S85>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/P Copy'
 * '<S86>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Parallel P Gain'
 * '<S87>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Reset Signal'
 * '<S88>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Saturation'
 * '<S89>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Saturation Fdbk'
 * '<S90>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Sum'
 * '<S91>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Sum Fdbk'
 * '<S92>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Tracking Mode'
 * '<S93>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Tracking Mode Sum'
 * '<S94>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Tsamp - Integral'
 * '<S95>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Tsamp - Ngain'
 * '<S96>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/postSat Signal'
 * '<S97>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/preInt Signal'
 * '<S98>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/preSat Signal'
 * '<S99>'  : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Anti-windup/Disc. Clamping Parallel'
 * '<S100>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Anti-windup/Disc. Clamping Parallel/Dead Zone'
 * '<S101>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Anti-windup/Disc. Clamping Parallel/Dead Zone/Enabled'
 * '<S102>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/D Gain/Disabled'
 * '<S103>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/External Derivative/Disabled'
 * '<S104>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Filter/Disabled'
 * '<S105>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Filter ICs/Disabled'
 * '<S106>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/I Gain/External Parameters'
 * '<S107>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Ideal P Gain/Passthrough'
 * '<S108>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Ideal P Gain Fdbk/Disabled'
 * '<S109>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Integrator/Discrete'
 * '<S110>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Integrator ICs/Internal IC'
 * '<S111>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/N Copy/Disabled wSignal Specification'
 * '<S112>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/N Gain/Disabled'
 * '<S113>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/P Copy/Disabled'
 * '<S114>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Parallel P Gain/External Parameters'
 * '<S115>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Reset Signal/Disabled'
 * '<S116>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Saturation/Enabled'
 * '<S117>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Saturation Fdbk/Disabled'
 * '<S118>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Sum/Sum_PI'
 * '<S119>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Sum Fdbk/Disabled'
 * '<S120>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Tracking Mode/Disabled'
 * '<S121>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Tracking Mode Sum/Passthrough'
 * '<S122>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Tsamp - Integral/TsSignalSpecification'
 * '<S123>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/Tsamp - Ngain/Passthrough'
 * '<S124>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/postSat Signal/Forward_Path'
 * '<S125>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/preInt Signal/Internal PreInt'
 * '<S126>' : 'speedloop/FOC_Model/currloop/idq_Controller/PID Controller2/preSat Signal/Forward_Path'
 * '<S127>' : 'speedloop/FOC_Model/speedloop/PID Controller3'
 * '<S128>' : 'speedloop/FOC_Model/speedloop/ThetaToSpeed'
 * '<S129>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Anti-windup'
 * '<S130>' : 'speedloop/FOC_Model/speedloop/PID Controller3/D Gain'
 * '<S131>' : 'speedloop/FOC_Model/speedloop/PID Controller3/External Derivative'
 * '<S132>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Filter'
 * '<S133>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Filter ICs'
 * '<S134>' : 'speedloop/FOC_Model/speedloop/PID Controller3/I Gain'
 * '<S135>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Ideal P Gain'
 * '<S136>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Ideal P Gain Fdbk'
 * '<S137>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Integrator'
 * '<S138>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Integrator ICs'
 * '<S139>' : 'speedloop/FOC_Model/speedloop/PID Controller3/N Copy'
 * '<S140>' : 'speedloop/FOC_Model/speedloop/PID Controller3/N Gain'
 * '<S141>' : 'speedloop/FOC_Model/speedloop/PID Controller3/P Copy'
 * '<S142>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Parallel P Gain'
 * '<S143>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Reset Signal'
 * '<S144>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Saturation'
 * '<S145>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Saturation Fdbk'
 * '<S146>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Sum'
 * '<S147>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Sum Fdbk'
 * '<S148>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Tracking Mode'
 * '<S149>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Tracking Mode Sum'
 * '<S150>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Tsamp - Integral'
 * '<S151>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Tsamp - Ngain'
 * '<S152>' : 'speedloop/FOC_Model/speedloop/PID Controller3/postSat Signal'
 * '<S153>' : 'speedloop/FOC_Model/speedloop/PID Controller3/preInt Signal'
 * '<S154>' : 'speedloop/FOC_Model/speedloop/PID Controller3/preSat Signal'
 * '<S155>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Anti-windup/Disc. Clamping Parallel'
 * '<S156>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Anti-windup/Disc. Clamping Parallel/Dead Zone'
 * '<S157>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Anti-windup/Disc. Clamping Parallel/Dead Zone/Enabled'
 * '<S158>' : 'speedloop/FOC_Model/speedloop/PID Controller3/D Gain/Disabled'
 * '<S159>' : 'speedloop/FOC_Model/speedloop/PID Controller3/External Derivative/Disabled'
 * '<S160>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Filter/Disabled'
 * '<S161>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Filter ICs/Disabled'
 * '<S162>' : 'speedloop/FOC_Model/speedloop/PID Controller3/I Gain/Internal Parameters'
 * '<S163>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Ideal P Gain/Passthrough'
 * '<S164>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Ideal P Gain Fdbk/Disabled'
 * '<S165>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Integrator/Discrete'
 * '<S166>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Integrator ICs/Internal IC'
 * '<S167>' : 'speedloop/FOC_Model/speedloop/PID Controller3/N Copy/Disabled wSignal Specification'
 * '<S168>' : 'speedloop/FOC_Model/speedloop/PID Controller3/N Gain/Disabled'
 * '<S169>' : 'speedloop/FOC_Model/speedloop/PID Controller3/P Copy/Disabled'
 * '<S170>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Parallel P Gain/Internal Parameters'
 * '<S171>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Reset Signal/External Reset'
 * '<S172>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Saturation/Enabled'
 * '<S173>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Saturation Fdbk/Disabled'
 * '<S174>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Sum/Sum_PI'
 * '<S175>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Sum Fdbk/Disabled'
 * '<S176>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Tracking Mode/Disabled'
 * '<S177>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Tracking Mode Sum/Passthrough'
 * '<S178>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Tsamp - Integral/TsSignalSpecification'
 * '<S179>' : 'speedloop/FOC_Model/speedloop/PID Controller3/Tsamp - Ngain/Passthrough'
 * '<S180>' : 'speedloop/FOC_Model/speedloop/PID Controller3/postSat Signal/Forward_Path'
 * '<S181>' : 'speedloop/FOC_Model/speedloop/PID Controller3/preInt Signal/Internal PreInt'
 * '<S182>' : 'speedloop/FOC_Model/speedloop/PID Controller3/preSat Signal/Forward_Path'
 * '<S183>' : 'speedloop/FOC_Model/speedloop/ThetaToSpeed/Angle_Limit'
 * '<S184>' : 'speedloop/FOC_Model/speedloop/ThetaToSpeed/Angle_Limit/If Action Subsystem1'
 * '<S185>' : 'speedloop/FOC_Model/speedloop/ThetaToSpeed/Angle_Limit/If Action Subsystem2'
 * '<S186>' : 'speedloop/FOC_Model/speedloop/ThetaToSpeed/Angle_Limit/If Action Subsystem3'
 */
#endif                                 /* FOC_Model_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
