/*
 * File: PID_MODEL_SYSTEM.c
 *
 * Code generated for Simulink model 'PID_MODEL_SYSTEM'.
 *
 * Model version                  : 4.1
 * Simulink Coder version         : 25.2 (R2025b) 28-Jul-2025
 * C/C++ source code generated on : Mon Jan 26 16:28:06 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives:
 *    1. Execution efficiency
 *    2. RAM efficiency
 * Validation result: Not run
 */

#include "PID_MODEL_SYSTEM.h"
#include <math.h>
#include "rtwtypes.h"

/* Exported block parameters */
motor_para_bus motor_para = {
  { 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F },

  { 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F },

  { 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F },

  { 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F },

  { 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F },

  { 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F },

  { 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F },

  { 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F },

  { 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F },

  { 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F },

  { 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F },

  { 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F }
} ;                                    /* Variable: motor_para
                                        * Referenced by: '<Root>/For Each Subsystem'
                                        */

chassis_para_bus chassis_para[2] = { {
    0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F
  }, { 0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F,
    0.0F
  } } ;                                /* Variable: chassis_para
                                        * Referenced by: '<Root>/For Each Subsystem1'
                                        */

gripper_para_bus gripper_para = {
  0.0F,
  0.0F,
  0.0F,
  0.0F,
  0.0F,
  0.0F,
  0.0F,
  0.0F
} ;                                    /* Variable: gripper_para
                                        * Referenced by:
                                        *   '<S327>/Switch2'
                                        *   '<S328>/Switch2'
                                        *   '<S356>/Kb'
                                        *   '<S357>/Derivative Gain'
                                        *   '<S361>/Integral Gain'
                                        *   '<S369>/Proportional Gain'
                                        *   '<S409>/Kb'
                                        *   '<S410>/Derivative Gain'
                                        *   '<S414>/Integral Gain'
                                        *   '<S422>/Proportional Gain'
                                        */

/* Block signals and states (default storage) */
DW rtDW;

/* External inputs (root inport signals with default storage) */
ExtU rtU;

/* External outputs (root outports fed by signals with default storage) */
ExtY rtY;

/* Model step function */
void PID_MODEL_SYSTEM_step(void)
{
  int32_T ForEach_itr_o;
  real32_T chassis_para_0;
  real32_T motor_in_c;
  real32_T rtb_FilterCoefficient;
  real32_T rtb_FilterCoefficient_b;
  real32_T rtb_FilterCoefficient_ox;
  real32_T rtb_Integrator_e;
  real32_T rtb_Kb;
  real32_T rtb_Saturation_d;
  real32_T rtb_Saturation_dz;
  real32_T rtb_Saturation_n;
  real32_T rtb_Sum_h;
  real32_T rtb_Sum_o;
  real32_T rtb_Switch2_d;
  real32_T rtb_Switch2_jf;

  /* Outputs for Iterator SubSystem: '<Root>/For Each Subsystem' incorporates:
   *  ForEach: '<S1>/For Each'
   */
  /* Outport: '<Root>/motor_out' */
  for (ForEach_itr_o = 0; ForEach_itr_o < 24; ForEach_itr_o++) {
    /* SwitchCase: '<S1>/Switch Case' incorporates:
     *  ForEachSliceSelector generated from: '<S1>/motor_in'
     *  Inport: '<Root>/motor_in'
     */
    switch ((int32_T)rtU.motor_in_c[ForEach_itr_o].mode) {
     case 1:
      /* Outputs for IfAction SubSystem: '<S1>/If Action_speed Subsystem' incorporates:
       *  ActionPort: '<S4>/Action Port'
       */
      /* Sum: '<S4>/Sum' */
      rtb_Switch2_jf = rtU.motor_in_c[ForEach_itr_o].target -
        rtU.motor_in_c[ForEach_itr_o].speed_in;

      /* Switch: '<S4>/Switch2' incorporates:
       *  Abs: '<S4>/Abs'
       *  Constant: '<S4>/Constant'
       */
      if (!(fabsf(rtb_Switch2_jf) > motor_para.spd_deadband[ForEach_itr_o])) {
        rtb_Switch2_jf = 0.0F;
      }

      /* End of Switch: '<S4>/Switch2' */
      /* End of Outputs for SubSystem: '<S1>/If Action_speed Subsystem' */
      motor_in_c = rtU.motor_in_c[ForEach_itr_o].reset;

      /* Outputs for IfAction SubSystem: '<S1>/If Action_speed Subsystem' incorporates:
       *  ActionPort: '<S4>/Action Port'
       */
      /* DiscreteIntegrator: '<S41>/Integrator' */
      if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys[ForEach_itr_o].
            Integrator_PrevResetState_d <= 0)) || ((motor_in_c <= 0.0F) &&
           (rtDW.CoreSubsys[ForEach_itr_o].Integrator_PrevResetState_d == 1))) {
        rtDW.CoreSubsys[ForEach_itr_o].Integrator_DSTATE_p = 0.0F;
      }

      /* DiscreteIntegrator: '<S36>/Filter' */
      if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys[ForEach_itr_o].
            Filter_PrevResetState_a <= 0)) || ((motor_in_c <= 0.0F) &&
           (rtDW.CoreSubsys[ForEach_itr_o].Filter_PrevResetState_a == 1))) {
        rtDW.CoreSubsys[ForEach_itr_o].Filter_DSTATE_a = 0.0F;
      }

      /* Gain: '<S44>/Filter Coefficient' incorporates:
       *  DiscreteIntegrator: '<S36>/Filter'
       *  Gain: '<S34>/Derivative Gain'
       *  Sum: '<S36>/SumD'
       */
      rtb_Saturation_d = (motor_para.spd_kd[ForEach_itr_o] * rtb_Switch2_jf -
                          rtDW.CoreSubsys[ForEach_itr_o].Filter_DSTATE_a) *
        100.0F;

      /* Sum: '<S50>/Sum' incorporates:
       *  DiscreteIntegrator: '<S41>/Integrator'
       *  Gain: '<S46>/Proportional Gain'
       */
      rtb_Saturation_n = (motor_para.spd_kp[ForEach_itr_o] * rtb_Switch2_jf +
                          rtDW.CoreSubsys[ForEach_itr_o].Integrator_DSTATE_p) +
        rtb_Saturation_d;

      /* Saturate: '<S48>/Saturation' */
      if (rtb_Saturation_n > 16384.0F) {
        /* Saturate: '<S48>/Saturation' */
        rtDW.CoreSubsys[ForEach_itr_o].Saturation_i = 16384.0F;
      } else if (rtb_Saturation_n < -16384.0F) {
        /* Saturate: '<S48>/Saturation' */
        rtDW.CoreSubsys[ForEach_itr_o].Saturation_i = -16384.0F;
      } else {
        /* Saturate: '<S48>/Saturation' */
        rtDW.CoreSubsys[ForEach_itr_o].Saturation_i = rtb_Saturation_n;
      }

      /* End of Saturate: '<S48>/Saturation' */

      /* Gain: '<S33>/Kb' */
      rtb_Integrator_e = motor_para.spd_ki[ForEach_itr_o];

      /* Update for DiscreteIntegrator: '<S41>/Integrator' incorporates:
       *  DiscreteIntegrator: '<S36>/Filter'
       *  Gain: '<S33>/Kb'
       *  Gain: '<S38>/Integral Gain'
       *  Sum: '<S33>/SumI2'
       *  Sum: '<S33>/SumI4'
       */
      rtDW.CoreSubsys[ForEach_itr_o].Integrator_DSTATE_p +=
        ((rtDW.CoreSubsys[ForEach_itr_o].Saturation_i - rtb_Saturation_n) *
         rtb_Integrator_e + rtb_Integrator_e * rtb_Switch2_jf) * 0.001F;
      if (motor_in_c > 0.0F) {
        rtDW.CoreSubsys[ForEach_itr_o].Integrator_PrevResetState_d = 1;
        rtDW.CoreSubsys[ForEach_itr_o].Filter_PrevResetState_a = 1;
      } else if (motor_in_c < 0.0F) {
        rtDW.CoreSubsys[ForEach_itr_o].Integrator_PrevResetState_d = -1;
        rtDW.CoreSubsys[ForEach_itr_o].Filter_PrevResetState_a = -1;
      } else if (motor_in_c == 0.0F) {
        rtDW.CoreSubsys[ForEach_itr_o].Integrator_PrevResetState_d = 0;
        rtDW.CoreSubsys[ForEach_itr_o].Filter_PrevResetState_a = 0;
      } else {
        rtDW.CoreSubsys[ForEach_itr_o].Integrator_PrevResetState_d = 2;
        rtDW.CoreSubsys[ForEach_itr_o].Filter_PrevResetState_a = 2;
      }

      /* End of Update for DiscreteIntegrator: '<S41>/Integrator' */

      /* Update for DiscreteIntegrator: '<S36>/Filter' */
      rtDW.CoreSubsys[ForEach_itr_o].Filter_DSTATE_a += 0.001F *
        rtb_Saturation_d;

      /* End of Outputs for SubSystem: '<S1>/If Action_speed Subsystem' */
      break;

     case 2:
      /* Outputs for IfAction SubSystem: '<S1>/If Action_speed Subsystem1' incorporates:
       *  ActionPort: '<S5>/Action Port'
       */
      /* Sum: '<S5>/Sum' incorporates:
       *  Gain: '<S5>/Gain'
       *  Sum: '<S5>/Sum2'
       */
      rtb_Saturation_d = rtU.motor_in_c[ForEach_itr_o].target - (8191.0F *
        rtU.motor_in_c[ForEach_itr_o].circle_in + rtU.motor_in_c[ForEach_itr_o].
        ecd);

      /* Abs: '<S5>/Abs' */
      rtb_Switch2_jf = fabsf(rtb_Saturation_d);

      /* Switch: '<S5>/Switch2' incorporates:
       *  Constant: '<S5>/Constant'
       */
      if (!(rtb_Switch2_jf > motor_para.ang_a_deadband[ForEach_itr_o])) {
        rtb_Saturation_d = 0.0F;
      }

      /* End of Switch: '<S5>/Switch2' */

      /* Gain: '<S150>/Filter Coefficient' incorporates:
       *  DiscreteIntegrator: '<S142>/Filter'
       *  Gain: '<S140>/Derivative Gain'
       *  Sum: '<S142>/SumD'
       */
      rtb_Saturation_n = (motor_para.ang_a_kd[ForEach_itr_o] * rtb_Saturation_d
                          - rtDW.CoreSubsys[ForEach_itr_o].Filter_DSTATE) *
        100.0F;

      /* Switch: '<S5>/Switch1' incorporates:
       *  Constant: '<S5>/Constant'
       *  Saturate: '<S154>/Saturation'
       *  Sum: '<S5>/Sum1'
       */
      if (rtb_Switch2_jf > motor_para.ang_s_deadband[ForEach_itr_o]) {
        /* Sum: '<S156>/Sum' incorporates:
         *  DiscreteIntegrator: '<S147>/Integrator'
         *  Gain: '<S152>/Proportional Gain'
         */
        rtb_FilterCoefficient = (motor_para.ang_a_kp[ForEach_itr_o] *
          rtb_Saturation_d + rtDW.CoreSubsys[ForEach_itr_o].Integrator_DSTATE) +
          rtb_Saturation_n;

        /* Saturate: '<S154>/Saturation' */
        if (rtb_FilterCoefficient > 16384.0F) {
          rtb_FilterCoefficient = 16384.0F;
        } else if (rtb_FilterCoefficient < -16384.0F) {
          rtb_FilterCoefficient = -16384.0F;
        }

        rtb_Switch2_jf = rtb_FilterCoefficient - rtU.motor_in_c[ForEach_itr_o].
          speed_in;
      } else {
        rtb_Switch2_jf = 0.0F;
      }

      /* End of Switch: '<S5>/Switch1' */
      /* End of Outputs for SubSystem: '<S1>/If Action_speed Subsystem1' */
      motor_in_c = rtU.motor_in_c[ForEach_itr_o].reset;

      /* Outputs for IfAction SubSystem: '<S1>/If Action_speed Subsystem1' incorporates:
       *  ActionPort: '<S5>/Action Port'
       */
      /* DiscreteIntegrator: '<S90>/Filter' */
      if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys[ForEach_itr_o].
            Filter_PrevResetState <= 0)) || ((motor_in_c <= 0.0F) &&
           (rtDW.CoreSubsys[ForEach_itr_o].Filter_PrevResetState == 1))) {
        rtDW.CoreSubsys[ForEach_itr_o].Filter_DSTATE_n = 0.0F;
      }

      /* Gain: '<S98>/Filter Coefficient' incorporates:
       *  DiscreteIntegrator: '<S90>/Filter'
       *  Gain: '<S88>/Derivative Gain'
       *  Sum: '<S90>/SumD'
       */
      rtb_Integrator_e = (motor_para.ang_s_kd[ForEach_itr_o] * rtb_Switch2_jf -
                          rtDW.CoreSubsys[ForEach_itr_o].Filter_DSTATE_n) *
        100.0F;

      /* DiscreteIntegrator: '<S95>/Integrator' */
      if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys[ForEach_itr_o].
            Integrator_PrevResetState <= 0)) || ((motor_in_c <= 0.0F) &&
           (rtDW.CoreSubsys[ForEach_itr_o].Integrator_PrevResetState == 1))) {
        rtDW.CoreSubsys[ForEach_itr_o].Integrator_DSTATE_h = 0.0F;
      }

      /* Sum: '<S104>/Sum' incorporates:
       *  DiscreteIntegrator: '<S95>/Integrator'
       *  Gain: '<S100>/Proportional Gain'
       */
      rtb_FilterCoefficient = (motor_para.ang_s_kp[ForEach_itr_o] *
        rtb_Switch2_jf + rtDW.CoreSubsys[ForEach_itr_o].Integrator_DSTATE_h) +
        rtb_Integrator_e;

      /* Saturate: '<S102>/Saturation' */
      if (rtb_FilterCoefficient > 16384.0F) {
        /* Saturate: '<S102>/Saturation' */
        rtDW.CoreSubsys[ForEach_itr_o].Saturation = 16384.0F;
      } else if (rtb_FilterCoefficient < -16384.0F) {
        /* Saturate: '<S102>/Saturation' */
        rtDW.CoreSubsys[ForEach_itr_o].Saturation = -16384.0F;
      } else {
        /* Saturate: '<S102>/Saturation' */
        rtDW.CoreSubsys[ForEach_itr_o].Saturation = rtb_FilterCoefficient;
      }

      /* End of Saturate: '<S102>/Saturation' */

      /* Update for DiscreteIntegrator: '<S147>/Integrator' incorporates:
       *  Gain: '<S144>/Integral Gain'
       */
      rtDW.CoreSubsys[ForEach_itr_o].Integrator_DSTATE +=
        motor_para.ang_a_ki[ForEach_itr_o] * rtb_Saturation_d * 0.001F;

      /* Update for DiscreteIntegrator: '<S142>/Filter' */
      rtDW.CoreSubsys[ForEach_itr_o].Filter_DSTATE += 0.001F * rtb_Saturation_n;

      /* Update for DiscreteIntegrator: '<S90>/Filter' incorporates:
       *  DiscreteIntegrator: '<S95>/Integrator'
       */
      rtDW.CoreSubsys[ForEach_itr_o].Filter_DSTATE_n += 0.001F *
        rtb_Integrator_e;
      if (motor_in_c > 0.0F) {
        rtDW.CoreSubsys[ForEach_itr_o].Filter_PrevResetState = 1;
        rtDW.CoreSubsys[ForEach_itr_o].Integrator_PrevResetState = 1;
      } else if (motor_in_c < 0.0F) {
        rtDW.CoreSubsys[ForEach_itr_o].Filter_PrevResetState = -1;
        rtDW.CoreSubsys[ForEach_itr_o].Integrator_PrevResetState = -1;
      } else if (motor_in_c == 0.0F) {
        rtDW.CoreSubsys[ForEach_itr_o].Filter_PrevResetState = 0;
        rtDW.CoreSubsys[ForEach_itr_o].Integrator_PrevResetState = 0;
      } else {
        rtDW.CoreSubsys[ForEach_itr_o].Filter_PrevResetState = 2;
        rtDW.CoreSubsys[ForEach_itr_o].Integrator_PrevResetState = 2;
      }

      /* End of Update for DiscreteIntegrator: '<S90>/Filter' */

      /* Update for DiscreteIntegrator: '<S95>/Integrator' incorporates:
       *  Gain: '<S92>/Integral Gain'
       */
      rtDW.CoreSubsys[ForEach_itr_o].Integrator_DSTATE_h +=
        motor_para.ang_s_ki[ForEach_itr_o] * rtb_Switch2_jf * 0.001F;

      /* End of Outputs for SubSystem: '<S1>/If Action_speed Subsystem1' */
      break;
    }

    /* End of SwitchCase: '<S1>/Switch Case' */

    /* ForEachSliceAssignment generated from: '<S1>/motor_out' incorporates:
     *  BusCreator: '<S1>/Bus Creator'
     */
    rtDW.ImpAsg_InsertedFor_motor_ou[ForEach_itr_o].speed_out =
      rtDW.CoreSubsys[ForEach_itr_o].Saturation_i;
    rtDW.ImpAsg_InsertedFor_motor_ou[ForEach_itr_o].angle_out =
      rtDW.CoreSubsys[ForEach_itr_o].Saturation;
    rtY.motor_out_c[ForEach_itr_o] =
      rtDW.ImpAsg_InsertedFor_motor_ou[ForEach_itr_o];
  }

  /* End of Outport: '<Root>/motor_out' */
  /* End of Outputs for SubSystem: '<Root>/For Each Subsystem' */

  /* Outputs for Iterator SubSystem: '<Root>/For Each Subsystem1' incorporates:
   *  ForEach: '<S2>/For Each'
   */
  /* Sum: '<S166>/Sum' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   *  Inport: '<Root>/chassis_in'
   */
  rtb_Saturation_n = rtU.chassis_in_l[0].goto_pos_x - rtU.chassis_in_l[0].
    pre_pos_x;

  /* Switch: '<S166>/Switch2' incorporates:
   *  Abs: '<S166>/Abs'
   *  Constant: '<S166>/Constant'
   */
  if (!(fabsf(rtb_Saturation_n) > chassis_para[0].chassis_x_deadband)) {
    rtb_Saturation_n = 0.0F;
  }

  /* ForEachSliceSelector generated from: '<S2>/chassis_in' incorporates:
   *  Inport: '<Root>/chassis_in'
   */
  motor_in_c = rtU.chassis_in_l[0].reset;

  /* DiscreteIntegrator: '<S256>/Integrator' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   */
  if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys_p[0].Integrator_PrevResetState <=
        0)) || ((motor_in_c <= 0.0F) && (rtDW.CoreSubsys_p[0].
        Integrator_PrevResetState == 1))) {
    rtDW.CoreSubsys_p[0].Integrator_DSTATE = 0.0F;
  }

  /* DiscreteIntegrator: '<S251>/Filter' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   */
  if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys_p[0].Filter_PrevResetState <= 0))
      || ((motor_in_c <= 0.0F) && (rtDW.CoreSubsys_p[0].Filter_PrevResetState ==
        1))) {
    rtDW.CoreSubsys_p[0].Filter_DSTATE = 0.0F;
  }

  /* Gain: '<S259>/Filter Coefficient' incorporates:
   *  DiscreteIntegrator: '<S251>/Filter'
   *  Gain: '<S249>/Derivative Gain'
   *  Sum: '<S251>/SumD'
   */
  rtb_Integrator_e = (chassis_para[0].chassis_x_kd * rtb_Saturation_n -
                      rtDW.CoreSubsys_p[0].Filter_DSTATE) * 100.0F;

  /* Sum: '<S265>/Sum' incorporates:
   *  DiscreteIntegrator: '<S256>/Integrator'
   *  Gain: '<S261>/Proportional Gain'
   */
  rtb_Saturation_d = (chassis_para[0].chassis_x_kp * rtb_Saturation_n +
                      rtDW.CoreSubsys_p[0].Integrator_DSTATE) + rtb_Integrator_e;

  /* Saturate: '<S263>/Saturation' */
  if (rtb_Saturation_d > 16384.0F) {
    rtb_Switch2_jf = 16384.0F;
  } else if (rtb_Saturation_d < -16384.0F) {
    rtb_Switch2_jf = -16384.0F;
  } else {
    rtb_Switch2_jf = rtb_Saturation_d;
  }

  /* Sum: '<S167>/Sum' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   *  Inport: '<Root>/chassis_in'
   */
  rtb_FilterCoefficient = rtU.chassis_in_l[0].goto_pos_y - rtU.chassis_in_l[0].
    pre_pos_y;

  /* Switch: '<S167>/Switch2' incorporates:
   *  Abs: '<S167>/Abs'
   *  Constant: '<S167>/Constant'
   */
  if (!(fabsf(rtb_FilterCoefficient) > chassis_para[0].chassis_y_deadband)) {
    rtb_FilterCoefficient = 0.0F;
  }

  /* DiscreteIntegrator: '<S309>/Integrator' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   */
  if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys_p[0].Integrator_PrevResetState_c <=
        0)) || ((motor_in_c <= 0.0F) && (rtDW.CoreSubsys_p[0].
        Integrator_PrevResetState_c == 1))) {
    rtDW.CoreSubsys_p[0].Integrator_DSTATE_b = 0.0F;
  }

  /* DiscreteIntegrator: '<S304>/Filter' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   */
  if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys_p[0].Filter_PrevResetState_h <= 0))
      || ((motor_in_c <= 0.0F) && (rtDW.CoreSubsys_p[0].Filter_PrevResetState_h ==
        1))) {
    rtDW.CoreSubsys_p[0].Filter_DSTATE_e = 0.0F;
  }

  /* Gain: '<S312>/Filter Coefficient' incorporates:
   *  DiscreteIntegrator: '<S304>/Filter'
   *  Gain: '<S302>/Derivative Gain'
   *  Sum: '<S304>/SumD'
   */
  rtb_Kb = (chassis_para[0].chassis_y_kd * rtb_FilterCoefficient -
            rtDW.CoreSubsys_p[0].Filter_DSTATE_e) * 100.0F;

  /* Sum: '<S318>/Sum' incorporates:
   *  DiscreteIntegrator: '<S309>/Integrator'
   *  Gain: '<S314>/Proportional Gain'
   */
  rtb_FilterCoefficient_b = (chassis_para[0].chassis_y_kp *
    rtb_FilterCoefficient + rtDW.CoreSubsys_p[0].Integrator_DSTATE_b) + rtb_Kb;

  /* Saturate: '<S316>/Saturation' */
  if (rtb_FilterCoefficient_b > 16384.0F) {
    rtb_Sum_o = 16384.0F;
  } else if (rtb_FilterCoefficient_b < -16384.0F) {
    rtb_Sum_o = -16384.0F;
  } else {
    rtb_Sum_o = rtb_FilterCoefficient_b;
  }

  /* Sum: '<S165>/Sum' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   *  Inport: '<Root>/chassis_in'
   */
  rtb_Switch2_d = rtU.chassis_in_l[0].goto_angle - rtU.chassis_in_l[0].pre_angle;

  /* Switch: '<S165>/Switch2' incorporates:
   *  Abs: '<S165>/Abs'
   *  Constant: '<S165>/Constant'
   */
  if (!(fabsf(rtb_Switch2_d) > chassis_para[0].chassis_a_deadband)) {
    rtb_Switch2_d = 0.0F;
  }

  /* DiscreteIntegrator: '<S203>/Integrator' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   */
  if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys_p[0].Integrator_PrevResetState_k <=
        0)) || ((motor_in_c <= 0.0F) && (rtDW.CoreSubsys_p[0].
        Integrator_PrevResetState_k == 1))) {
    rtDW.CoreSubsys_p[0].Integrator_DSTATE_c = 0.0F;
  }

  /* DiscreteIntegrator: '<S198>/Filter' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   */
  if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys_p[0].Filter_PrevResetState_p <= 0))
      || ((motor_in_c <= 0.0F) && (rtDW.CoreSubsys_p[0].Filter_PrevResetState_p ==
        1))) {
    rtDW.CoreSubsys_p[0].Filter_DSTATE_l = 0.0F;
  }

  /* Gain: '<S206>/Filter Coefficient' incorporates:
   *  DiscreteIntegrator: '<S198>/Filter'
   *  Gain: '<S196>/Derivative Gain'
   *  Sum: '<S198>/SumD'
   */
  rtb_FilterCoefficient_ox = (chassis_para[0].chassis_a_kd * rtb_Switch2_d -
    rtDW.CoreSubsys_p[0].Filter_DSTATE_l) * 100.0F;

  /* Sum: '<S212>/Sum' incorporates:
   *  DiscreteIntegrator: '<S203>/Integrator'
   *  Gain: '<S208>/Proportional Gain'
   */
  rtb_Sum_h = (chassis_para[0].chassis_a_kp * rtb_Switch2_d + rtDW.CoreSubsys_p
               [0].Integrator_DSTATE_c) + rtb_FilterCoefficient_ox;

  /* Saturate: '<S210>/Saturation' */
  if (rtb_Sum_h > 16384.0F) {
    rtb_Saturation_dz = 16384.0F;
  } else if (rtb_Sum_h < -16384.0F) {
    rtb_Saturation_dz = -16384.0F;
  } else {
    rtb_Saturation_dz = rtb_Sum_h;
  }

  /* Gain: '<S248>/Kb' */
  chassis_para_0 = chassis_para[0].chassis_x_ki;

  /* Update for DiscreteIntegrator: '<S256>/Integrator' incorporates:
   *  DiscreteIntegrator: '<S198>/Filter'
   *  DiscreteIntegrator: '<S203>/Integrator'
   *  DiscreteIntegrator: '<S251>/Filter'
   *  DiscreteIntegrator: '<S304>/Filter'
   *  DiscreteIntegrator: '<S309>/Integrator'
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   *  Gain: '<S248>/Kb'
   *  Gain: '<S253>/Integral Gain'
   *  Sum: '<S248>/SumI2'
   *  Sum: '<S248>/SumI4'
   */
  rtDW.CoreSubsys_p[0].Integrator_DSTATE += ((rtb_Switch2_jf - rtb_Saturation_d)
    * chassis_para_0 + chassis_para_0 * rtb_Saturation_n) * 0.001F;
  if (motor_in_c > 0.0F) {
    rtDW.CoreSubsys_p[0].Integrator_PrevResetState = 1;
    rtDW.CoreSubsys_p[0].Filter_PrevResetState = 1;
    rtDW.CoreSubsys_p[0].Integrator_PrevResetState_c = 1;
    rtDW.CoreSubsys_p[0].Filter_PrevResetState_h = 1;
    rtDW.CoreSubsys_p[0].Integrator_PrevResetState_k = 1;
    rtDW.CoreSubsys_p[0].Filter_PrevResetState_p = 1;
  } else if (motor_in_c < 0.0F) {
    rtDW.CoreSubsys_p[0].Integrator_PrevResetState = -1;
    rtDW.CoreSubsys_p[0].Filter_PrevResetState = -1;
    rtDW.CoreSubsys_p[0].Integrator_PrevResetState_c = -1;
    rtDW.CoreSubsys_p[0].Filter_PrevResetState_h = -1;
    rtDW.CoreSubsys_p[0].Integrator_PrevResetState_k = -1;
    rtDW.CoreSubsys_p[0].Filter_PrevResetState_p = -1;
  } else if (motor_in_c == 0.0F) {
    rtDW.CoreSubsys_p[0].Integrator_PrevResetState = 0;
    rtDW.CoreSubsys_p[0].Filter_PrevResetState = 0;
    rtDW.CoreSubsys_p[0].Integrator_PrevResetState_c = 0;
    rtDW.CoreSubsys_p[0].Filter_PrevResetState_h = 0;
    rtDW.CoreSubsys_p[0].Integrator_PrevResetState_k = 0;
    rtDW.CoreSubsys_p[0].Filter_PrevResetState_p = 0;
  } else {
    rtDW.CoreSubsys_p[0].Integrator_PrevResetState = 2;
    rtDW.CoreSubsys_p[0].Filter_PrevResetState = 2;
    rtDW.CoreSubsys_p[0].Integrator_PrevResetState_c = 2;
    rtDW.CoreSubsys_p[0].Filter_PrevResetState_h = 2;
    rtDW.CoreSubsys_p[0].Integrator_PrevResetState_k = 2;
    rtDW.CoreSubsys_p[0].Filter_PrevResetState_p = 2;
  }

  /* Update for DiscreteIntegrator: '<S251>/Filter' */
  rtDW.CoreSubsys_p[0].Filter_DSTATE += 0.001F * rtb_Integrator_e;

  /* Gain: '<S301>/Kb' */
  chassis_para_0 = chassis_para[0].chassis_y_ki;

  /* Update for DiscreteIntegrator: '<S309>/Integrator' incorporates:
   *  Gain: '<S301>/Kb'
   *  Gain: '<S306>/Integral Gain'
   *  Sum: '<S301>/SumI2'
   *  Sum: '<S301>/SumI4'
   */
  rtDW.CoreSubsys_p[0].Integrator_DSTATE_b += ((rtb_Sum_o -
    rtb_FilterCoefficient_b) * chassis_para_0 + chassis_para_0 *
    rtb_FilterCoefficient) * 0.001F;

  /* Update for DiscreteIntegrator: '<S304>/Filter' */
  rtDW.CoreSubsys_p[0].Filter_DSTATE_e += 0.001F * rtb_Kb;

  /* Gain: '<S195>/Kb' */
  chassis_para_0 = chassis_para[0].chassis_a_ki;

  /* Update for DiscreteIntegrator: '<S203>/Integrator' incorporates:
   *  Gain: '<S195>/Kb'
   *  Gain: '<S200>/Integral Gain'
   *  Sum: '<S195>/SumI2'
   *  Sum: '<S195>/SumI4'
   */
  rtDW.CoreSubsys_p[0].Integrator_DSTATE_c += ((rtb_Saturation_dz - rtb_Sum_h) *
    chassis_para_0 + chassis_para_0 * rtb_Switch2_d) * 0.001F;

  /* Update for DiscreteIntegrator: '<S198>/Filter' */
  rtDW.CoreSubsys_p[0].Filter_DSTATE_l += 0.001F * rtb_FilterCoefficient_ox;

  /* ForEachSliceAssignment generated from: '<S2>/chassis_out' incorporates:
   *  BusCreator generated from: '<S2>/Signal Conversion'
   */
  rtDW.ImpAsg_InsertedFor_chassis_[0].vx = rtb_Switch2_jf;
  rtDW.ImpAsg_InsertedFor_chassis_[0].vy = rtb_Sum_o;
  rtDW.ImpAsg_InsertedFor_chassis_[0].vw = rtb_Saturation_dz;

  /* End of Outputs for SubSystem: '<Root>/For Each Subsystem1' */

  /* Outport: '<Root>/chassis_out' */
  rtY.chassis_out_n[0] = rtDW.ImpAsg_InsertedFor_chassis_[0];

  /* Outputs for Iterator SubSystem: '<Root>/For Each Subsystem1' incorporates:
   *  ForEach: '<S2>/For Each'
   */
  /* Sum: '<S166>/Sum' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   *  Inport: '<Root>/chassis_in'
   */
  rtb_Saturation_n = rtU.chassis_in_l[1].goto_pos_x - rtU.chassis_in_l[1].
    pre_pos_x;

  /* Switch: '<S166>/Switch2' incorporates:
   *  Abs: '<S166>/Abs'
   *  Constant: '<S166>/Constant'
   */
  if (!(fabsf(rtb_Saturation_n) > chassis_para[1].chassis_x_deadband)) {
    rtb_Saturation_n = 0.0F;
  }

  /* ForEachSliceSelector generated from: '<S2>/chassis_in' incorporates:
   *  Inport: '<Root>/chassis_in'
   */
  motor_in_c = rtU.chassis_in_l[1].reset;

  /* DiscreteIntegrator: '<S256>/Integrator' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   */
  if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys_p[1].Integrator_PrevResetState <=
        0)) || ((motor_in_c <= 0.0F) && (rtDW.CoreSubsys_p[1].
        Integrator_PrevResetState == 1))) {
    rtDW.CoreSubsys_p[1].Integrator_DSTATE = 0.0F;
  }

  /* DiscreteIntegrator: '<S251>/Filter' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   */
  if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys_p[1].Filter_PrevResetState <= 0))
      || ((motor_in_c <= 0.0F) && (rtDW.CoreSubsys_p[1].Filter_PrevResetState ==
        1))) {
    rtDW.CoreSubsys_p[1].Filter_DSTATE = 0.0F;
  }

  /* Gain: '<S259>/Filter Coefficient' incorporates:
   *  DiscreteIntegrator: '<S251>/Filter'
   *  Gain: '<S249>/Derivative Gain'
   *  Sum: '<S251>/SumD'
   */
  rtb_Integrator_e = (chassis_para[1].chassis_x_kd * rtb_Saturation_n -
                      rtDW.CoreSubsys_p[1].Filter_DSTATE) * 100.0F;

  /* Sum: '<S265>/Sum' incorporates:
   *  DiscreteIntegrator: '<S256>/Integrator'
   *  Gain: '<S261>/Proportional Gain'
   */
  rtb_Saturation_d = (chassis_para[1].chassis_x_kp * rtb_Saturation_n +
                      rtDW.CoreSubsys_p[1].Integrator_DSTATE) + rtb_Integrator_e;

  /* Saturate: '<S263>/Saturation' */
  if (rtb_Saturation_d > 16384.0F) {
    rtb_Switch2_jf = 16384.0F;
  } else if (rtb_Saturation_d < -16384.0F) {
    rtb_Switch2_jf = -16384.0F;
  } else {
    rtb_Switch2_jf = rtb_Saturation_d;
  }

  /* Sum: '<S167>/Sum' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   *  Inport: '<Root>/chassis_in'
   */
  rtb_FilterCoefficient = rtU.chassis_in_l[1].goto_pos_y - rtU.chassis_in_l[1].
    pre_pos_y;

  /* Switch: '<S167>/Switch2' incorporates:
   *  Abs: '<S167>/Abs'
   *  Constant: '<S167>/Constant'
   */
  if (!(fabsf(rtb_FilterCoefficient) > chassis_para[1].chassis_y_deadband)) {
    rtb_FilterCoefficient = 0.0F;
  }

  /* DiscreteIntegrator: '<S309>/Integrator' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   */
  if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys_p[1].Integrator_PrevResetState_c <=
        0)) || ((motor_in_c <= 0.0F) && (rtDW.CoreSubsys_p[1].
        Integrator_PrevResetState_c == 1))) {
    rtDW.CoreSubsys_p[1].Integrator_DSTATE_b = 0.0F;
  }

  /* DiscreteIntegrator: '<S304>/Filter' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   */
  if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys_p[1].Filter_PrevResetState_h <= 0))
      || ((motor_in_c <= 0.0F) && (rtDW.CoreSubsys_p[1].Filter_PrevResetState_h ==
        1))) {
    rtDW.CoreSubsys_p[1].Filter_DSTATE_e = 0.0F;
  }

  /* Gain: '<S312>/Filter Coefficient' incorporates:
   *  DiscreteIntegrator: '<S304>/Filter'
   *  Gain: '<S302>/Derivative Gain'
   *  Sum: '<S304>/SumD'
   */
  rtb_Kb = (chassis_para[1].chassis_y_kd * rtb_FilterCoefficient -
            rtDW.CoreSubsys_p[1].Filter_DSTATE_e) * 100.0F;

  /* Sum: '<S318>/Sum' incorporates:
   *  DiscreteIntegrator: '<S309>/Integrator'
   *  Gain: '<S314>/Proportional Gain'
   */
  rtb_FilterCoefficient_b = (chassis_para[1].chassis_y_kp *
    rtb_FilterCoefficient + rtDW.CoreSubsys_p[1].Integrator_DSTATE_b) + rtb_Kb;

  /* Saturate: '<S316>/Saturation' */
  if (rtb_FilterCoefficient_b > 16384.0F) {
    rtb_Sum_o = 16384.0F;
  } else if (rtb_FilterCoefficient_b < -16384.0F) {
    rtb_Sum_o = -16384.0F;
  } else {
    rtb_Sum_o = rtb_FilterCoefficient_b;
  }

  /* Sum: '<S165>/Sum' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   *  Inport: '<Root>/chassis_in'
   */
  rtb_Switch2_d = rtU.chassis_in_l[1].goto_angle - rtU.chassis_in_l[1].pre_angle;

  /* Switch: '<S165>/Switch2' incorporates:
   *  Abs: '<S165>/Abs'
   *  Constant: '<S165>/Constant'
   */
  if (!(fabsf(rtb_Switch2_d) > chassis_para[1].chassis_a_deadband)) {
    rtb_Switch2_d = 0.0F;
  }

  /* DiscreteIntegrator: '<S203>/Integrator' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   */
  if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys_p[1].Integrator_PrevResetState_k <=
        0)) || ((motor_in_c <= 0.0F) && (rtDW.CoreSubsys_p[1].
        Integrator_PrevResetState_k == 1))) {
    rtDW.CoreSubsys_p[1].Integrator_DSTATE_c = 0.0F;
  }

  /* DiscreteIntegrator: '<S198>/Filter' incorporates:
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   */
  if (((motor_in_c > 0.0F) && (rtDW.CoreSubsys_p[1].Filter_PrevResetState_p <= 0))
      || ((motor_in_c <= 0.0F) && (rtDW.CoreSubsys_p[1].Filter_PrevResetState_p ==
        1))) {
    rtDW.CoreSubsys_p[1].Filter_DSTATE_l = 0.0F;
  }

  /* Gain: '<S206>/Filter Coefficient' incorporates:
   *  DiscreteIntegrator: '<S198>/Filter'
   *  Gain: '<S196>/Derivative Gain'
   *  Sum: '<S198>/SumD'
   */
  rtb_FilterCoefficient_ox = (chassis_para[1].chassis_a_kd * rtb_Switch2_d -
    rtDW.CoreSubsys_p[1].Filter_DSTATE_l) * 100.0F;

  /* Sum: '<S212>/Sum' incorporates:
   *  DiscreteIntegrator: '<S203>/Integrator'
   *  Gain: '<S208>/Proportional Gain'
   */
  rtb_Sum_h = (chassis_para[1].chassis_a_kp * rtb_Switch2_d + rtDW.CoreSubsys_p
               [1].Integrator_DSTATE_c) + rtb_FilterCoefficient_ox;

  /* Saturate: '<S210>/Saturation' */
  if (rtb_Sum_h > 16384.0F) {
    rtb_Saturation_dz = 16384.0F;
  } else if (rtb_Sum_h < -16384.0F) {
    rtb_Saturation_dz = -16384.0F;
  } else {
    rtb_Saturation_dz = rtb_Sum_h;
  }

  /* Gain: '<S248>/Kb' */
  chassis_para_0 = chassis_para[1].chassis_x_ki;

  /* Update for DiscreteIntegrator: '<S256>/Integrator' incorporates:
   *  DiscreteIntegrator: '<S198>/Filter'
   *  DiscreteIntegrator: '<S203>/Integrator'
   *  DiscreteIntegrator: '<S251>/Filter'
   *  DiscreteIntegrator: '<S304>/Filter'
   *  DiscreteIntegrator: '<S309>/Integrator'
   *  ForEachSliceSelector generated from: '<S2>/chassis_in'
   *  Gain: '<S248>/Kb'
   *  Gain: '<S253>/Integral Gain'
   *  Sum: '<S248>/SumI2'
   *  Sum: '<S248>/SumI4'
   */
  rtDW.CoreSubsys_p[1].Integrator_DSTATE += ((rtb_Switch2_jf - rtb_Saturation_d)
    * chassis_para_0 + chassis_para_0 * rtb_Saturation_n) * 0.001F;
  if (motor_in_c > 0.0F) {
    rtDW.CoreSubsys_p[1].Integrator_PrevResetState = 1;
    rtDW.CoreSubsys_p[1].Filter_PrevResetState = 1;
    rtDW.CoreSubsys_p[1].Integrator_PrevResetState_c = 1;
    rtDW.CoreSubsys_p[1].Filter_PrevResetState_h = 1;
    rtDW.CoreSubsys_p[1].Integrator_PrevResetState_k = 1;
    rtDW.CoreSubsys_p[1].Filter_PrevResetState_p = 1;
  } else if (motor_in_c < 0.0F) {
    rtDW.CoreSubsys_p[1].Integrator_PrevResetState = -1;
    rtDW.CoreSubsys_p[1].Filter_PrevResetState = -1;
    rtDW.CoreSubsys_p[1].Integrator_PrevResetState_c = -1;
    rtDW.CoreSubsys_p[1].Filter_PrevResetState_h = -1;
    rtDW.CoreSubsys_p[1].Integrator_PrevResetState_k = -1;
    rtDW.CoreSubsys_p[1].Filter_PrevResetState_p = -1;
  } else if (motor_in_c == 0.0F) {
    rtDW.CoreSubsys_p[1].Integrator_PrevResetState = 0;
    rtDW.CoreSubsys_p[1].Filter_PrevResetState = 0;
    rtDW.CoreSubsys_p[1].Integrator_PrevResetState_c = 0;
    rtDW.CoreSubsys_p[1].Filter_PrevResetState_h = 0;
    rtDW.CoreSubsys_p[1].Integrator_PrevResetState_k = 0;
    rtDW.CoreSubsys_p[1].Filter_PrevResetState_p = 0;
  } else {
    rtDW.CoreSubsys_p[1].Integrator_PrevResetState = 2;
    rtDW.CoreSubsys_p[1].Filter_PrevResetState = 2;
    rtDW.CoreSubsys_p[1].Integrator_PrevResetState_c = 2;
    rtDW.CoreSubsys_p[1].Filter_PrevResetState_h = 2;
    rtDW.CoreSubsys_p[1].Integrator_PrevResetState_k = 2;
    rtDW.CoreSubsys_p[1].Filter_PrevResetState_p = 2;
  }

  /* Update for DiscreteIntegrator: '<S251>/Filter' */
  rtDW.CoreSubsys_p[1].Filter_DSTATE += 0.001F * rtb_Integrator_e;

  /* Gain: '<S301>/Kb' */
  chassis_para_0 = chassis_para[1].chassis_y_ki;

  /* Update for DiscreteIntegrator: '<S309>/Integrator' incorporates:
   *  Gain: '<S301>/Kb'
   *  Gain: '<S306>/Integral Gain'
   *  Sum: '<S301>/SumI2'
   *  Sum: '<S301>/SumI4'
   */
  rtDW.CoreSubsys_p[1].Integrator_DSTATE_b += ((rtb_Sum_o -
    rtb_FilterCoefficient_b) * chassis_para_0 + chassis_para_0 *
    rtb_FilterCoefficient) * 0.001F;

  /* Update for DiscreteIntegrator: '<S304>/Filter' */
  rtDW.CoreSubsys_p[1].Filter_DSTATE_e += 0.001F * rtb_Kb;

  /* Gain: '<S195>/Kb' */
  chassis_para_0 = chassis_para[1].chassis_a_ki;

  /* Update for DiscreteIntegrator: '<S203>/Integrator' incorporates:
   *  Gain: '<S195>/Kb'
   *  Gain: '<S200>/Integral Gain'
   *  Sum: '<S195>/SumI2'
   *  Sum: '<S195>/SumI4'
   */
  rtDW.CoreSubsys_p[1].Integrator_DSTATE_c += ((rtb_Saturation_dz - rtb_Sum_h) *
    chassis_para_0 + chassis_para_0 * rtb_Switch2_d) * 0.001F;

  /* Update for DiscreteIntegrator: '<S198>/Filter' */
  rtDW.CoreSubsys_p[1].Filter_DSTATE_l += 0.001F * rtb_FilterCoefficient_ox;

  /* ForEachSliceAssignment generated from: '<S2>/chassis_out' incorporates:
   *  BusCreator generated from: '<S2>/Signal Conversion'
   */
  rtDW.ImpAsg_InsertedFor_chassis_[1].vx = rtb_Switch2_jf;
  rtDW.ImpAsg_InsertedFor_chassis_[1].vy = rtb_Sum_o;
  rtDW.ImpAsg_InsertedFor_chassis_[1].vw = rtb_Saturation_dz;

  /* End of Outputs for SubSystem: '<Root>/For Each Subsystem1' */

  /* Outport: '<Root>/chassis_out' */
  rtY.chassis_out_n[1] = rtDW.ImpAsg_InsertedFor_chassis_[1];

  /* Switch: '<S327>/Switch2' incorporates:
   *  Abs: '<S327>/Abs'
   *  Constant: '<S327>/Constant'
   *  Inport: '<Root>/gripper_in'
   */
  if (fabsf(rtU.gripper_in_m.error_x) > gripper_para.gripper_x_deadband) {
    rtb_Integrator_e = rtU.gripper_in_m.error_x;
  } else {
    rtb_Integrator_e = 0.0F;
  }

  /* End of Switch: '<S327>/Switch2' */

  /* DiscreteIntegrator: '<S364>/Integrator' incorporates:
   *  Inport: '<Root>/gripper_in'
   */
  if (((rtU.gripper_in_m.reset > 0.0F) && (rtDW.Integrator_PrevResetState <= 0))
      || ((rtU.gripper_in_m.reset <= 0.0F) && (rtDW.Integrator_PrevResetState ==
        1))) {
    rtDW.Integrator_DSTATE = 0.0F;
  }

  /* DiscreteIntegrator: '<S359>/Filter' incorporates:
   *  Inport: '<Root>/gripper_in'
   */
  if (((rtU.gripper_in_m.reset > 0.0F) && (rtDW.Filter_PrevResetState <= 0)) ||
      ((rtU.gripper_in_m.reset <= 0.0F) && (rtDW.Filter_PrevResetState == 1))) {
    rtDW.Filter_DSTATE = 0.0F;
  }

  /* Gain: '<S367>/Filter Coefficient' incorporates:
   *  DiscreteIntegrator: '<S359>/Filter'
   *  Gain: '<S357>/Derivative Gain'
   *  Sum: '<S359>/SumD'
   */
  rtb_FilterCoefficient = (gripper_para.gripper_x_kd * rtb_Integrator_e -
    rtDW.Filter_DSTATE) * 100.0F;

  /* Sum: '<S373>/Sum' incorporates:
   *  DiscreteIntegrator: '<S364>/Integrator'
   *  Gain: '<S369>/Proportional Gain'
   */
  rtb_Switch2_jf = (gripper_para.gripper_x_kp * rtb_Integrator_e +
                    rtDW.Integrator_DSTATE) + rtb_FilterCoefficient;

  /* Saturate: '<S371>/Saturation' */
  if (rtb_Switch2_jf > 16384.0F) {
    rtb_Saturation_d = 16384.0F;
  } else if (rtb_Switch2_jf < -16384.0F) {
    rtb_Saturation_d = -16384.0F;
  } else {
    rtb_Saturation_d = rtb_Switch2_jf;
  }

  /* End of Saturate: '<S371>/Saturation' */

  /* Gain: '<S356>/Kb' incorporates:
   *  Sum: '<S356>/SumI2'
   */
  rtb_Kb = (rtb_Saturation_d - rtb_Switch2_jf) * gripper_para.gripper_x_ki;

  /* Switch: '<S328>/Switch2' incorporates:
   *  Abs: '<S328>/Abs'
   *  Constant: '<S328>/Constant'
   *  Inport: '<Root>/gripper_in'
   */
  if (fabsf(rtU.gripper_in_m.error_y) > gripper_para.gripper_x_deadband) {
    rtb_Switch2_jf = rtU.gripper_in_m.error_y;
  } else {
    rtb_Switch2_jf = 0.0F;
  }

  /* End of Switch: '<S328>/Switch2' */

  /* DiscreteIntegrator: '<S417>/Integrator' incorporates:
   *  Inport: '<Root>/gripper_in'
   */
  if (((rtU.gripper_in_m.reset > 0.0F) && (rtDW.Integrator_PrevResetState_a <= 0))
      || ((rtU.gripper_in_m.reset <= 0.0F) && (rtDW.Integrator_PrevResetState_a ==
        1))) {
    rtDW.Integrator_DSTATE_d = 0.0F;
  }

  /* DiscreteIntegrator: '<S412>/Filter' incorporates:
   *  Inport: '<Root>/gripper_in'
   */
  if (((rtU.gripper_in_m.reset > 0.0F) && (rtDW.Filter_PrevResetState_n <= 0)) ||
      ((rtU.gripper_in_m.reset <= 0.0F) && (rtDW.Filter_PrevResetState_n == 1)))
  {
    rtDW.Filter_DSTATE_a = 0.0F;
  }

  /* Gain: '<S420>/Filter Coefficient' incorporates:
   *  DiscreteIntegrator: '<S412>/Filter'
   *  Gain: '<S410>/Derivative Gain'
   *  Sum: '<S412>/SumD'
   */
  rtb_FilterCoefficient_b = (gripper_para.gripper_x_kd * rtb_Switch2_jf -
    rtDW.Filter_DSTATE_a) * 100.0F;

  /* Sum: '<S426>/Sum' incorporates:
   *  DiscreteIntegrator: '<S417>/Integrator'
   *  Gain: '<S422>/Proportional Gain'
   */
  rtb_Sum_o = (gripper_para.gripper_x_kp * rtb_Switch2_jf +
               rtDW.Integrator_DSTATE_d) + rtb_FilterCoefficient_b;

  /* Saturate: '<S424>/Saturation' */
  if (rtb_Sum_o > 16384.0F) {
    rtb_Saturation_n = 16384.0F;
  } else if (rtb_Sum_o < -16384.0F) {
    rtb_Saturation_n = -16384.0F;
  } else {
    rtb_Saturation_n = rtb_Sum_o;
  }

  /* End of Saturate: '<S424>/Saturation' */

  /* BusCreator generated from: '<Root>/gripper_out' incorporates:
   *  Outport: '<Root>/gripper_out'
   */
  rtY.gripper_out_g.vx = rtb_Saturation_d;
  rtY.gripper_out_g.vy = rtb_Saturation_n;

  /* Update for DiscreteIntegrator: '<S364>/Integrator' incorporates:
   *  DiscreteIntegrator: '<S359>/Filter'
   *  DiscreteIntegrator: '<S412>/Filter'
   *  DiscreteIntegrator: '<S417>/Integrator'
   *  Gain: '<S361>/Integral Gain'
   *  Inport: '<Root>/gripper_in'
   *  Sum: '<S356>/SumI4'
   */
  rtDW.Integrator_DSTATE += (gripper_para.gripper_x_ki * rtb_Integrator_e +
    rtb_Kb) * 0.001F;
  if (rtU.gripper_in_m.reset > 0.0F) {
    rtDW.Integrator_PrevResetState = 1;
    rtDW.Filter_PrevResetState = 1;
    rtDW.Integrator_PrevResetState_a = 1;
    rtDW.Filter_PrevResetState_n = 1;
  } else if (rtU.gripper_in_m.reset < 0.0F) {
    rtDW.Integrator_PrevResetState = -1;
    rtDW.Filter_PrevResetState = -1;
    rtDW.Integrator_PrevResetState_a = -1;
    rtDW.Filter_PrevResetState_n = -1;
  } else if (rtU.gripper_in_m.reset == 0.0F) {
    rtDW.Integrator_PrevResetState = 0;
    rtDW.Filter_PrevResetState = 0;
    rtDW.Integrator_PrevResetState_a = 0;
    rtDW.Filter_PrevResetState_n = 0;
  } else {
    rtDW.Integrator_PrevResetState = 2;
    rtDW.Filter_PrevResetState = 2;
    rtDW.Integrator_PrevResetState_a = 2;
    rtDW.Filter_PrevResetState_n = 2;
  }

  /* End of Update for DiscreteIntegrator: '<S364>/Integrator' */

  /* Update for DiscreteIntegrator: '<S359>/Filter' */
  rtDW.Filter_DSTATE += 0.001F * rtb_FilterCoefficient;

  /* Update for DiscreteIntegrator: '<S417>/Integrator' incorporates:
   *  Gain: '<S409>/Kb'
   *  Gain: '<S414>/Integral Gain'
   *  Sum: '<S409>/SumI2'
   *  Sum: '<S409>/SumI4'
   */
  rtDW.Integrator_DSTATE_d += ((rtb_Saturation_n - rtb_Sum_o) *
    gripper_para.gripper_x_ki + gripper_para.gripper_x_ki * rtb_Switch2_jf) *
    0.001F;

  /* Update for DiscreteIntegrator: '<S412>/Filter' */
  rtDW.Filter_DSTATE_a += 0.001F * rtb_FilterCoefficient_b;
}

/* Model initialize function */
void PID_MODEL_SYSTEM_initialize(void)
{
  {
    int32_T ForEach_itr_o;

    /* InitializeConditions for DiscreteIntegrator: '<S364>/Integrator' */
    rtDW.Integrator_PrevResetState = 2;

    /* InitializeConditions for DiscreteIntegrator: '<S359>/Filter' */
    rtDW.Filter_PrevResetState = 2;

    /* InitializeConditions for DiscreteIntegrator: '<S417>/Integrator' */
    rtDW.Integrator_PrevResetState_a = 2;

    /* InitializeConditions for DiscreteIntegrator: '<S412>/Filter' */
    rtDW.Filter_PrevResetState_n = 2;

    /* SystemInitialize for Iterator SubSystem: '<Root>/For Each Subsystem' */
    for (ForEach_itr_o = 0; ForEach_itr_o < 24; ForEach_itr_o++) {
      /* SystemInitialize for IfAction SubSystem: '<S1>/If Action_speed Subsystem' */
      /* InitializeConditions for DiscreteIntegrator: '<S41>/Integrator' */
      rtDW.CoreSubsys[ForEach_itr_o].Integrator_PrevResetState_d = 2;

      /* InitializeConditions for DiscreteIntegrator: '<S36>/Filter' */
      rtDW.CoreSubsys[ForEach_itr_o].Filter_PrevResetState_a = 2;

      /* End of SystemInitialize for SubSystem: '<S1>/If Action_speed Subsystem' */

      /* SystemInitialize for IfAction SubSystem: '<S1>/If Action_speed Subsystem1' */
      /* InitializeConditions for DiscreteIntegrator: '<S90>/Filter' */
      rtDW.CoreSubsys[ForEach_itr_o].Filter_PrevResetState = 2;

      /* InitializeConditions for DiscreteIntegrator: '<S95>/Integrator' */
      rtDW.CoreSubsys[ForEach_itr_o].Integrator_PrevResetState = 2;

      /* End of SystemInitialize for SubSystem: '<S1>/If Action_speed Subsystem1' */
    }

    /* End of SystemInitialize for SubSystem: '<Root>/For Each Subsystem' */

    /* SystemInitialize for Iterator SubSystem: '<Root>/For Each Subsystem1' */
    /* InitializeConditions for DiscreteIntegrator: '<S256>/Integrator' */
    rtDW.CoreSubsys_p[0].Integrator_PrevResetState = 2;

    /* InitializeConditions for DiscreteIntegrator: '<S251>/Filter' */
    rtDW.CoreSubsys_p[0].Filter_PrevResetState = 2;

    /* InitializeConditions for DiscreteIntegrator: '<S309>/Integrator' */
    rtDW.CoreSubsys_p[0].Integrator_PrevResetState_c = 2;

    /* InitializeConditions for DiscreteIntegrator: '<S304>/Filter' */
    rtDW.CoreSubsys_p[0].Filter_PrevResetState_h = 2;

    /* InitializeConditions for DiscreteIntegrator: '<S203>/Integrator' */
    rtDW.CoreSubsys_p[0].Integrator_PrevResetState_k = 2;

    /* InitializeConditions for DiscreteIntegrator: '<S198>/Filter' */
    rtDW.CoreSubsys_p[0].Filter_PrevResetState_p = 2;

    /* InitializeConditions for DiscreteIntegrator: '<S256>/Integrator' */
    rtDW.CoreSubsys_p[1].Integrator_PrevResetState = 2;

    /* InitializeConditions for DiscreteIntegrator: '<S251>/Filter' */
    rtDW.CoreSubsys_p[1].Filter_PrevResetState = 2;

    /* InitializeConditions for DiscreteIntegrator: '<S309>/Integrator' */
    rtDW.CoreSubsys_p[1].Integrator_PrevResetState_c = 2;

    /* InitializeConditions for DiscreteIntegrator: '<S304>/Filter' */
    rtDW.CoreSubsys_p[1].Filter_PrevResetState_h = 2;

    /* InitializeConditions for DiscreteIntegrator: '<S203>/Integrator' */
    rtDW.CoreSubsys_p[1].Integrator_PrevResetState_k = 2;

    /* InitializeConditions for DiscreteIntegrator: '<S198>/Filter' */
    rtDW.CoreSubsys_p[1].Filter_PrevResetState_p = 2;

    /* End of SystemInitialize for SubSystem: '<Root>/For Each Subsystem1' */
  }
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
