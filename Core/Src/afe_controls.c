/*
 * afe_controls.c
 *
 *  Created on: 9 Mar 2026
 *      Author: spyro
 */

#include "afe_params.h"
#include "afe_controls.h"
#include "tim.h"
#include "stm32h7xx_hal.h"

PLL_t pll = {0};
VC_t  vc  = {0};
CC_t  cc  = {0};
PWM_t pwm = {0};

void PI_Init(PI_t *pi)
{
    pi->integrator = 0.0f;
    pi->prevError  = 0.0f;
    pi->antiw      = 0.0f;
    pi->out        = 0.0f;
}

float PI_Update(PI_t *pi, float setpoint, float measurement)
{
    float error = setpoint - measurement;

    float proportional = pi->Kp * error;

    float integral_error = error + (pi->antiw / pi->Kp);

    pi->integrator = pi->integrator + 0.5f * pi->Ki * pi->T * (integral_error + pi->prevError);

    pi->out = proportional + pi->integrator;

    float out_sat = pi->out;

    if      (out_sat > pi->limMax) out_sat = pi->limMax;
    else if (out_sat < pi->limMin) out_sat = pi->limMin;

    pi->antiw     = out_sat - pi->out;
    pi->out       = out_sat;
    pi->prevError = integral_error;

    return pi->out;
}

void pll_init(float kp, float ki, float Vg_threshold)
{
    PI_Init(&pll.pi);

    pll.pi.Kp     =  kp;
    pll.pi.Ki     =  ki;
    pll.pi.T      =  PLL_TS;
    pll.pi.limMax =  PLL_W_LIMIT;
    pll.pi.limMin = -PLL_W_LIMIT;

    pll.theta  = 0.0f;
    pll.w      = W_GRID;
    pll.Vg_d   = 0.0f;
    pll.Vg_q   = 0.0f;
    pll.Vg_mag = 0.0f;
    pll.locked = 0;
    pll.Vg_threshold = Vg_threshold;
}

void pll_reset(void)
{
    /* Freeze angle — don't snap to 0 mid-operation (causes current spike).
     * Clear integrator so PI restarts cleanly from the current angle.     */
    PI_Init(&pll.pi);

    pll.w      = W_GRID;
    pll.Vg_d   = 0.0f;
    pll.Vg_q   = 0.0f;
    pll.Vg_mag = 0.0f;
    pll.locked = 0;
}

void pll_update(float Va, float Vb, float Vc)
{
    float V_alpha, V_beta;
    CLARKEF(Va, Vb, Vc, &V_alpha, &V_beta);
    PARKF(pll.theta, V_alpha, V_beta, &pll.Vg_d, &pll.Vg_q);

    float omega_corr = PI_Update(&pll.pi, pll.Vg_q, 0.0f);

    pll.w = W_GRID + omega_corr;

    pll.theta += pll.w * PLL_TS;

    if      (pll.theta >= 2.0f * M_PI) pll.theta -= 2.0f * M_PI;
    else if (pll.theta <  0.0f)        pll.theta += 2.0f * M_PI;

    pll.Vg_mag = pll.Vg_d;

    /* Lock hysteresis: require PLL_LOCK_HYST_N consecutive samples in the
     * good/bad condition before changing state, so a single disturbed
     * sample cannot flap the lock flag.                                  */
    {
        uint8_t cond = (fabsf(pll.Vg_q) < PLL_LOCK_THR &&
                        pll.Vg_mag > pll.Vg_threshold) ? 1u : 0u;
        static uint8_t lock_cnt, unlock_cnt;

        if (cond) {
            unlock_cnt = 0;
            if (lock_cnt < PLL_LOCK_HYST_N) lock_cnt++;
            if (lock_cnt >= PLL_LOCK_HYST_N) pll.locked = 1u;
        } else {
            lock_cnt = 0;
            if (unlock_cnt < PLL_LOCK_HYST_N) unlock_cnt++;
            if (unlock_cnt >= PLL_LOCK_HYST_N) pll.locked = 0u;
        }
    }

//    float omega_corr = 0.0f; // Disable the PI controller entirely
//
//    // Force it to spin exactly at the 50Hz grid speed
//    pll.w = 314.159f;
//    pll.theta += pll.w * PLL_TS;
}

void cc_init(float kp, float ki, float ts, float L, float out_max)
{
    PI_Init(&cc.pi_d);

    cc.pi_d.Kp     =  kp;
    cc.pi_d.Ki     =  ki;
    cc.pi_d.T      =  ts;
    cc.pi_d.limMax =  out_max;
    cc.pi_d.limMin = -out_max;

    PI_Init(&cc.pi_q);

    cc.pi_q.Kp     =  kp;
    cc.pi_q.Ki     =  ki;
    cc.pi_q.T      =  ts;
    cc.pi_q.limMax =  out_max;
    cc.pi_q.limMin = -out_max;

    cc.L      = L;
    cc.Vd_out = 0.0f;
    cc.Vq_out = 0.0f;
}

void cc_update(float Id_ref, float Iq_ref, float Id, float Iq, float Vg_d, float Vg_q, float w, float Vdc, uint8_t enabled)
{
    if (!enabled)
    {
        PI_Init(&cc.pi_d);
        PI_Init(&cc.pi_q);

        cc.Vd_out = 0.0f;
        cc.Vq_out = 0.0f;

        return;
    }

    float Vd_pi = PI_Update(&cc.pi_d, Id_ref, Id);
    float Vq_pi = PI_Update(&cc.pi_q, Iq_ref, Iq);

    float Vd_nonsat = Vd_pi - w * cc.L * Iq + Vg_d;
    float Vq_nonsat = Vq_pi + w * cc.L * Id + Vg_q;

    float Vmax  = Vdc * (1.0f / M_SQRT3);
    float Vd_sat = Vd_nonsat;
    float Vq_sat = Vq_nonsat;

    VECTOR_SAT(Vd_sat, Vq_sat, Vmax);

    cc.pi_d.antiw = Vd_sat - Vd_nonsat;
    cc.pi_q.antiw = Vq_sat - Vq_nonsat;

    cc.Vd_out = Vd_sat;
    cc.Vq_out = Vq_sat;
}

void vc_init(float kp, float ki, float ts, float out_max)
{
    PI_Init(&vc.pi);

    vc.pi.Kp     =  kp;
    vc.pi.Ki     =  ki;
    vc.pi.T      =  ts;
    vc.pi.limMax =  out_max;
    vc.pi.limMin = -out_max;
    vc.Id_ref    =  0.0f;
}

void vc_update(float reference, float actual, uint8_t enabled, float dynamic_limit)
{
    if (!enabled)
    {
        PI_Init(&vc.pi);
        vc.Id_ref = 0.0f;

        return;
    }

    vc.pi.limMax = dynamic_limit;
    vc.pi.limMin = -dynamic_limit;

    float ref_squared = reference * reference;
    float act_squared = actual * actual;

    vc.Id_ref = PI_Update(&vc.pi, ref_squared, act_squared);
}

void pwm_update(float Vd, float Vq, float theta, float Vdc)
{
    if (Vdc < 10.0f)
    {
        uint32_t mid = htim1.Instance->ARR / 2u;
        TIM1->CCR1 = mid;
        TIM1->CCR2 = mid;
        TIM1->CCR3 = mid;
        return;
    }

    INVERSE_PARKF(theta, &pwm.V_alpha, &pwm.V_beta, Vd, Vq);
    INVERSE_CLARKEF(&pwm.Va, &pwm.Vb, &pwm.Vc, pwm.V_alpha, pwm.V_beta);

    float Vmax_ph  = fmaxf(fmaxf(pwm.Va, pwm.Vb), pwm.Vc);
    float Vmin_ph  = fminf(fminf(pwm.Va, pwm.Vb), pwm.Vc);
    float V_offset = -0.5f * (Vmax_ph + Vmin_ph);

    float    inv_Vdc = 1.0f / Vdc;
    uint32_t ARR     = htim1.Instance->ARR;

    TIM1->CCR1 = (uint32_t)(((pwm.Va + V_offset) * inv_Vdc + 0.5f) * (float)ARR);
    TIM1->CCR2 = (uint32_t)(((pwm.Vb + V_offset) * inv_Vdc + 0.5f) * (float)ARR);
    TIM1->CCR3 = (uint32_t)(((pwm.Vc + V_offset) * inv_Vdc + 0.5f) * (float)ARR);
}

