#ifndef INC_AFE_CONTROLS_H_
#define INC_AFE_CONTROLS_H_

#include <stdint.h>
#include <math.h>

#define GRID_vLL           230.0f
#define F_GRID             50.0f
#define W_GRID             (2.0f * M_PI * F_GRID)
#define V_GRID_PEAK        (GRID_vLL * M_SQRT2) / M_SQRT3
#define PLL_PRESENCE_THRES (V_GRID_PEAK * 0.90f)

#define F_SW            10000.0f
#define CC_TS           1.0f  / (2.0f * F_SW)
#define VC_TS           10.0f / (2.0f *F_SW)
#define PLL_TS          1.0f  / (2.0f * F_SW)

#define PLL_KP          0.4f
#define PLL_KI          5.0f
#define PLL_W_LIMIT     (W_GRID * 0.1f)
#define PLL_LOCK_THR    6.0f    /* |Vg_q| lock window; ~1.8 deg phase on 190 Vpk grid */
#define PLL_LOCK_HYST_N 15      /* consecutive samples to change lock state */

#define CC_KP           4.2f
#define CC_KI           333.333f
#define CC_L            1.25e-3f
#define CC_V_MAX        1e6f

#define VC_KP           0.002f
#define VC_KI           0.31f
#define VC_ID_MAX       100.0f

typedef struct {
	float Kp;
	float Ki;

	float limMin;
	float limMax;

	float antiw;

	float T;

	float integrator;
	float prevError;

	float out;

} PI_t;


typedef struct {
    PI_t    pi;
    float   theta;
    float   w;
    float   Vg_d;
    float   Vg_q;
    float   Vg_mag;
    uint8_t locked;     /* 1 when |Vg_q| < AFE_PLL_LOCK_THR               */

    float Vg_threshold;

} PLL_t;

typedef struct {
    PI_t  pi_d;
    PI_t  pi_q;
    float L;
    float Vd_out;
    float Vq_out;

} CC_t;

typedef struct {
    PI_t  pi;
    float Id_ref;

} VC_t;

typedef struct {
    float    V_alpha, V_beta;
    float    Va, Vb, Vc;
    uint32_t ccr1, ccr2, ccr3;

} PWM_t;

extern PLL_t pll;
extern CC_t  cc;
extern VC_t  vc;
extern PWM_t pwm;

void  PI_Init  (PI_t *pi);
float PI_Update(PI_t *pi, float reference, float measurement);

void pll_init  (float kp, float ki, float Vg_threshold);
void pll_reset (void);
void pll_update(float Va, float Vb, float Vc);

void cc_init  (float kp, float ki, float ts, float L, float out_max);
void cc_update(float Id_ref, float Iq_ref, float Id, float Iq, float Vg_d, float Vg_q, float w, float Vdc, uint8_t enabled);

void vc_init  (float kp, float ki, float ts, float out_max);
void vc_update(float reference, float actual, uint8_t enabled, float dynamic_limit);

void pwm_update(float Vd, float Vq, float theta, float Vdc);


#endif /* INC_AFE_CONTROLS_H_ */
