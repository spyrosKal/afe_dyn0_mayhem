#ifndef INC_AFE_STARTUP_H_
#define INC_AFE_STARTUP_H_

#include <stdint.h>

#define STARTUP_TS          5e-4f       /* s — must match your slow loop rate (2kHz) */

// 1. Define your current testing grid voltage
#define V_GRID_LL_RMS       230.0f

// 2. Calculate the physical limits based on that grid
#define V_DC_PASSIVE_MAX    (V_GRID_LL_RMS * M_SQRT2) // ~325V for a 230V grid

// 3. Normal State Exits
#define V_PRECHARGE_EXIT    (V_DC_PASSIVE_MAX * 0.93f) // ~300V

// --- SMART RE-ENTRY THRESHOLDS ---

// Skip precharge if DC link is already near full passive peak (e.g., > 95%)
#define VDC_SKIP_PRECHARGE  (V_DC_PASSIVE_MAX * 0.95f) // ~308V

// Skip soft-start if DC link is already boosted (e.g., > 120% of passive peak)
#define VDC_SKIP_SOFT_START (V_DC_PASSIVE_MAX * 1.20f) // ~360V


#define PRECHARGE_TIMEOUT_MS    5000        /* ms — fault if bus never reaches threshold  */
#define SOFT_START_MS           3000        /* ms — PWM on, zero refs before bypass       */
#define BYPASS_SETTLE_MS        500         /* ms — wait for relay to mechanically close  */
#define RAMP_TIME_S             4.0f        /* s  — time to ramp Vdc_ref to VDC_TARGET    */
#define PLL_LOCK_TIMEOUT_MS     5000

typedef enum {
    STARTUP_OFF = 0,
    STARTUP_PRECHARGE,
    STARTUP_SOFT_START,
    STARTUP_BYPASS,
    STARTUP_RAMP,
    STARTUP_RUNNING,
    STARTUP_FAULT

} Startup_State_t;

typedef struct {
    uint8_t         gd_enable;      /* 1 = allow PWM output                  */
    uint8_t         relay_bypass;   /* 1 = close bypass relay                */
    uint8_t         vc_enable;      /* 1 = enable voltage controller         */
    float           Id_ref;         /* Id reference during startup [A]       */
    float           Iq_ref;         /* Iq reference during startup [A]       */
    float           Vdc_ref;        /* Vdc reference for VC [V]              */
    uint8_t         fault;          /* 1 = startup faulted                   */
    uint8_t         ready;

    Startup_State_t state;          /* Current state — for logging           */

} Startup_t;

extern Startup_t startup;

void startup_update(uint16_t afe_enable, float Vdc_actual);
void startup_reset(void);
void startup_trigger_fault(void);

#endif /* INC_AFE_STARTUP_H_ */
