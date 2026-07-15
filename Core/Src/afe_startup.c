/*
 * afe_startup.c
 *
 *  Created on: 5 Mar 2026
 *      Author: spyro
 */

#include "main.h"
#include "afe_params.h"
#include "afe_controls.h"
#include "afe_startup.h"
#include "afe_system.h"
#include "log_data.h"      /* settings.vdc_ref (GUI-adjustable) */

Startup_t startup = {0};

/* -------------------------------------------------------------------
 * Runtime Vdc target.
 * Default = AFE_VDC_REF (the compile-time define, loaded into
 * settings.vdc_ref at boot). The GUI may change settings.vdc_ref, but
 * only values inside the safe window are accepted:
 *   - must be above the passive rectified peak (boost must make sense)
 *   - hard ceiling 450 V (0.9 x the 500 V OVP threshold)
 * Anything outside falls back to AFE_VDC_REF.
 * ------------------------------------------------------------------- */
static inline float vdc_target(void)
{
    float v = settings.vdc_ref;
    if (v < (V_DC_PASSIVE_MAX * 0.93f) || v > 600.0f)
        return AFE_VDC_REF;
    return v;
}

static float timer_ms   = 0.0f;
static float ramp_start = 0.0f;
static float ramp_timer = 0.0f;


void startup_reset(void)
{
    startup.state        = STARTUP_OFF;
    startup.gd_enable    = 0;
    startup.relay_bypass = 0;
    startup.vc_enable    = 0;
    startup.Id_ref       = 0.0f;
    startup.Iq_ref       = 0.0f;
    startup.Vdc_ref      = 0.0f;
    startup.fault        = 0;
    startup.ready        = 0;

    timer_ms   = 0.0f;
    ramp_start = 0.0f;
    ramp_timer = 0.0f;
}

void startup_trigger_fault(void)
{
    startup.state = STARTUP_FAULT;
    startup.fault = 1;
}

void startup_update(uint16_t afe_enable, float Vdc_actual)
{
    if (!afe_enable && startup.state != STARTUP_FAULT && startup.state != STARTUP_OFF)
    {
        startup_reset();
    }

    if (startup.gd_enable && !pll.locked)
    {
    	AFE_Error_Handler(AFE_ERR_PLL_LOST);
        //startup_trigger_fault();
    }

    if (!startup.vc_enable)
    {
        startup.Vdc_ref = Vdc_actual;
    }

    switch (startup.state)
    {
        case STARTUP_OFF:

            startup.gd_enable    = 0;
            startup.relay_bypass = 0;
            startup.vc_enable    = 0;
            startup.Id_ref       = 0.0f;
            startup.Iq_ref       = 0.0f;
            startup.ready        = 0;
            timer_ms             = 0.0f;

            if (afe_enable)
            {
            	if (pll.locked)
            	{
                startup.state = STARTUP_PRECHARGE;
            	}
            }
            break;

        case STARTUP_PRECHARGE:

            startup.gd_enable    = 0;
            startup.relay_bypass = 0;
            startup.vc_enable    = 0;

            timer_ms += STARTUP_TS * 1000.0f;

            if (Vdc_actual >= V_PRECHARGE_EXIT) {
                startup.state = STARTUP_SOFT_START;
                timer_ms      = 0.0f;
                break;
            }

            if (timer_ms >= PRECHARGE_TIMEOUT_MS)
            {
                //startup_trigger_fault();
                AFE_Error_Handler(AFE_ERR_PRECHARGE_TIMEOUT);
            }
            break;

        case STARTUP_SOFT_START:

            startup.gd_enable    = 1;
            startup.relay_bypass = 0;
            startup.vc_enable    = 0;
            startup.Id_ref       = 0.0f;
            startup.Iq_ref       = 0.0f;

            timer_ms += STARTUP_TS * 1000.0f;

            if (pll.locked && timer_ms >= SOFT_START_MS)
            {
                startup.state = STARTUP_BYPASS;
                timer_ms      = 0.0f;
            }
            else if (!pll.locked && timer_ms >= PLL_LOCK_TIMEOUT_MS)
            {
                //startup_trigger_fault();
                AFE_Error_Handler(AFE_ERR_PLL_LOCK_FAIL);
            }
            break;

        case STARTUP_BYPASS:

            startup.gd_enable    = 1;
            startup.relay_bypass = 1;
            startup.vc_enable    = 0;
            startup.Id_ref       = 0.0f;
            startup.Iq_ref       = 0.0f;

            if (Vdc_actual >= (AFE_VDC_REF * 0.93f))
			{
				timer_ms += STARTUP_TS * 1000.0f;

				if (timer_ms >= BYPASS_SETTLE_MS) {
					ramp_start    = Vdc_actual;
					ramp_timer    = 0.0f;
					timer_ms      = 0.0f;
					startup.state = STARTUP_RAMP;
				}
			}
			else
			{
				// External relay hasn't closed yet, or bus hasn't stabilized.
				// Keep the timer at 0 and wait safely.
				timer_ms = 0.0f;
			}
			break;

        case STARTUP_RAMP:

            startup.gd_enable = 1;
            startup.vc_enable = 1;
            startup.relay_bypass = 1;

            ramp_timer += STARTUP_TS;

            float factor = ramp_timer / RAMP_TIME_S;
			if (factor >= 1.0f)
			{
				factor = 1.0f;

				if (Vdc_actual >= (vdc_target() * 0.95f))
				{
					startup.state = STARTUP_RUNNING;
				}
				else
				{
					// The AFE failed to reach the target voltage.
					// The load is too high or the grid dropped. Fault out.
					//startup_trigger_fault();
					AFE_Error_Handler(AFE_ERR_RAMP_FAIL);
				}
			}

			// Continuously feed the shifting reference to the controller
			startup.Vdc_ref = ramp_start + (vdc_target() - ramp_start) * factor;
			break;

        case STARTUP_RUNNING:

            if (!pll.locked)
            {
                //startup_trigger_fault();
                AFE_Error_Handler(AFE_ERR_PLL_LOST);
                break;
            }

            startup.gd_enable    = 1;
            startup.vc_enable    = 1;
            startup.relay_bypass = 1;

            startup.Vdc_ref      = vdc_target();

            if (Vdc_actual >= (vdc_target() * 0.98f))
			{
				startup.ready = 1;
			}
			else
			{
				// Hold the ready flag low until the capacitors finish charging
				startup.ready = 0;
			}
            break;

        case STARTUP_FAULT:

            startup.gd_enable    = 0;
            startup.vc_enable    = 0;
            startup.relay_bypass = 0;
            startup.Id_ref       = 0.0f;
            startup.Iq_ref       = 0.0f;
            startup.Vdc_ref      = 0.0f;
            startup.ready        = 0;
            break;
    }

//    if (startup.relay_bypass == 1)
//        {
//            HAL_GPIO_WritePin(INV_OK_GPIO_Port, INV_OK_Pin, GPIO_PIN_SET);
//        }
//        else
//        {
//            HAL_GPIO_WritePin(INV_OK_GPIO_Port, INV_OK_Pin, GPIO_PIN_RESET);
//        }

    static uint8_t prev_gd_enable = 0;

	if (startup.gd_enable == 1)
	{
		ENABLE_GD();

		if (prev_gd_enable == 0)
		{
			CLC_DELAY(200);
			LATCHRESET_HIGH();
			CLC_DELAY(200);
			LATCHRESET_LOW();
		}
	}
	else
	{
		DISABLE_GD();
	}

	prev_gd_enable = startup.gd_enable;
}

