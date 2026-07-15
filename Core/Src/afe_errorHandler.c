/*
 * afe_errorHandler.c
 *
 *  Created on: 9 Mar 2026
 *      Author: spyro
 */

#include "afe_errorHandler.h"
#include "afe_startup.h"
#include "afe_protection.h"

AFE_ErrorHandler_t err_handler = {0};

static void AFE_Kill_PWM(void)
{
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);
}

AFE_ErrorSeverity_t AFE_Get_Severity(AFE_Error_t error)
{
    switch (error)
    {
        /* Fatal — stop everything and reset MCU */
        case AFE_ERR_ADC:
        case AFE_ERR_PWM:
        case AFE_ERR_PRECHARGE_TIMEOUT:
        case AFE_ERR_SPI:
        case ADC_INIT_ERROR:
        case TIMER_INIT_ERROR:
        	return ERR_SEVERITY_FATAL;

        /* Critical — stop AFE, require manual restart via AFE_Error_Clear() */
        case AFE_ERR_OCD:
        case AFE_ERR_OVERVOLTAGE:
        case AFE_ERR_UNDERVOLTAGE:
        case AFE_ERR_GRID_VOLTAGE:
        case AFE_ERR_IGBT_OVERTEMP:
        case AFE_ERR_NO_LV_SUPPLY:
        case AFE_ERR_VREF:
		case AFE_ERR_PLL_LOCK_FAIL:
		case AFE_ERR_RAMP_FAIL:
		case AFE_ERR_PLL_LOST:
            return ERR_SEVERITY_CRITICAL;

        /* Warning — log, track time, keep running */
        case AFE_ERR_MCU_OVERTEMP:
        case AFE_ERR_SUPPLY_3V3:
        case AFE_ERR_SUPPLY_5V0:
        case AFE_ERR_SUPPLY_5V6:
        case AFE_ERR_SUPPLY_12V0:
        case AFE_ERR_DISABLE_IMPLAUSIBILITY:
        case AFE_ERR_ENABLE_IMPLAUSIBILITY:

            return ERR_SEVERITY_WARNING;

        default:
            return ERR_SEVERITY_NONE;
    }
}

/* =========================================================================
 * AFE_Error_Handler
 * Call whenever an error is detected — from fast loop, slow loop, or main.
 *
 * FATAL    : kill PWM, disable GD, reset MCU after FATAL_RESET_DELAY_MS
 * CRITICAL : kill PWM, disable GD, latch fault — waits for AFE_Error_Clear()
 * WARNING  : latch for logging, track time, keep running
 *
 * Error latching:
 *   - err_handler.error_counter resets to 0 on every non-OK call
 *   - AFE_Error_Clear() only clears after counter reaches OK_LATCH_COUNT
 *   - This prevents noise spikes from clearing a real fault too fast
 * ========================================================================= */
void AFE_Error_Handler(AFE_Error_t error)
{
    if (error == AFE_OK)
    {
        /* Count consecutive OK calls — used by AFE_Error_Clear() */
        if (err_handler.error_counter < OK_LATCH_COUNT)
            err_handler.error_counter++;
        return;
    }

    /* Non-OK: reset counter so Clear() has to wait again */
    err_handler.error_counter      = 0;
    err_handler.last_error         = error;
    err_handler.fault_active       = 1;
    err_handler.fault_timestamp_ms = HAL_GetTick();

    AFE_ErrorSeverity_t severity = AFE_Get_Severity(error);
    err_handler.severity         = severity;

    /* Track highest severity seen — never downgrade until explicit clear */
    if (severity > err_handler.latched_severity)
        err_handler.latched_severity = severity;

    /* Signal fault on LED */
    HAL_GPIO_WritePin(MCU_OK_IND_GPIO_Port, MCU_OK_IND_Pin, GPIO_PIN_SET);

    switch (severity)
    {
        /* ----------------------------------------------------------------
         * FATAL — no recovery possible, reset MCU
         * ---------------------------------------------------------------- */
        case ERR_SEVERITY_FATAL:
            AFE_Kill_PWM();
            DISABLE_GD();

            prot.fault_triggered = 1;
            prot.fault_code      = FAULT_FATAL;

            startup_reset();

            /* ISR-safe delay: HAL_Delay() hangs forever when called from an
             * interrupt that outprioritizes SysTick (uwTick frozen). Use the
             * DWT cycle counter instead.                                    */
            {
                uint32_t start = DWT->CYCCNT;
                uint32_t wait  = (SystemCoreClock / 1000u) * FATAL_RESET_DELAY_MS;
                while ((DWT->CYCCNT - start) < wait) { __NOP(); }
            }
            NVIC_SystemReset();
            break;

        /* ----------------------------------------------------------------
         * CRITICAL — stop AFE, latch fault, wait for external clear
         * ---------------------------------------------------------------- */
        case ERR_SEVERITY_CRITICAL:
            AFE_Kill_PWM();
            DISABLE_GD();

            prot.fault_triggered = 1;

            startup_trigger_fault();
            break;

        /* ----------------------------------------------------------------
         * WARNING — log and track. Keep running.
         * First occurrence: record timestamp so Clear() can enforce hold time.
         * ---------------------------------------------------------------- */
        case ERR_SEVERITY_WARNING:
            if (!err_handler.warning_flag) {
                err_handler.warning_flag    = 1;
                err_handler.warning_tick_ms = HAL_GetTick();
            }
            break;

        default:
            break;
    }
}

/* =========================================================================
 * AFE_Error_Clear
 * Call this externally (e.g. from CAN command, button, or slow loop) when
 * the fault condition has been resolved and a restart is requested.
 *
 * Will REFUSE to clear if:
 *   - A warning occurred less than WARNING_HOLD_MS ago
 *   - The error counter has not reached OK_LATCH_COUNT consecutive OK calls
 *     (meaning the fault condition is still present or just disappeared)
 *
 * Returns 1 if clear was successful, 0 if refused.
 * ========================================================================= */
uint8_t AFE_Error_Clear(void)
{
    /* Check warning hold time — don't allow restart too soon after a warning */
    if (err_handler.warning_flag) {
        uint32_t elapsed = HAL_GetTick() - err_handler.warning_tick_ms;
        if (elapsed < WARNING_HOLD_MS) {
            /* Not ready yet — tell caller how long remains if needed */
            return 0;
        }
        err_handler.warning_flag = 0;
    }

    /* Check latch counter — fault must have been gone for OK_LATCH_COUNT calls */
    if (err_handler.error_counter < OK_LATCH_COUNT) {
        return 0;
    }

    /* All checks passed — clear everything */
    Protections_Reset(&prot);
    startup_reset();

    err_handler.fault_active     = 0;
    err_handler.severity         = ERR_SEVERITY_NONE;
    err_handler.latched_severity = ERR_SEVERITY_NONE;
    err_handler.last_error       = AFE_OK;
    err_handler.error_counter    = 0;
    err_handler.warning_flag     = 0;

    HAL_GPIO_WritePin(MCU_OK_IND_GPIO_Port, MCU_OK_IND_Pin, GPIO_PIN_RESET);

    return 1;
}

void AFE_MCU_Status_Check(void)
{
    if (hadc1.ErrorCode != HAL_ADC_ERROR_NONE ||
        hadc2.ErrorCode != HAL_ADC_ERROR_NONE ||
        hadc3.ErrorCode != HAL_ADC_ERROR_NONE)
    {
        AFE_Error_Handler(AFE_ERR_ADC);
    }
}
