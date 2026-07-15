#ifndef INC_AFE_ERRORHANDLER_H_
#define INC_AFE_ERRORHANDLER_H_

#include <stdint.h>
#include "stm32h7xx_hal.h"
#include "gpio.h"
#include "tim.h"
#include "afe_params.h"

/* ===============================================================================
 * Timing constants
 * WARNING_HOLD_MS      : minimum time after a warning before Clear() is allowed
 * FATAL_RESET_DELAY_MS : delay before MCU reset on fatal error (for USB flush)
 * OK_LATCH_COUNT       : how many consecutive OK calls needed before Clear() works
 *                        at 1kHz slow loop rate: 50 = 50ms, 100 = 100ms
 * =============================================================================== */

#define FATAL_RESET_DELAY_MS    3000u
#define WARNING_HOLD_MS         2000u
#define OK_LATCH_COUNT          200u

typedef enum {

    ERR_SEVERITY_NONE     = 0,
    ERR_SEVERITY_WARNING     ,
    ERR_SEVERITY_CRITICAL    ,
    ERR_SEVERITY_FATAL       ,

} AFE_ErrorSeverity_t;

/* =========================================================================
 * Error handler state struct
 *
 * fault_active      : 1 = a fault is currently active
 * last_error        : last error code seen (never cleared until AFE_Error_Clear)
 * severity          : severity of last error
 * latched_severity  : highest severity seen — only goes down on explicit clear
 * fault_timestamp_ms: HAL_GetTick() at time of last fault
 * warning_flag      : 1 = a warning occurred, hold time being tracked
 * warning_tick_ms   : HAL_GetTick() at time warning first occurred
 * error_counter     : counts consecutive OK calls — used by Clear() latch logic
 * ========================================================================= */

typedef struct
{
    AFE_Error_t         last_error;
    AFE_ErrorSeverity_t severity;
    AFE_ErrorSeverity_t latched_severity;
    uint8_t             fault_active;
    uint32_t            fault_timestamp_ms;
    uint8_t             warning_flag;
    uint32_t            warning_tick_ms;
    uint16_t            error_counter;

} AFE_ErrorHandler_t;

extern AFE_ErrorHandler_t err_handler;

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern ADC_HandleTypeDef hadc3;

void                AFE_MCU_Status_Check(void);
void                AFE_Error_Handler (AFE_Error_t error);
AFE_ErrorSeverity_t AFE_Get_Severity  (AFE_Error_t error);
uint8_t             AFE_Error_Clear   (void);             /* returns 1 if cleared, 0 if refused */

#endif /* INC_AFE_ERRORHANDLER_H_ */
