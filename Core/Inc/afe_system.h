#ifndef INC_AFE_SYSTEM_H_
#define INC_AFE_SYSTEM_H_

#include "afe_controls.h"
#include "afe_startup.h"
#include "afe_protection.h"
#include "afe_limiters.h"
#include "afe_sense.h"
#include "afe_errorHandler.h"
#include "stm32h7xx_ll_gpio.h"

#define AFE_IMAX_RATED  100.0f   /* A */
#define Vref            3.3f    /* V — nominal reference voltage  */

#define ADC1_G4 4095.f
#define BUF_SIZE 4

#define VG_DIVIDER_RATIO (2000.f + 2000.f + 20.f) / 20.f   /* = 201 */
#define VG_SCALE         (2.0f * 3.3f / 4095.0f * VG_DIVIDER_RATIO)

#define ADCVAL_TO_ADCVOLT(adcval) ( ( ( adcval - (ADC1_G4) / 2.0f ) * ( (vreff) ) / 1000.f / (ADC1_G4) ) )
#define ADCVAL_TO_VOLT(adcval) ( ( ( adcval - (ADC1_G4) / 2.0f ) * ( (vreff) ) / 1000.f / (ADC1_G4) ) * (VG_DIVIDER_RATIO) )

#define SENSOR_V_PER_AMP 0.012f
#define AMPLIFIER_GAIN	 0.49809588661f
#define ADCVAL_TO_AMP(adcvall, vref) ( ( ( adcvall - (ADC1_FS) / 2.0f ) * ( (vref) ) /1000.f / (ADC1_FS)) / (SENSOR_V_PER_AMP / AMPLIFIER_GAIN) )

#define IO_FILTER_COEFF 0.05f

#define VSPIKE_THR 40.0f

typedef union
{
	uint8_t  u8_buf[BUF_SIZE *2];
	uint16_t u16_buf[BUF_SIZE];

} Spi_rx_union;

typedef struct
{
	float cc_time;
	float cc_ts;
	float sp_time;
	float sp_ts;

}interval_t;

typedef struct
{
    uint8_t ocd_a_fault;
    uint8_t ocd_b_fault;
    uint8_t ocd_c_fault;
    uint8_t ovl_dc_fault;
    uint8_t inv_ok_fault;
    uint8_t q_inv_ok_fault;
    uint8_t gd_flt_fault;
    uint8_t gd_rdy_fault;
    uint8_t mcu_enable_readback_status;

} HW_Status_Types;

extern HW_Status_Types hw_status;

extern uint8_t afe_enable_cmd;

extern float Id_meas;   /* measured d-axis current (fast loop) */
extern float Iq_meas;   /* measured q-axis current (fast loop) */

extern Spi_rx_union spi_snap;   /* last completed SPI frame from G4 sense board */

extern void CLC_DELAY(uint32_t delay);

void AFE_System_Init(void);
void AFE_Fast_Loop(void);
void AFE_Slow_Loop(void);

void Hardware_Read_Status(void);
AFE_Error_t MCU_Implausibility_Check(void);


#endif /* INC_AFE_SYSTEM_H_ */
