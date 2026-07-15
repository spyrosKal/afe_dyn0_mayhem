#ifndef INC_AFE_SENSE_H_
#define INC_AFE_SENSE_H_

#include <stdint.h>
#include <math.h>
#include "afe_params.h"
#include "adc.h"
#include "stm32h7xx_hal.h"

#define VDC_ARRAY_SIZE        8
#define SUPPLY_ARRAY_SIZE     40
#define IGBT_TEMP_ARRAY_SIZE  40

#define MCU_MAX_TEMP          120.0f  /* °C */

#define TS_CAL1         ((uint16_t*)0x1FF1E820)
#define TS_CAL2         ((uint16_t*)0x1FF1E840)
#define TS_CAL1_TEMP    30.0f
#define TS_CAL2_TEMP    110.0f
#define VREFINT_CAL     ((uint16_t*)0x1FF1E860)

typedef struct {
    uint8_t  first_loop_flag;
    uint16_t sample_number;
    int16_t  iterration_index;
    int32_t  *array;
    int32_t  value;
    int32_t  mov;

} Moving_avg;

typedef struct {
    uint16_t NTC_B;
    uint8_t  TEMP_25;
    uint16_t RESISTANCE_25;
    uint16_t resistor;
    float    iso_dcdc_vref;
    float    ntc_voltage;
    float    ntc_voltage_int;
    float    ntc_resistance;
    float    resistor_ratio;
    float    log_resistor;
    float    temp;

} IGBT_Temp;

typedef struct {
    float    supply_3V3;
    float    supply_5V0;
    float    supply_5V6;
    float    supply_12V0;
    float    supply_24V0;
    float    vref;
    double   vrefint;
    float    Vdc_adc_voltage;
    float    Vdc;
    int32_t  Vdc_adc;
    float    mcu_temp;

} Supply;

typedef struct {
    float Vdc_actual;
    float Vdc_max;
    float Va;
    float Vb;
    float Vc;
    float Ia;
    float Ib;
    float Ic;

} Sense_Struct;

extern Supply       supply;
extern IGBT_Temp    igbt_temp;
extern Sense_Struct sense;

int32_t     Moving_Average(Moving_avg *mov_avg);
void        Sensors_Init(Sense_Struct *sense);
void        Temp_Init(Supply *supply, IGBT_Temp *igbt_temp);
void        Vdc_sense(Supply *supply, Sense_Struct *sense, float ovp_thres, float uvp_thres);
AFE_Error_t IGBT_Temp_sense(Supply *supply, IGBT_Temp *igbt_temp, float igbt_max_thres);
AFE_Error_t Supply_sense(Supply *supply);
AFE_Error_t MCU_Temp_sense(Supply *supply);


#endif /* INC_AFE_SENSE_H_ */
