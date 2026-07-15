/*
 * afe_sense.c
 *
 *  Created on: 9 Mar 2026
 *      Author: spyro
 */

#include "afe_sense.h"

Supply       supply    = {0};
IGBT_Temp    igbt_temp = {0};
Sense_Struct sense     = {0};

/* ── Timing state ──────────────────────────────────────────────────────── */
static uint32_t Vdc_tick       = 0;
static uint32_t tick_supp      = 0;
static uint32_t tick_igbt_temp = 0;

/* ── Moving average instances and backing arrays ─────────────────────── */
static Moving_avg Vdc_average;
static Moving_avg vref_avg;
static Moving_avg mov_avg_3V3;
static Moving_avg mov_avg_5V0;
static Moving_avg mov_avg_5V6;
static Moving_avg mov_avg_12V0;
static Moving_avg mov_avg_24V0;
static Moving_avg mov_avg_igbt_temp;
static Moving_avg mov_avg_mcu_temp;

static int32_t Vdc_arr       [VDC_ARRAY_SIZE];
static int32_t vref_arr      [SUPPLY_ARRAY_SIZE];
static int32_t V3V3_arr      [SUPPLY_ARRAY_SIZE];
static int32_t V5V0_arr      [SUPPLY_ARRAY_SIZE];
static int32_t V5V6_arr      [SUPPLY_ARRAY_SIZE];
static int32_t V12V0_arr     [SUPPLY_ARRAY_SIZE];
static int32_t V24V0_arr     [SUPPLY_ARRAY_SIZE];
static int32_t igbt_temp_arr [IGBT_TEMP_ARRAY_SIZE];
static int32_t mcu_temp_arr  [SUPPLY_ARRAY_SIZE];

int32_t Moving_Average(Moving_avg *mov_avg)
{
    int32_t output;

    if (mov_avg->first_loop_flag == 0)
    {
        mov_avg->array[mov_avg->iterration_index] = mov_avg->value;
        mov_avg->mov += mov_avg->value;
        output = mov_avg->mov / (mov_avg->iterration_index + 1);
        mov_avg->iterration_index++;
        if (mov_avg->iterration_index == mov_avg->sample_number)
        {
            mov_avg->first_loop_flag  = 1;
            mov_avg->iterration_index = 0;
        }
        return output;
    }

    mov_avg->mov -= mov_avg->array[mov_avg->iterration_index];
    mov_avg->array[mov_avg->iterration_index] = mov_avg->value;
    mov_avg->mov += mov_avg->value;
    output = roundf((float)mov_avg->mov / (float)mov_avg->sample_number);
    mov_avg->iterration_index++;
    if (mov_avg->iterration_index >= mov_avg->sample_number)
        mov_avg->iterration_index = 0;

    return output;
}

void Sensors_Init(Sense_Struct *sense)
{
    sense->Vdc_actual = 0.0f;
    sense->Vdc_max    = 0.0f;
    sense->Va = 0.0f; sense->Vb = 0.0f; sense->Vc = 0.0f;
    sense->Ia = 0.0f; sense->Ib = 0.0f; sense->Ic = 0.0f;
}

void Temp_Init(Supply *supply, IGBT_Temp *igbt_temp)
{
    igbt_temp->NTC_B         = 3433;
    igbt_temp->TEMP_25       = 25;
    igbt_temp->RESISTANCE_25 = 5000;
    igbt_temp->resistor      = 8400;
    igbt_temp->iso_dcdc_vref = 5.22f;

    Vdc_average.sample_number             = VDC_ARRAY_SIZE;
    Vdc_average.array                     = Vdc_arr;

    vref_avg.sample_number                = SUPPLY_ARRAY_SIZE;
    vref_avg.array                        = vref_arr;

    mov_avg_3V3.sample_number             = SUPPLY_ARRAY_SIZE;
    mov_avg_3V3.array                     = V3V3_arr;

    mov_avg_5V0.sample_number             = SUPPLY_ARRAY_SIZE;
    mov_avg_5V0.array                     = V5V0_arr;

    mov_avg_5V6.sample_number             = SUPPLY_ARRAY_SIZE;
    mov_avg_5V6.array                     = V5V6_arr;

    mov_avg_12V0.sample_number            = SUPPLY_ARRAY_SIZE;
    mov_avg_12V0.array                    = V12V0_arr;

    mov_avg_24V0.sample_number            = SUPPLY_ARRAY_SIZE;
    mov_avg_24V0.array                    = V24V0_arr;

    mov_avg_igbt_temp.sample_number       = IGBT_TEMP_ARRAY_SIZE;
    mov_avg_igbt_temp.array               = igbt_temp_arr;

    mov_avg_mcu_temp.sample_number        = SUPPLY_ARRAY_SIZE;
    mov_avg_mcu_temp.array                = mcu_temp_arr;
}

/* =========================================================================
 * IGBT_Temp_sense
 * Steinhart-Hart NTC → temperature. Runs at ADC3 rate (100Hz).
 * ========================================================================= */
AFE_Error_t IGBT_Temp_sense(Supply *supply, IGBT_Temp *igbt_temp, float igbt_max_thres)
{
    uint32_t elapsed = TIME_US() - tick_igbt_temp;
    if (elapsed < (uint32_t)(ADC3_SAMPLE_TIME * 1000)) return AFE_OK;

    mov_avg_igbt_temp.value    = adc_buf3[0];

    igbt_temp->ntc_voltage_int = (float)Moving_Average(&mov_avg_igbt_temp);

    igbt_temp->ntc_voltage     = (igbt_temp->ntc_voltage_int - ADC3_FS / 2.0f) * 2.0f * supply->vref / ADC3_FS;

    igbt_temp->ntc_resistance  = igbt_temp->ntc_voltage * igbt_temp->resistor / (igbt_temp->iso_dcdc_vref - igbt_temp->ntc_voltage);

    igbt_temp->resistor_ratio  = igbt_temp->ntc_resistance / (float)igbt_temp->RESISTANCE_25;
    igbt_temp->log_resistor    = logf(igbt_temp->resistor_ratio);

    igbt_temp->temp = ((igbt_temp->TEMP_25 + 273.15f) * (float)igbt_temp->NTC_B)
                      / ((float)igbt_temp->NTC_B
                      + (igbt_temp->TEMP_25 + 273.15f) * igbt_temp->log_resistor)
                      - 273.15f;

    tick_igbt_temp = TIME_US();

    if (igbt_temp->temp > igbt_max_thres) return AFE_ERR_IGBT_OVERTEMP;

    return AFE_OK;
}

/* =========================================================================
 * Supply_sense
 * LV rail monitoring. Runs at ADC3 rate (100Hz).
 * ========================================================================= */
AFE_Error_t Supply_sense(Supply *supply)
{
    uint32_t elapsed = TIME_US() - tick_supp;
    if (elapsed < (uint32_t)(ADC3_SAMPLE_TIME * 1000)) return AFE_OK;

    vref_avg.value    = adc_buf3[3];
    supply->vrefint   = Moving_Average(&vref_avg);
    uint16_t vref_cal = *VREFINT_CAL;
    supply->vref      = 3.3f * 16.0f * (float)vref_cal / (float)supply->vrefint;

    mov_avg_3V3.value  = adc_buf2[2];
    supply->supply_3V3 = (float)Moving_Average(&mov_avg_3V3) * 2.0f * supply->vref / ADC2_FS;

    mov_avg_5V0.value  = adc_buf2[1];
    supply->supply_5V0 = (float)Moving_Average(&mov_avg_5V0) * 2.92683f * supply->vref / ADC2_FS;

    mov_avg_5V6.value  = adc_buf3[4];
    supply->supply_5V6 = (float)Moving_Average(&mov_avg_5V6) * 2.92683f * supply->vref / ADC3_FS;

    mov_avg_12V0.value  = adc_buf3[5];
    supply->supply_12V0 = (float)Moving_Average(&mov_avg_12V0) * 8.3488372f * supply->vref / ADC3_FS;

    mov_avg_24V0.value  = adc_buf3[6];
    supply->supply_24V0 = (float)Moving_Average(&mov_avg_24V0) * 13.3966942f * supply->vref / ADC3_FS;

    tick_supp = TIME_US();

    if (supply->supply_24V0 < 15.0f)                                 return AFE_ERR_NO_LV_SUPPLY;
    if (supply->vref        > 3.4f   || supply->vref < 3.1f)         return AFE_ERR_VREF;
    if (supply->supply_3V3  > 3.5f   || supply->supply_3V3 < 2.9f)   return AFE_ERR_SUPPLY_3V3;
    if (supply->supply_5V0  > 5.4f   || supply->supply_5V0 < 4.5f)   return AFE_ERR_SUPPLY_5V0;
    if (supply->supply_5V6  > 8.0f   || supply->supply_5V6 < 4.5f)   return AFE_ERR_SUPPLY_5V6;
    if (supply->supply_12V0 > 13.0f  || supply->supply_12V0 < 10.0f) return AFE_ERR_SUPPLY_12V0;

    return AFE_OK;
}

/* =========================================================================
 * Vdc_sense
 * DC bus voltage from ADC2[0]. Runs at ADC2 rate (1kHz).
 * ========================================================================= */
void Vdc_sense(Supply *supply, Sense_Struct *sense, float ovp_thres, float uvp_thres)
{
    uint32_t elapsed = TIME_US() - Vdc_tick;
    if (elapsed < (uint32_t)(ADC2_SAMPLE_TIME * 1000)) return;

    Vdc_average.value  = adc_buf2[0];
    supply->Vdc_adc    = Moving_Average(&Vdc_average);

    supply->Vdc_adc_voltage = ((float)supply->Vdc_adc - ADC2_FS / 2.0f) * 2.0f * supply->vref / ADC2_FS - 0.00146f;

    supply->Vdc       = supply->Vdc_adc_voltage / 0.0029479505595f;
    sense->Vdc_actual = supply->Vdc;

    if (fabsf(sense->Vdc_actual) > sense->Vdc_max)
        sense->Vdc_max = fabsf(sense->Vdc_actual);

    Vdc_tick = TIME_US();

//    if (supply->Vdc > ovp_thres) return AFE_ERR_OVERVOLTAGE;
//    if (supply->Vdc < uvp_thres) return AFE_ERR_UNDERVOLTAGE;
//
//    return AFE_OK;
}

/* =========================================================================
 * MCU_Temp_sense
 * Internal STM32H7 temperature sensor. Calibrated via factory values.
 * ========================================================================= */
AFE_Error_t MCU_Temp_sense(Supply *supply)
{
    mov_avg_mcu_temp.value        = adc_buf3[2];
    uint16_t u16_mcu_temp_avg     = (uint16_t)Moving_Average(&mov_avg_mcu_temp);

    uint16_t ts_cal1 = *TS_CAL1;
    uint16_t ts_cal2 = *TS_CAL2;

    if (ts_cal2 != ts_cal1) {
        supply->mcu_temp = (TS_CAL2_TEMP - TS_CAL1_TEMP) / (float)(ts_cal2 - ts_cal1) * (u16_mcu_temp_avg / 16.0f - (float)ts_cal1) + TS_CAL1_TEMP;
    } else {
        supply->mcu_temp = 0.0f;
    }

    if (supply->mcu_temp > MCU_MAX_TEMP) return AFE_ERR_MCU_OVERTEMP;

    return AFE_OK;
}

