/*
 * afe_system.c
 *
 *  Created on: 9 Mar 2026
 *      Author: spyro
 */

#include "afe_system.h"

extern SPI_HandleTypeDef hspi1;

HAL_StatusTypeDef spi_st;
uint32_t spi_busy_cnt;   /* consecutive HAL_BUSY re-arms (transients tolerated) */

Spi_rx_union spi_buf;
Spi_rx_union spi_snap;   /* stable copy of last completed SPI frame */

HW_Status_Types hw_status = {0};

/* -------------------------------------------------------------------
 * Grid-voltage slew-rate limiter.
 * A 50 Hz / ~190 Vpk sine at 20 kHz moves at most ~3 V per sample.
 * Each new sample may differ from the previous output by at most
 * VSLEW_MAX; anything faster (SPI corruption, any burst length) is
 * clamped to a ramp. Real signal is never limited; a genuine step is
 * followed at VSLEW_MAX per sample (~200 kV/s), reached within ~1 ms.
 * vspike_cnt[] counts clamped samples per phase (link-quality meter).
 * ------------------------------------------------------------------- */
#define VSLEW_MAX 10.0f
uint32_t vspike_cnt[3];

static inline float despike(float x, float *prev, uint8_t *unused, uint32_t *cnt)
{
    (void)unused;
    float d = x - *prev;
    if      (d >  VSLEW_MAX) { (*cnt)++; x = *prev + VSLEW_MAX; }
    else if (d < -VSLEW_MAX) { (*cnt)++; x = *prev - VSLEW_MAX; }
    *prev = x;
    return x;
}
uint32_t vreff_reject_cnt;   /* corrupted vref words rejected */

extern uint32_t adc_buf1[];
extern uint16_t adc_buf2[];
extern uint16_t adc_buf3[];

float voltage[3];

float vreff = 3350.f;

uint16_t size;

uint8_t afe_enable_cmd = 0;

/* measured dq currents (exposed for GUI logging/monitoring) */
float Id_meas = 0.0f;
float Iq_meas = 0.0f;

uint32_t cnt1, cnt3, cnt4;
uint32_t time1, tick1, time3, tick3, time4, tick4;

extern volatile uint8_t while1_executed_flag;

void Hardware_Read_Status(void)
{
    hw_status.ocd_a_fault               = !LL_GPIO_IsInputPinSet(OCD_A_GPIO_Port, OCD_A_Pin);
    hw_status.ocd_b_fault               = !LL_GPIO_IsInputPinSet(OCD_B_GPIO_Port, OCD_B_Pin);
    hw_status.ocd_c_fault               = !LL_GPIO_IsInputPinSet(OCD_C_GPIO_Port, OCD_C_Pin);
    hw_status.inv_ok_fault              = !LL_GPIO_IsInputPinSet(INV_OK_GPIO_Port, INV_OK_Pin);
    hw_status.ovl_dc_fault              = !LL_GPIO_IsInputPinSet(OVL_DC_Link_GPIO_Port, OVL_DC_Link_Pin);
    hw_status.mcu_enable_readback_status = LL_GPIO_IsInputPinSet(MCU_ENABLE_Readback_GPIO_Port, MCU_ENABLE_Readback_Pin);
    hw_status.q_inv_ok_fault            = !LL_GPIO_IsInputPinSet(Q_INV_OK_GPIO_Port, Q_INV_OK_Pin);
    hw_status.gd_flt_fault              = !LL_GPIO_IsInputPinSet(GD_FLT_GPIO_Port, GD_FLT_Pin);
    hw_status.gd_rdy_fault              = !LL_GPIO_IsInputPinSet(GD_RDY_GPIO_Port, GD_RDY_Pin);
}

AFE_Error_t MCU_Implausibility_Check(void)
{
    uint8_t hardware_is_enabled = LL_GPIO_IsInputPinSet(MCU_ENABLE_Readback_GPIO_Port, MCU_ENABLE_Readback_Pin);

    if (startup.gd_enable == 0 && hardware_is_enabled) {
        return AFE_ERR_DISABLE_IMPLAUSIBILITY;
    }
    if (startup.gd_enable == 1 && !hardware_is_enabled) {
        return AFE_ERR_ENABLE_IMPLAUSIBILITY;
    }

    return AFE_OK;
}

void AFE_System_Init(void)
{
    Protections_Init(&prot, 100.0f, 500.0f, 340.0f, 225.0f);

    prot.igbt_temp_derate_thres = 75.0f;
    prot.igbt_temp_max_thres    = 90.0f;
    Temp_Limiter_Init(&lim, &temp_lim, prot.igbt_temp_derate_thres, prot.igbt_temp_max_thres);

    pll_init(PLL_KP, PLL_KI, PLL_PRESENCE_THRES);

    cc_init(CC_KP, CC_KI, CC_TS, CC_L, CC_V_MAX);

    vc_init(VC_KP, VC_KI, VC_TS, VC_ID_MAX);

    startup_reset();

    Sensors_Init(&sense);

    Temp_Init(&supply, &igbt_temp);

    DISABLE_GD();

    /* Sets watchdog external IC to its faster response */
    WCTDG_SET0_LOW();
}

/* =========================================================================
 * AFE_Fast_Loop — 20 kHz  (called from TIM1 ISR)
 * ========================================================================= */

void AFE_Fast_Loop(void)

{
	tick3 = DWT->CYCCNT;
	tick1 = DWT->CYCCNT;

	/* Snapshot the completed frame BEFORE re-arming reception.
	 * (Previously the buffer was read AFTER re-arm, so the SPI ISR could
	 * overwrite bytes mid-read — word 0 (Va) was the most exposed.)      */
	spi_snap = spi_buf;

	size = sizeof(spi_buf.u8_buf);
	spi_st = HAL_SPI_Receive_IT(&hspi1, spi_buf.u8_buf, size);

	if (spi_st == HAL_OK)
	{
		spi_busy_cnt = 0;
		/* vref word sanity guard: a corrupted word here mis-scales ALL
		 * voltage readings (ADCVAL_TO_VOLT divides by vreff). Accept only
		 * plausible mV values; otherwise keep the last good one and count
		 * the reject (watch vreff_reject_cnt in Live Expressions).       */
		uint16_t vref_raw = spi_snap.u16_buf[3];
		if (vref_raw >= 1000u && vref_raw <= 5000u) {
			vreff = (float)vref_raw;
		} else {
			vreff_reject_cnt++;
			if (vreff < 1000.0f || vreff > 5000.0f)
				vreff = 3300.0f;   /* nothing good yet — nominal fallback */
		}
		voltage[0] = ADCVAL_TO_ADCVOLT(spi_snap.u16_buf[0]);
		voltage[1] = ADCVAL_TO_ADCVOLT(spi_snap.u16_buf[1]);
		voltage[2] = ADCVAL_TO_ADCVOLT(spi_snap.u16_buf[2]);

		sense.Va   = ADCVAL_TO_VOLT(spi_snap.u16_buf[0])* (200.f / 10.f);
		sense.Vb   = ADCVAL_TO_VOLT(spi_snap.u16_buf[1])* (200.f / 10.f);
		sense.Vc   = ADCVAL_TO_VOLT(spi_snap.u16_buf[2])* (200.f / 10.f);

		/* reject single-sample corruption spikes before the PLL sees them */
		{
			static float   vprev[3];
			static uint8_t vpend[3];
			sense.Va = despike(sense.Va, &vprev[0], &vpend[0], &vspike_cnt[0]);
			sense.Vb = despike(sense.Vb, &vprev[1], &vpend[1], &vspike_cnt[1]);
			sense.Vc = despike(sense.Vc, &vprev[2], &vpend[2], &vspike_cnt[2]);
		}
	}
	else if (spi_st == HAL_BUSY && spi_busy_cnt < 20)
	{
		/* Previous transfer still in flight (G4 free-runs; USB/other IRQs
		 * can shift timing). Keep last good sense values this cycle.
		 * Only a SUSTAINED busy condition (20 cycles = 1 ms) is a fault. */
		spi_busy_cnt++;
	}
	else
	{
		AFE_Error_Handler(AFE_ERR_SPI);
		return;
	}

	time1 = DWT->CYCCNT -tick1;

	sense.Ia = ADCVAL_TO_AMP(adc_buf1[0], supply.vref);
	sense.Ib = ADCVAL_TO_AMP(adc_buf1[1], supply.vref);
	sense.Ic = ADCVAL_TO_AMP(adc_buf1[2], supply.vref);

	prot.Io = (sense.Ia + sense.Ib + sense.Ic) / 3.0f;
	prot.Io_filtered += (prot.Io - prot.Io_filtered) * IO_FILTER_COEFF;

	if (startup.state != STARTUP_OFF)
	{
		Current_Protections_Update(&prot, sense.Ia, sense.Ib, sense.Ic);
		DC_Protections_Update(&prot, sense.Vdc_actual, startup.ready);
	}

    if (prot.fault_triggered)
    {
        AFE_Error_Handler(prot.fault_code == FAULT_OVERCURRENT  ? AFE_ERR_OCD         :
                          prot.fault_code == FAULT_OVERVOLTAGE  ? AFE_ERR_OVERVOLTAGE :
                                                                  AFE_ERR_UNDERVOLTAGE);
        return;
    }

    pll_update(sense.Va, sense.Vb, sense.Vc);

    float I_alpha, I_beta;
    CLARKEF(sense.Ia, sense.Ib, sense.Ic, &I_alpha, &I_beta);
    PARKF(pll.theta, I_alpha, I_beta, &Id_meas, &Iq_meas);

    cc_update(startup.Id_ref, startup.Iq_ref, Id_meas, Iq_meas, pll.Vg_d, pll.Vg_q, pll.w, sense.Vdc_actual, startup.gd_enable && pll.locked);

    if (startup.gd_enable)
    {
        pwm_update(cc.Vd_out, cc.Vq_out, pll.theta, sense.Vdc_actual);
    }

    time3 = DWT->CYCCNT -tick3;
}

/* =========================================================================
 * AFE_Slow_Loop — 2 kHz  (called from TIM2 ISR)
 * ========================================================================= */

void AFE_Slow_Loop(void)
{
	tick4 = DWT->CYCCNT;

    AFE_Error_t err;

    Vdc_sense(&supply, &sense, prot.ovp_threshold, prot.uvp_threshold);
//    if (err != AFE_OK) AFE_Error_Handler(err);

    err = Supply_sense(&supply);
    if (err != AFE_OK) AFE_Error_Handler(err);

    Hardware_Read_Status();
	err = MCU_Implausibility_Check();
	if (err != AFE_OK) AFE_Error_Handler(err);

//    err = IGBT_Temp_sense(&supply, &igbt_temp, prot.igbt_temp_max_thres);
//    if (err != AFE_OK) AFE_Error_Handler(err);
//
//    err = MCU_Temp_sense(&supply);
//    if (err != AFE_OK) AFE_Error_Handler(err);
//
//    AFE_MCU_Status_Check();

    float Imax = Protection_Limiters(&lim, &temp_lim, igbt_temp.temp, AFE_IMAX_RATED);

    /* afe_enable_cmd set via live expression in CubeIDE during testing */
    startup_update(afe_enable_cmd, sense.Vdc_actual);

    vc_update(startup.Vdc_ref, sense.Vdc_actual, startup.vc_enable, Imax);

    startup.Id_ref = vc.Id_ref;
    startup.Iq_ref = 0.0f;

    time4 = DWT->CYCCNT -tick4;
}

