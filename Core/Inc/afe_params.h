#ifndef INC_AFE_PARAMS_H_
#define INC_AFE_PARAMS_H_

#include <math.h>
#include <stdint.h>

#define CLARKEF(s1, s2, s3, sa, sb)                         \
    do {                                                    \
        *(sa) = (2.0f * (s1) - (s2) - (s3)) / 3.0f;         \
        *(sb) = ((s2) - (s3)) / M_SQRT3;                    \
    } while (0)

#define INVERSE_CLARKEF(s1, s2, s3, sa, sb)                 \
    do {                                                    \
        *(s1) = (sa);                                       \
        *(s2) = (-(sa) + M_SQRT3 * (sb)) / 2.0f;            \
        *(s3) = (-(sa) - M_SQRT3 * (sb)) / 2.0f;            \
    } while (0)

#define PARKF(phi, sa, sb, sd, sq)                          \
    do {                                                    \
        float _sinphi = sinf(phi);                          \
        float _cosphi = cosf(phi);                          \
        *(sd) = ((sa) * _cosphi + (sb) * _sinphi);          \
        *(sq) = ((sb) * _cosphi - (sa) * _sinphi);          \
    } while (0)

#define INVERSE_PARKF(phi, sa, sb, sd, sq)                  \
    do {                                                    \
        float _sinphi = sinf(phi);                          \
        float _cosphi = cosf(phi);                          \
        *(sa) = ((sd) * _cosphi - (sq) * _sinphi);          \
        *(sb) = ((sq) * _cosphi + (sd) * _sinphi);          \
    } while (0)

#define VECTOR_SAT(Vd, Vq, Vmax)                            \
    do {                                                    \
        float _mag = (Vd) * (Vd) + (Vq) * (Vq);             \
        float _max = (Vmax) * (Vmax);                       \
        if (_mag > _max) {                                  \
            float _scale = (Vmax) / sqrtf(_mag);            \
            (Vd) *= _scale;                                 \
            (Vq) *= _scale;                                 \
        }                                                   \
    } while (0)

#define SATURATE(x, min, max)   ((x) > (max) ? (max) : ((x) < (min) ? (min) : (x)))

#define ENABLE_GD() 		LL_GPIO_SetOutputPin(MCU_ENABLE_GPIO_Port, MCU_ENABLE_Pin);
#define DISABLE_GD() 		LL_GPIO_ResetOutputPin(MCU_ENABLE_GPIO_Port, MCU_ENABLE_Pin);
#define LATCHRESET_HIGH()	LL_GPIO_SetOutputPin(Latch_Reset_GPIO_Port, Latch_Reset_Pin);
#define LATCHRESET_LOW()	LL_GPIO_ResetOutputPin(Latch_Reset_GPIO_Port, Latch_Reset_Pin);
#define WCTDG_SET0_LOW()	LL_GPIO_ResetOutputPin(WTCHDG_SET0_GPIO_Port, WTCHDG_SET0_Pin);

#define AFE_VDC_REF   400.0f

typedef enum {

    AFE_OK                 = 0,
    AFE_ERR_OCD               ,
    AFE_ERR_OVERVOLTAGE       ,
    AFE_ERR_UNDERVOLTAGE      ,
	AFE_ERR_GRID_VOLTAGE      ,
    AFE_ERR_IGBT_OVERTEMP     ,
    AFE_ERR_MCU_OVERTEMP      ,
	AFE_ERR_NO_LV_SUPPLY      ,
    AFE_ERR_VREF              ,
    AFE_ERR_SUPPLY_3V3        ,
    AFE_ERR_SUPPLY_5V0        ,
    AFE_ERR_SUPPLY_5V6        ,
    AFE_ERR_SUPPLY_12V0       ,
    AFE_ERR_ADC               ,
    AFE_ERR_PWM               ,
    AFE_ERR_PRECHARGE_TIMEOUT ,
	AFE_ERR_SPI               ,
	AFE_ERR_PLL_LOCK_FAIL     ,
	AFE_ERR_RAMP_FAIL         ,
	AFE_ERR_PLL_LOST          ,

	AFE_ERR_DISABLE_IMPLAUSIBILITY,
	AFE_ERR_ENABLE_IMPLAUSIBILITY,

	ADC_INIT_ERROR,
	TIMER_INIT_ERROR

} AFE_Error_t;

#endif /* INC_AFE_PARAMS_H_ */
