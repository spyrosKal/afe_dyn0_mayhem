/*
 * afe_limiters.c
 *
 *  Created on: 9 Mar 2026
 *      Author: spyro
 */

#include "afe_limiters.h"

AFE_Limiters_t      lim      = {0};
Temp_Limiter_Struct temp_lim = {0};

void Temp_Limiter_Init(AFE_Limiters_t *lim, Temp_Limiter_Struct *temp_lim, float derate_thres, float max_thres)
{
    temp_lim->derate_threshold = derate_thres;
    temp_lim->max_threshold    = max_thres;
    temp_lim->distance         = max_thres - derate_thres;
    lim->igbt_temp_lim_Imax    = 0.0f;
    lim->Imax                  = 0.0f;
}

float Temp_Limiter(Temp_Limiter_Struct *temp_lim, float temperature, float Imax_rated)
{
    temp_lim->temp = temperature;

    if (temp_lim->temp >= temp_lim->max_threshold)
        return 0.0f;

    if (temp_lim->temp > temp_lim->derate_threshold) {
        temp_lim->diff          = temp_lim->temp - temp_lim->derate_threshold;
        temp_lim->temp_lim_Imax = Imax_rated * powf((temp_lim->distance - temp_lim->diff) / temp_lim->distance, 2.0f);

        return temp_lim->temp_lim_Imax;
    }

    return Imax_rated;
}

float Protection_Limiters(AFE_Limiters_t *lim, Temp_Limiter_Struct *temp_lim, float igbt_temp, float Imax_rated)
{
    float Imax_new = Temp_Limiter(temp_lim, igbt_temp, Imax_rated);
    lim->igbt_temp_lim_Imax = Imax_new;

    /* Drop immediately on derating, recover slowly to avoid step in Id_ref */
    if (Imax_new < lim->Imax) {
        lim->Imax = Imax_new;
    } else {
        lim->Imax += IMAX_RECOVERY_RATE * SLOW_TS;
        if (lim->Imax > Imax_new) lim->Imax = Imax_new;
    }

    if (lim->Imax < 0.0f) lim->Imax = 0.0f;

    return lim->Imax;
}

