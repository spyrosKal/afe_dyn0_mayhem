/*
 * afe_protections.c
 *
 *  Created on: 9 Mar 2026
 *      Author: spyro
 */

#include "afe_protection.h"

Protections_Struct prot = {0};

void Protections_Init(Protections_Struct *prot, float ocd_thres, float ovp_thres, float uvp_thres, float grid_thres)
{
    prot->ocd_threshold  = ocd_thres;
    prot->ovp_threshold  = ovp_thres;
    prot->uvp_threshold  = uvp_thres;
    prot->grid_threshold = grid_thres;

    prot->igbt_temp_derate_thres = 0.0f;
    prot->igbt_temp_max_thres    = 0.0f;

    prot->fault_code      = FAULT_NONE;
    prot->fault_triggered = 0;
    prot->ovp_count       = 0;
    prot->uvp_count       = 0;
    prot->grid_count      = 0;
}

void Grid_Protections_Update(Protections_Struct *prot, float Va, float Vb, float Vc)
{
    /* Once faulted stay faulted — only Protections_Reset() clears this */
    if (prot->fault_triggered) return;

    if (fabsf(Va) > prot->grid_threshold ||
        fabsf(Vb) > prot->grid_threshold ||
        fabsf(Vc) > prot->grid_threshold)
    {
        prot->grid_count++;

		if (prot->grid_count >= GRID_DEBOUNCE_COUNTS)
		{
			prot->fault_code      = FAULT_GRID_OVERVOLTAGE;
			prot->fault_triggered = 1;
		}
	}
	else
	{
		prot->grid_count = 0;
	}
}

void Current_Protections_Update(Protections_Struct *prot, float Ia, float Ib, float Ic)
{
    if (prot->fault_triggered) return;

    if (fabsf(Ia) > prot->ocd_threshold ||
        fabsf(Ib) > prot->ocd_threshold ||
        fabsf(Ic) > prot->ocd_threshold)
    {
        prot->fault_code      = FAULT_OVERCURRENT;
        prot->fault_triggered = 1;
        return;
    }

    /* 2. Ground Leakage */
    if (fabsf(prot->Io_filtered) > 3.0f)
    {
        prot->fault_code      = FAULT_GROUND_LEAKAGE;
        prot->fault_triggered = 1;
        return;
    }
}

void DC_Protections_Update(Protections_Struct *prot, float Vdc, uint8_t afe_ready)
{
    if (prot->fault_triggered) return;

    if (Vdc > prot->ovp_threshold)
    {
        prot->ovp_count++;
        if (prot->ovp_count >= OVP_DEBOUNCE_COUNTS)
        {
            prot->fault_code      = FAULT_OVERVOLTAGE;
            prot->fault_triggered = 1;
            return;
        }
    }
    else
    {
        prot->ovp_count = 0;
    }

    /* 2. DC Undervoltage — debounced, only when AFE is running */
    if (afe_ready && Vdc < prot->uvp_threshold)
    {
        prot->uvp_count++;
        if (prot->uvp_count >= UVP_DEBOUNCE_COUNTS)
        {
            prot->fault_code      = FAULT_UNDERVOLTAGE;
            prot->fault_triggered = 1;
            return;
        }
    }
    else
    {
        prot->uvp_count = 0;
    }
}

void Protections_Reset(Protections_Struct *prot)
{
    prot->fault_triggered = 0;
    prot->fault_code      = FAULT_NONE;
    prot->ovp_count       = 0;
    prot->uvp_count       = 0;
    prot->grid_count  = 0;
}

