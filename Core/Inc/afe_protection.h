#ifndef INC_AFE_PROTECTION_H_
#define INC_AFE_PROTECTION_H_

#include <stdint.h>
#include <math.h>

/* =========================================================================
 * Debounce counts — at 10kHz each count = 100µs
 * OCD is instant (no debounce — real overcurrent must trip immediately)
 * OVP/UVP use 10 counts = 1ms of sustained condition before tripping
 * ========================================================================= */
#define OVP_DEBOUNCE_COUNTS     20
#define UVP_DEBOUNCE_COUNTS     20
#define GRID_DEBOUNCE_COUNTS    20

typedef enum {
    FAULT_NONE          = 0,
    FAULT_OVERCURRENT      ,
    FAULT_OVERVOLTAGE      ,
    FAULT_UNDERVOLTAGE     ,
	FAULT_GROUND_LEAKAGE   ,
	FAULT_GRID_OVERVOLTAGE ,
	FAULT_FATAL

} AFE_Fault_t;

typedef struct {
    float       ocd_threshold;
    float       ovp_threshold;
    float       uvp_threshold;
    float       grid_threshold;

    float       igbt_temp_derate_thres;
    float       igbt_temp_max_thres;

    float Io;          // Instantaneous Zero-Sequence Current
    float Io_filtered; // Filtered (clean) Zero-Sequence Current

    AFE_Fault_t fault_code;
    uint8_t     fault_triggered;
    uint16_t    ovp_count;
    uint16_t    uvp_count;
    uint16_t    grid_count;

} Protections_Struct;

extern Protections_Struct prot;

void Protections_Init(Protections_Struct *prot, float ocd_thres, float ovp_thres, float uvp_thres, float grid_thres);
void Grid_Protections_Update(Protections_Struct *prot, float Va, float Vb, float Vc);
void Current_Protections_Update(Protections_Struct *prot, float Ia, float Ib, float Ic);
void DC_Protections_Update(Protections_Struct *prot, float Vdc, uint8_t afe_ready);
void Protections_Reset(Protections_Struct *prot);


#endif /* INC_AFE_PROTECTION_H_ */
