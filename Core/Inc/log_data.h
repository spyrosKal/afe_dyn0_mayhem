/*
 * log_data.h — logging table for GUI streaming, adapted to the AFE project.
 * Only references data that actually exists in the afe_* modules.
 */

#ifndef INC_LOG_DATA_H_
#define INC_LOG_DATA_H_

#include <stdint.h>
#include "afe_system.h"
#include "tim.h"            /* TIME_MS() and TIME_US() */

/* Number of 16-bit channels streamed per log sample */
#define MAX_LOG_CHANNELS   14

/* Max entries the LOG_TABLE may hold (scales array size in settings) */
#define LOG_TABLE_MAX      100

/* ------------------------------------------------------------------
 * Settings exchanged with the GUI.
 * Layout MUST match ALL_FIELDS (FIELDS + LOG_FIELDS) in
 * inverter_gui_qt.py — same order, same types, packed.
 * ------------------------------------------------------------------ */
typedef struct __attribute__((packed))
{
    /* --- FIELDS (AFE parameters) --- */
    uint16_t Fs_trq;                 /* log loop rate [kHz] — used by GUI for CSV time axis */
    float    ocd_thres;              /* A   */
    float    ovp_thres;              /* V   */
    float    uvp_thres;              /* V   */
    float    grid_ovp_thres;         /* V   */
    float    igbt_temp_derate_thres; /* °C  */
    float    igbt_temp_max_thres;    /* °C  */
    float    mcu_max_temp;           /* °C  */
    float    vdc_ref;                /* V   */
    float    pll_kp, pll_ki;
    float    cc_kp,  cc_ki;
    float    vc_kp,  vc_ki;

    /* --- LOG_FIELDS --- */
    uint32_t data_logger_ts_div;
    uint8_t  log_channels;                  /* active channels (<= MAX_LOG_CHANNELS) */
    float    log_scales[LOG_TABLE_MAX];     /* scale per LOG_TABLE entry (0 = keep)  */
    uint8_t  log_slot[MAX_LOG_CHANNELS];    /* LOG_TABLE index per channel           */
    uint32_t params_init_key;
} settings_t;

typedef struct
{
    uint8_t save_to_flash;   /* set by GUI command — consume it where you like */
    uint8_t reset_flash;
} sett_control_t;

extern settings_t     settings;
extern settings_t     temp_settings;
extern sett_control_t sett_control;

extern uint16_t msgcnt;
extern uint16_t msgtoggle;

void logger_init_table(void);
void set_slot(uint8_t slot, uint8_t table_idx);
void get_log_buf(uint16_t *out);

#endif /* INC_LOG_DATA_H_ */
