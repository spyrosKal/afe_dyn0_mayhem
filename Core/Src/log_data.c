/*
 * log_data.c — logging table for GUI streaming, adapted to the AFE project.
 * The encoder converts any source variable to a uint16_t wire word.
 */
#include "log_data.h"
#include "flash_address.h"

/* ---------------------- TYPES ---------------------- */
typedef enum {
    SRC_F32,
    SRC_F64,
    SRC_U32,
    SRC_S16,
    SRC_U16,
    SRC_S8,
    SRC_U8,
    SRC_TIME_MS,
    SRC_TIME_US
} src_t;

typedef struct {
    src_t       kind;
    const void *ptr;
    double      scale;
    uint8_t     rshift;
} log_entry_t;

/* ---------------------- HELPERS ---------------------- */
static uint16_t clamp_u16(int32_t x){
    return (x < 0) ? 0 : (x > 65535 ? 65535 : (uint16_t)x);
}

static uint16_t encode(const log_entry_t *e)
{
    switch (e->kind)
    {
    case SRC_F32: {
        float v = *(const float*)e->ptr;
        int32_t q = (int32_t)(v * e->scale);
        return (uint16_t)(e->rshift ? (q >> e->rshift) : q);
    }
    case SRC_F64: {
        double v = *(const double*)e->ptr;
        int64_t q = (int64_t)(v * e->scale);
        return (uint16_t)(e->rshift ? (q >> e->rshift) : q);
    }
    case SRC_U32:     return clamp_u16((int32_t)*(const uint32_t*)e->ptr);
    case SRC_S16:     return (uint16_t)*(const int16_t*)e->ptr;
    case SRC_U16:     return *(const uint16_t*)e->ptr;
    case SRC_S8:      return (uint16_t)*(const int8_t*)e->ptr;
    case SRC_U8:      return (uint16_t)*(const uint8_t*)e->ptr;
    case SRC_TIME_MS: return (uint16_t)(TIME_MS() & 0xFFFF);
    case SRC_TIME_US: return (uint16_t)(TIME_US() & 0xFFFF);
    default:          return 0;
    }
}

/* ---------------------- MACROS ---------------------- */
#define F32(p,sc,sh)  (log_entry_t){ SRC_F32, (const void*)(p), (sc), (sh)}
#define U32(p)        (log_entry_t){ SRC_U32, (const void*)(p), 0.0, 0}
#define S16(p)        (log_entry_t){ SRC_S16, (const void*)(p), 0.0, 0}
#define U16(p)        (log_entry_t){ SRC_U16, (const void*)(p), 0.0, 0}
#define U8(p)         (log_entry_t){ SRC_U8,  (const void*)(p), 0.0, 0}
#define TIME_16MS()   (log_entry_t){ SRC_TIME_MS, 0, 0.0, 0 }
#define TIME_16US()   (log_entry_t){ SRC_TIME_US, 0, 0.0, 0 }

/* ---------------------- GLOBALS ---------------------- */
uint16_t msgcnt;
uint16_t msgtoggle;

settings_t     settings;
settings_t     temp_settings;
sett_control_t sett_control;

/* ---------------------- LOG TABLE (AFE signals only) ----------------------
 * Index in this table = "table_idx" the GUI uses in set_slot().
 * F32 entries: raw = value * scale, then >> rshift (default scale 256 => Q8).
 */
static log_entry_t LOG_TABLE[] = {
    /* GUI decode: value = (int16 << 8) / scale  =>  multiplier = scale/256   */
    /* volts x50 => 12800 | amps/temps x100 => 25600 | rails x1000 => 256000  */
    /* --- time / stream integrity --- */
    /*  0 */ TIME_16US(),
    /*  1 */ TIME_16MS(),
    /*  2 */ U16(&msgcnt),
    /*  3 */ U16(&msgtoggle),
    /* --- grid voltages (PLL inputs) --- */
    /*  4 */ F32(&sense.Va,     12800,   8),
    /*  5 */ F32(&sense.Vb,     12800,   8),
    /*  6 */ F32(&sense.Vc,     12800,   8),
    /* --- PLL --- */
    /*  7 */ F32(&pll.theta,    1280000, 8),   /* x5000 */
    /*  8 */ F32(&pll.w,        12800,   8),   /* x50   */
    /*  9 */ F32(&pll.Vg_d,     12800,   8),
    /* 10 */ F32(&pll.Vg_q,     12800,   8),
    /* 11 */ F32(&pll.Vg_mag,   12800,   8),
    /* 12 */ U8 (&pll.locked),
    /* --- DC link --- */
    /* 13 */ F32(&sense.Vdc_actual, 12800, 8),
    /* 14 */ F32(&startup.Vdc_ref,  12800, 8),
    /* --- dq currents: reference vs actual --- */
    /* 15 */ F32(&startup.Id_ref,   25600, 8),   /* what cc_update gets */
    /* 16 */ F32(&startup.Iq_ref,   25600, 8),
    /* 17 */ F32(&Id_meas,          25600, 8),
    /* 18 */ F32(&Iq_meas,          25600, 8),
    /* --- current controller outputs --- */
    /* 19 */ F32(&cc.Vd_out,    12800,   8),
    /* 20 */ F32(&cc.Vq_out,    12800,   8),
    /* --- phase currents --- */
    /* 21 */ F32(&sense.Ia,     25600,   8),   /* x100 */
    /* 22 */ F32(&sense.Ib,     25600,   8),
    /* 23 */ F32(&sense.Ic,     25600,   8),
    /* 24 */ F32(&prot.Io,          25600, 8),
    /* 25 */ F32(&prot.Io_filtered, 25600, 8),
    /* --- PWM --- */
    /* 26 */ F32(&pwm.Va,       12800,   8),
    /* 27 */ F32(&pwm.Vb,       12800,   8),
    /* 28 */ F32(&pwm.Vc,       12800,   8),
    /* 29 */ U32(&pwm.ccr1),
    /* 30 */ U32(&pwm.ccr2),
    /* 31 */ U32(&pwm.ccr3),
    /* --- startup / state / faults --- */
    /* 32 */ U8 (&startup.state),
    /* 33 */ U8 (&startup.ready),
    /* 34 */ U8 (&startup.gd_enable),
    /* 35 */ U8 (&afe_enable_cmd),
    /* 36 */ U8 (&prot.fault_code),
    /* 37 */ U8 (&prot.fault_triggered),
    /* 38 */ U8 (&err_handler.last_error),
    /* 39 */ U8 (&err_handler.severity),
    /* --- thermals / limits / rails --- */
    /* 40 */ F32(&igbt_temp.temp,    25600,  8),
    /* 41 */ F32(&supply.mcu_temp,   25600,  8),
    /* 42 */ F32(&lim.Imax,          25600,  8),
    /* 43 */ F32(&supply.supply_3V3, 256000, 8),  /* x1000 */
    /* 44 */ F32(&supply.supply_5V0, 256000, 8),
    /* 45 */ F32(&supply.supply_12V0,256000, 8),
    /* --- raw SPI words from the G4 sense board (diagnostic) --- */
    /* 46 */ U16(&spi_snap.u16_buf[0]),   /* Va raw code (2047 = 0 V) */
    /* 47 */ U16(&spi_snap.u16_buf[1]),   /* Vb raw code */
    /* 48 */ U16(&spi_snap.u16_buf[2]),   /* Vc raw code */
    /* 49 */ U16(&spi_snap.u16_buf[3]),   /* vref word   */
};

#define LOG_TABLE_COUNT (sizeof(LOG_TABLE)/sizeof(LOG_TABLE[0]))

/* ---------------------- SLOTS ---------------------- */
static uint8_t slot_map[MAX_LOG_CHANNELS];   /* each entry = index into LOG_TABLE */

void set_slot(uint8_t slot, uint8_t table_idx){
    if (slot < settings.log_channels && table_idx < LOG_TABLE_COUNT)
        slot_map[slot] = table_idx;
}

void get_log_buf(uint16_t *out)
{
    for (uint8_t i = 0; i < settings.log_channels; ++i)
        out[i] = encode(&LOG_TABLE[slot_map[i]]);
}

void logger_init_table(void)
{
    /* Safety net: if nothing loaded settings yet, take defaults.
     * (set_default_settings uses compile-time constants only, so this
     * is safe regardless of where logger_init_table is called.)       */
    if (settings.params_init_key != PARAMS_ARE_INITIALIZED_VALUE)
        set_default_settings(&settings);

    if (settings.log_channels == 0 || settings.log_channels > MAX_LOG_CHANNELS) {
        settings.log_channels = MAX_LOG_CHANNELS;
        for (int i = 0; i < MAX_LOG_CHANNELS; i++)
            settings.log_slot[i] = (uint8_t)i;
    }

    for (int i = 0; i < settings.log_channels; i++)
        set_slot((uint8_t)i, settings.log_slot[i]);

    /* Apply GUI scales, keep table default when scale is 0 */
    for (uint32_t i = 0; i < LOG_TABLE_COUNT && i < LOG_TABLE_MAX; i++)
        if (LOG_TABLE[i].kind == SRC_F32 && settings.log_scales[i] != 0.0f)
            LOG_TABLE[i].scale = settings.log_scales[i];

    /* Report the EFFECTIVE scales back, so the GUI decodes correctly.
     * (GUI decode = (int16 << 8) / log_scales[i]; a 0 there would make
     * the GUI fall back to 1.0 and show values 256x too big.)          */
    for (uint32_t i = 0; i < LOG_TABLE_COUNT && i < LOG_TABLE_MAX; i++)
        settings.log_scales[i] =
            (LOG_TABLE[i].kind == SRC_F32) ? (float)LOG_TABLE[i].scale : 0.0f;
}
