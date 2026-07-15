/*
 * serial.c — USB CDC framing + batch log streaming, adapted to the AFE project.
 *
 * Protocol (unchanged from original GUI tool):
 *   [4B header 0x788D3478][1B cmd][2B len LE][payload][2B CRC16-CCITT]
 * CRC is computed over cmd+len+payload.
 */

#include <string.h>
#include "serial.h"
#include "main.h"

static const uint32_t HEADER_LE = 0x788D3478;

static uint16_t crc16_ccitt(const uint8_t *data, uint32_t len);

/* ==================================================================== */
/*  Monitor struct sent to the GUI (CMD_DIAG_STATUS)                    */
/*  AFE version — layout must match the GUI parser.                     */
/* ==================================================================== */
typedef struct __attribute__((packed))
{
    /* status bytes */
    uint8_t  last_error;        /* AFE_Error_t                  */
    uint8_t  severity;          /* AFE_ErrorSeverity_t          */
    uint8_t  latched_severity;
    uint8_t  fault_active;
    uint8_t  fault_code;        /* AFE_Fault_t (prot)           */
    uint8_t  fault_triggered;
    uint8_t  startup_state;     /* Startup_State_t              */
    uint8_t  startup_ready;
    uint8_t  gd_enable;
    uint8_t  relay_bypass;
    uint8_t  pll_locked;
    uint8_t  afe_enable;

    /* measurements */
    float    Vdc;
    float    Vdc_ref;
    float    Va, Vb, Vc;
    float    Ia, Ib, Ic;
    float    Vg_d, Vg_q, Vg_mag;
    float    pll_theta;
    float    pll_w;
    float    Id_ref;            /* d-current ref (what cc gets) */
    float    Iq_ref;
    float    Id;                /* measured dq currents         */
    float    Iq;
    float    Io, Io_filtered;

    /* limits / thermals / supplies */
    float    Imax;
    float    igbt_temp;
    float    mcu_temp;
    float    supply_3V3, supply_5V0, supply_12V0;
    float    vref;

    /* loop timing */
    float    cc_time, cc_ts, sp_time, sp_ts;

} monitor_struct_t;

/* ==================================================================== */
/*  State                                                               */
/* ==================================================================== */
loop_times_t  loop_times;
afe_gui_cmd_t gui_cmd;
uint32_t      gui_last_msg_ms;

static monitor_struct_t monitor_struct;

uint8_t usb_send_data_batch_flag;

/* two TX half-buffers, 32B aligned for cache maintenance */
__attribute__((aligned(32))) static uint8_t usbTxHalf0[PKT_BYTES];
__attribute__((aligned(32))) static uint8_t usbTxHalf1[PKT_BYTES];

static volatile uint32_t idx_usb = 0;   /* 16-bit samples [0 .. 2*HALF_SAMPLES) */
static volatile uint8_t  half0_ready = 0;
static volatile uint8_t  half1_ready = 0;
static volatile uint8_t  usb_tx_busy = 0;

static void   usb_send_data(uint8_t *buf, uint32_t len, uint8_t cmd);
static int8_t usb_get_settings(const uint8_t *payload, uint16_t payload_len);
static int8_t usb_get_control_comm(const uint8_t *payload, uint16_t payload_len);
static void   fill_monitor_struct(monitor_struct_t *m);
static void   usb_rx_frame_ready(uint8_t cmd, const uint8_t *payload, uint16_t len);

void CDC_TxCpltCallback(void) { usb_tx_busy = 0; }

/* ==================================================================== */
/*  RX: accumulate bytes, find/validate frames                          */
/* ==================================================================== */
static struct {
    uint8_t  buf[MAX_FRAME + 64];
    uint16_t len;
} rx_acc;

static void process_frames(void)
{
    const uint8_t hdr[4] = {
        (uint8_t)(HEADER_LE      ),
        (uint8_t)(HEADER_LE >>  8),
        (uint8_t)(HEADER_LE >> 16),
        (uint8_t)(HEADER_LE >> 24),
    };

    for (;;) {
        if (rx_acc.len < FRAME_HDR_SIZE) return;

        /* resync to header */
        uint16_t off = 0;
        while (off + 4 <= rx_acc.len && memcmp(rx_acc.buf + off, hdr, 4) != 0) off++;
        if (off) {
            if (off >= rx_acc.len) { rx_acc.len = 0; return; }
            memmove(rx_acc.buf, rx_acc.buf + off, rx_acc.len - off);
            rx_acc.len -= off;
            if (rx_acc.len < FRAME_HDR_SIZE) return;
        }

        uint8_t  cmd     = rx_acc.buf[4];
        uint16_t pay_len = (uint16_t)rx_acc.buf[5] | ((uint16_t)rx_acc.buf[6] << 8);
        if (pay_len > PAYLOAD_SIZE) {
            memmove(rx_acc.buf, rx_acc.buf + 4, rx_acc.len - 4);
            rx_acc.len -= 4;
            continue;
        }

        const uint32_t frame_len = FRAME_HDR_SIZE + pay_len + 2u;
        if (rx_acc.len < frame_len) return;  /* wait for more */

        uint16_t crc_rx   = (uint16_t)rx_acc.buf[FRAME_HDR_SIZE + pay_len]
                          | ((uint16_t)rx_acc.buf[FRAME_HDR_SIZE + pay_len + 1] << 8);
        uint16_t crc_calc = crc16_ccitt(&rx_acc.buf[4], 1 + 2 + pay_len);
        if (crc_rx != crc_calc) {
            memmove(rx_acc.buf, rx_acc.buf + 4, rx_acc.len - 4);
            rx_acc.len -= 4;
            continue;
        }

        usb_rx_frame_ready(cmd, &rx_acc.buf[FRAME_HDR_SIZE], pay_len);

        memmove(rx_acc.buf, rx_acc.buf + frame_len, rx_acc.len - frame_len);
        rx_acc.len -= frame_len;
    }
}

/* Called from usbd_cdc_if.c CDC_Receive_HS() — ISR context.
 * Only buffers the bytes; the actual frame processing (which can be
 * heavy: settings parse, logger reconfig) runs from the main loop via
 * usb_poll(). Doing it here starved the SPI/control interrupts and
 * could freeze the MCU.                                               */
static volatile uint8_t rx_pending;

void usb_rx_data_process(uint8_t* Buf, uint32_t Len)
{
    if (Len) {
        if (rx_acc.len + Len > sizeof(rx_acc.buf)) rx_acc.len = 0; /* overflow guard */
        else {
            memcpy(&rx_acc.buf[rx_acc.len], Buf, Len);
            rx_acc.len += (uint16_t)Len;
            rx_pending = 1;
        }
    }
}

/* Call from the main loop. */
void usb_poll(void)
{
    if (!rx_pending) return;
    rx_pending = 0;
    NVIC_DisableIRQ(OTG_HS_IRQn);      /* keep ISR from appending mid-parse */
    process_frames();
    NVIC_EnableIRQ(OTG_HS_IRQn);
}

/* ==================================================================== */
/*  Command dispatch                                                    */
/* ==================================================================== */
static void usb_rx_frame_ready(uint8_t cmd, const uint8_t *payload, uint16_t payload_len)
{
    switch (cmd)
    {
    case CMD_SEND_DATA:
        usb_send_data_batch_flag = 1;
        msgcnt = 0;
        break;
    case CMD_STOP_DATA:
        usb_send_data_batch_flag = 0;
        break;
    case CMD_RECEIVE_SETTINGS:               /* GUI asks for our settings   */
        usb_send_data((uint8_t*)&settings, SETTINGS_SIZE, CMD_SEND_SETTINGS);
        break;
    case CMD_SEND_SETTINGS:                  /* GUI pushes new settings     */
        usb_get_settings(payload, payload_len);
        break;
    case CMD_SAVE_TO_FLASH:
        sett_control.save_to_flash = 1;
        break;
    case CMD_RESET_DEFAULTS:
        sett_control.reset_flash = 1;
        break;
    case CMD_SEND_CONTROL:
        gui_last_msg_ms = TIME_MS();
        usb_get_control_comm(payload, payload_len);
        break;
    case CMD_REQUEST_DATA:
        if (!usb_tx_busy) usb_reply_monitor();
        break;
    default:
        break;
    }
}

void usb_reply_monitor(void)
{
    fill_monitor_struct(&monitor_struct);
    usb_send_data((uint8_t*)&monitor_struct, sizeof(monitor_struct), CMD_DIAG_STATUS);
}

/* ==================================================================== */
/*  TX: single-frame sender                                             */
/* ==================================================================== */
static uint8_t frame[FRAME_HDR_SIZE + PAYLOAD_SIZE + CRC_SIZE];

static void usb_send_data(uint8_t *buf, uint32_t len, uint8_t cmd)
{
    uint32_t pos = 0;

    memcpy(&frame[pos], &HEADER_LE, HEADER_SIZE);
    pos += HEADER_SIZE;

    frame[pos++] = cmd;
    frame[pos++] = (uint8_t)(len & 0xFF);
    frame[pos++] = (uint8_t)(len >> 8);

    memcpy(&frame[pos], buf, len);
    pos += len;

    uint16_t crc = crc16_ccitt(&frame[4], 1 + 2 + len);
    frame[pos++] = (uint8_t)(crc & 0xFF);
    frame[pos++] = (uint8_t)(crc >> 8);

    uint8_t st = CDC_Transmit_HS(frame, (uint16_t)pos);
    if (st == USBD_OK) LL_GPIO_TogglePin(CAN1_IND_GPIO_Port, CAN1_IND_Pin);
    else               LL_GPIO_SetOutputPin(CAN1_IND_GPIO_Port, CAN1_IND_Pin);
}

/* ==================================================================== */
/*  Slow monitor capture during batch logging (optional history)        */
/* ==================================================================== */
static uint32_t gather_info_tick;
static uint16_t temp_idx;
static uint8_t  temp_buf[PAYLOAD_SIZE];
static uint32_t wait_tick;

void capture_local_monitor(uint32_t time)
{
    uint32_t gather_info_time = TIME_MS() - gather_info_tick;

    if (usb_send_data_batch_flag && gather_info_time > time &&
        temp_idx < (sizeof(temp_buf) - (sizeof(monitor_struct_t) + sizeof(afe_gui_cmd_t) + 8)))
    {
        /* last GUI command, then a monitor snapshot */
        memcpy(&temp_buf[temp_idx], &gui_cmd, sizeof(gui_cmd));
        temp_idx += sizeof(gui_cmd);

        fill_monitor_struct(&monitor_struct);
        memcpy(&temp_buf[temp_idx], &monitor_struct, sizeof(monitor_struct_t));
        temp_idx += sizeof(monitor_struct_t);

        gather_info_tick = TIME_MS();
    }

    if (usb_send_data_batch_flag) wait_tick = TIME_MS();

    if (!usb_send_data_batch_flag && temp_idx && (TIME_MS() - wait_tick) > 500)
    {
        usb_send_data(temp_buf, temp_idx, CMD_TEMP_DATA);
        memset(temp_buf, 0, temp_idx);
        temp_idx = 0;
    }
}

/* ==================================================================== */
/*  GUI -> MCU control command                                          */
/* ==================================================================== */
static int8_t usb_get_control_comm(const uint8_t *payload, uint16_t payload_len)
{
    if (payload_len < sizeof(afe_gui_cmd_t)) return -1;

    memcpy(&gui_cmd, payload, sizeof(afe_gui_cmd_t));

    afe_enable_cmd = gui_cmd.inv_en;        /* "Enable AFE (GD)" checkbox   */

    if (gui_cmd.num_max_trq)                /* repurposed: clear-faults btn */
        AFE_Error_Clear();

    if (gui_cmd.velocity_req > 0)           /* repurposed: Vdc ref [V]      */
        settings.vdc_ref = (float)gui_cmd.velocity_req;
    /* NOTE: settings.vdc_ref is stored but the startup ramp still targets
     * AFE_VDC_REF — swap that in afe_startup.c when you want GUI control. */

    return 0;
}

static int8_t usb_get_settings(const uint8_t *payload, uint16_t payload_len)
{
    if (payload_len < SETTINGS_SIZE) return -1;

    memcpy(&temp_settings, payload, SETTINGS_SIZE);
    settings = temp_settings;      /* apply immediately */
    logger_init_table();

    return 0;
}

/* ==================================================================== */
/*  Batch log accumulation + double-buffered TX                         */
/* ==================================================================== */
static uint16_t log_buf[MAX_LOG_CHANNELS];

static inline void write_half_header(uint8_t *f) {
    *(uint32_t*)(f + 0)                      = HEADER_LE;
    *(uint8_t *)(f + HEADER_SIZE)            = CMD_LOG_PAYLOAD;
    *(uint16_t*)(f + HEADER_SIZE + CMD_SIZE) = HALF_BYTES;
}

static uint8_t msgcnt_toggle;

/* Call at your logging rate (e.g. from the fast/slow loop) */
void usb_accumulate_data(void)
{
    /* decimation: log every Nth call (data_logger_ts_div, 0/1 = every call) */
//    static uint32_t ts_cnt;
//    if (settings.data_logger_ts_div > 1) {
//        if (++ts_cnt < settings.data_logger_ts_div) return;
//        ts_cnt = 0;
//    }

    uint32_t ch = settings.log_channels;
    if (ch == 0 || ch > HALF_SAMPLES) return;

    uint8_t  *f    = (idx_usb < HALF_SAMPLES) ? usbTxHalf0 : usbTxHalf1;
    uint32_t  pos  = (idx_usb < HALF_SAMPLES) ? idx_usb    : (idx_usb - HALF_SAMPLES);
    uint16_t *tx16 = (uint16_t*)(f + FRAME_HDR_SIZE);

    if (pos == 0) write_half_header(f);

    get_log_buf(log_buf);

    uint32_t remaining = HALF_SAMPLES - pos;
    if (ch <= remaining) {
        memcpy(&tx16[pos], log_buf, ch * sizeof(uint16_t));
        idx_usb += ch;

        if      (idx_usb == HALF_SAMPLES)      { half0_ready = 1; }
        else if (idx_usb == 2u * HALF_SAMPLES) { half1_ready = 1; idx_usb = 0; }
    } else {
        uint32_t first  = remaining;
        uint32_t second = ch - first;

        memcpy(&tx16[pos], log_buf, first * sizeof(uint16_t));
        idx_usb += first;

        if      (idx_usb == HALF_SAMPLES)      { half0_ready = 1; }
        else if (idx_usb == 2u * HALF_SAMPLES) { half1_ready = 1; idx_usb = 0; }

        f    = (idx_usb < HALF_SAMPLES) ? usbTxHalf0 : usbTxHalf1;
        tx16 = (uint16_t*)(f + FRAME_HDR_SIZE);

        write_half_header(f);
        memcpy(&tx16[0], &log_buf[first], second * sizeof(uint16_t));
        idx_usb += second;

        if      (idx_usb == HALF_SAMPLES)      { half0_ready = 1; }
        else if (idx_usb == 2u * HALF_SAMPLES) { half1_ready = 1; idx_usb = 0; }
    }

    msgcnt_toggle = msgcnt_toggle ? 0 : 1;
    msgtoggle += msgcnt_toggle ? 1 : -1;
    msgcnt++;
}

/* Call from the main loop */
uint8_t usb_send_data_batch(void)
{
    static uint8_t reset_tx_buf;
    uint8_t st = USBD_OK;

    if (usb_send_data_batch_flag)
    {
        if (half0_ready && !usb_tx_busy) {
            half0_ready = 0;
            usb_tx_busy = 1;
            SCB_CleanDCache_by_Addr((uint32_t*)usbTxHalf0, PKT_BYTES);
            st = CDC_Transmit_HS(usbTxHalf0, PKT_BYTES);
            if (st != USBD_OK) usb_tx_busy = 0;
        }

        if (half1_ready && !usb_tx_busy) {
            half1_ready = 0;
            usb_tx_busy = 1;
            SCB_CleanDCache_by_Addr((uint32_t*)usbTxHalf1, PKT_BYTES);
            st = CDC_Transmit_HS(usbTxHalf1, PKT_BYTES);
            if (st != USBD_OK) usb_tx_busy = 0;
        }
        reset_tx_buf = 0;
    }
    else if (!reset_tx_buf)
    {
        memset(usbTxHalf0, 0, PKT_BYTES);
        memset(usbTxHalf1, 0, PKT_BYTES);
        idx_usb = 0;
        half0_ready = half1_ready = 0;
        reset_tx_buf = 1;
    }
    return st;
}

/* ==================================================================== */
/*  Monitor struct fill — AFE data only                                 */
/* ==================================================================== */
static void fill_monitor_struct(monitor_struct_t *m)
{
    m->last_error       = (uint8_t)err_handler.last_error;
    m->severity         = (uint8_t)err_handler.severity;
    m->latched_severity = (uint8_t)err_handler.latched_severity;
    m->fault_active     = err_handler.fault_active;

    m->fault_code       = (uint8_t)prot.fault_code;
    m->fault_triggered  = prot.fault_triggered;

    m->startup_state    = (uint8_t)startup.state;
    m->startup_ready    = startup.ready;
    m->gd_enable        = startup.gd_enable;
    m->relay_bypass     = startup.relay_bypass;
    m->pll_locked       = pll.locked;
    m->afe_enable       = afe_enable_cmd;

    m->Vdc      = sense.Vdc_actual;
    m->Vdc_ref  = startup.Vdc_ref;
    m->Va = sense.Va;  m->Vb = sense.Vb;  m->Vc = sense.Vc;
    m->Ia = sense.Ia;  m->Ib = sense.Ib;  m->Ic = sense.Ic;

    m->Vg_d   = pll.Vg_d;
    m->Vg_q   = pll.Vg_q;
    m->Vg_mag = pll.Vg_mag;
    m->pll_theta = pll.theta;
    m->pll_w     = pll.w;

    m->Id_ref       = startup.Id_ref;   /* = vc.Id_ref when RUNNING */
    m->Iq_ref       = startup.Iq_ref;
    m->Id           = Id_meas;
    m->Iq           = Iq_meas;
    m->Io           = prot.Io;
    m->Io_filtered  = prot.Io_filtered;

    m->Imax       = lim.Imax;
    m->igbt_temp  = igbt_temp.temp;
    m->mcu_temp   = supply.mcu_temp;
    m->supply_3V3 = supply.supply_3V3;
    m->supply_5V0 = supply.supply_5V0;
    m->supply_12V0= supply.supply_12V0;
    m->vref       = supply.vref;

    m->cc_time = loop_times.cc_time;
    m->cc_ts   = loop_times.cc_ts;
    m->sp_time = loop_times.sp_time;
    m->sp_ts   = loop_times.sp_ts;
}

/* ==================================================================== */
static uint16_t crc16_ccitt(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}
