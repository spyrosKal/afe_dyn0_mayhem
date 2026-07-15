/*
 * serial.h — USB CDC framing + batch log streaming, adapted to the AFE project.
 */

#ifndef SERIAL_H_
#define SERIAL_H_

#include <stdint.h>
#include "usbd_cdc_if.h"
#include "log_data.h"

/* ---------------- Protocol command bytes ----------------
 * Values match inverter_gui_qt.py — do not change one side only. */
#define CMD_SEND_DATA         0   /* GUI -> MCU: start batch logging          */
#define CMD_STOP_DATA         1   /* GUI -> MCU: stop batch logging           */
#define CMD_RECEIVE_SETTINGS  2   /* GUI -> MCU: request settings (reply = 3) */
#define CMD_SEND_SETTINGS     3   /* settings payload (both directions)       */
#define CMD_SAVE_TO_FLASH     4
#define CMD_RESET_DEFAULTS    5
#define CMD_SEND_CONTROL      6   /* GUI -> MCU: control command              */
#define CMD_DIAG_STATUS       7   /* MCU -> GUI: monitor struct reply         */
#define CMD_TEMP_DATA         8   /* MCU -> GUI: buffered monitor history     */
#define CMD_LOG_PAYLOAD       9   /* MCU -> GUI: batch log half-buffer (no CRC)*/
#define CMD_REQUEST_DATA      10  /* GUI -> MCU: request monitor struct       */

/* ---------------- Frame geometry ---------------- */
#define BATCH_SAMPLES   2000

#define HEADER_SIZE     4
#define CMD_SIZE        1
#define LEN_SIZE        2
#define FRAME_HDR_SIZE  (HEADER_SIZE + CMD_SIZE + LEN_SIZE)
#define SETTINGS_SIZE   sizeof(settings_t)
#define PAYLOAD_SIZE    16384
#define CRC_SIZE        2
#define MAX_FRAME       (FRAME_HDR_SIZE + PAYLOAD_SIZE + 2u)

#define HALF_SAMPLES    (MAX_LOG_CHANNELS * (BATCH_SAMPLES/2))
#define HALF_BYTES      (HALF_SAMPLES * sizeof(uint16_t))
#define PKT_BYTES       (FRAME_HDR_SIZE + HALF_BYTES)

/* Loop timing info reported to the GUI — fill from your loops if wanted */
typedef struct {
    float cc_time;   /* fast loop exec time  */
    float cc_ts;     /* fast loop period     */
    float sp_time;   /* slow loop exec time  */
    float sp_ts;     /* slow loop period     */
} loop_times_t;

extern loop_times_t loop_times;

extern uint8_t usb_send_data_batch_flag;

/* Latest control command received from the GUI (CMD_SEND_CONTROL).
 * Layout matches GUI _build_control_payload(): "<hhhhhhBB" (14 bytes).
 * Only inv_en (-> afe_enable_cmd) is consumed for now; the rest are
 * stored so they appear in the post-log TEMP_DATA history.           */
typedef struct __attribute__((packed)) {
    int16_t num_max_trq;
    int16_t num_min_trq;
    int16_t max_velocity;
    int16_t min_velocity;
    int16_t velocity_req;
    int16_t torque_req;
    uint8_t mode;
    uint8_t inv_en;        /* -> afe_enable_cmd */
} afe_gui_cmd_t;

extern afe_gui_cmd_t gui_cmd;
extern uint32_t      gui_last_msg_ms;   /* TIME_MS() of last control frame */

void    capture_local_monitor(uint32_t time);
void    usb_reply_monitor(void);
void    usb_rx_data_process(uint8_t* Buf, uint32_t Len);
void    usb_poll(void);   /* call from main loop — processes buffered USB frames */
uint8_t usb_send_data_batch(void);
void    usb_accumulate_data(void);
void    CDC_TxCpltCallback(void);

#endif /* SERIAL_H_ */
