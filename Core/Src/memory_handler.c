/*
 * memory_handler.c — settings persistence in flash, adapted to the AFE project.
 * Layout in flash: [settings_hdr_t][settings_t], programmed in 32-byte FLASHWORDs.
 */

#include "flash_address.h"
#include "afe_system.h"      /* startup, afe_enable_cmd, control defines */
#include "serial.h"

/* ==================================================================== */
/*  Utility                                                             */
/* ==================================================================== */
uint32_t GetSector(uint32_t Address)
{
    if (Address >= ADDR_FLASH_SECTOR_7) return FLASH_SECTOR_7;
    return (Address - ADDR_FLASH_SECTOR_0) / 0x20000UL;   /* 128 KB sectors */
}

static uint32_t crc32_calc(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFu;

    for (size_t i = 0; i < len; ++i) {
        crc ^= p[i];
        for (int b = 0; b < 8; ++b) {
            uint32_t mask = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

/* ==================================================================== */
/*  Image format                                                        */
/* ==================================================================== */
typedef struct __attribute__((packed))
{
    uint32_t magic;    /* 'SETS'                                  */
    uint16_t version;  /* bump when settings_t layout changes     */
    uint16_t reserved;
    uint32_t length;   /* sizeof(settings_t)                      */
    uint32_t crc32;    /* CRC32 over settings_t payload           */
} settings_hdr_t;

#define SETTINGS_MAGIC    (0x53455453UL)   /* 'S''E''T''S' */
#define SETTINGS_VERSION  (1)

typedef struct {
    settings_hdr_t hdr;
    settings_t     data;
} settings_image_t;

#define SETTINGS_SLOT_ADDR  (USER_CONFIG_ADDR)

/* ==================================================================== */
/*  Save                                                                */
/* ==================================================================== */
HAL_StatusTypeDef settings_save_to_flash(const settings_t *settings)
{
    if (!settings) return HAL_ERROR;

    settings_image_t img = {0};
    img.hdr.magic    = SETTINGS_MAGIC;
    img.hdr.version  = SETTINGS_VERSION;
    img.hdr.length   = (uint32_t)sizeof(settings_t);
    memcpy(&img.data, settings, sizeof(settings_t));
    img.hdr.crc32    = crc32_calc(&img.data, sizeof(settings_t));

    const size_t total = sizeof(settings_image_t);

    FLASH_EraseInitTypeDef erase = {0};
    uint32_t sector_err = 0;
    erase.TypeErase    = FLASH_TYPEERASE_SECTORS;
    erase.Banks        = USER_CONFIG_BANK;
    erase.Sector       = GetSector(SETTINGS_SLOT_ADDR);
    erase.NbSectors    = 1;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    HAL_StatusTypeDef st = HAL_FLASH_Unlock();
    if (st != HAL_OK) return st;

    /* keep ISRs from running (and stalling on flash) during erase/program */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    st = HAL_FLASHEx_Erase(&erase, &sector_err);
    if (st != HAL_OK) goto out_lock;

    /* program in 32-byte FLASHWORD chunks */
    uintptr_t dst = (uintptr_t)SETTINGS_SLOT_ADDR;
    const uint8_t *src = (const uint8_t *)&img;

    for (size_t off = 0; off < total; off += 32) {
        __attribute__((aligned(32))) uint32_t scratch[8];
        size_t remain = total - off;
        size_t chunk  = (remain >= 32) ? 32 : remain;

        memset(scratch, 0xFF, sizeof(scratch));
        memcpy(scratch, src + off, chunk);

        st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                               (uint32_t)(dst + off),
                               (uint64_t)(uintptr_t)scratch);
        if (st != HAL_OK) goto out_lock;
    }

    __DSB(); __ISB();

    /* invalidate D-cache over the written region so verification reads flash */
    {
        uintptr_t start         = (uintptr_t)SETTINGS_SLOT_ADDR;
        uintptr_t start_aligned = start & ~(uintptr_t)31;
        size_t    len_aligned   = (size_t)((total + (start - start_aligned) + 31) & ~((size_t)31));
        SCB_InvalidateDCache_by_Addr((uint32_t *)start_aligned, (int32_t)len_aligned);
        __DSB(); __ISB();
    }

    /* verify */
    if (memcmp((const void *)SETTINGS_SLOT_ADDR, &img, total) != 0)
        st = HAL_ERROR;

out_lock:
    if (!primask) __enable_irq();
    HAL_FLASH_Lock();
    return st;
}

/* ==================================================================== */
/*  Load                                                                */
/* ==================================================================== */
bool settings_load_from_flash(settings_t *out)
{
    if (!out) return false;

    /* arm the ECC-fault detector: reading a corrupted (half-erased)
     * sector raises an NMI which sets flash_ecc_fault and returns    */
    flash_ecc_fault = 0;
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_DBECCERR_BANK1 | FLASH_FLAG_SNECCERR_BANK1);

    const settings_image_t *img = (const settings_image_t *)SETTINGS_SLOT_ADDR;

    if (img->hdr.magic   != SETTINGS_MAGIC)      return false;
    if (flash_ecc_fault)                         return false;
    if (img->hdr.version < 1 || img->hdr.version > SETTINGS_VERSION) return false;
    if (img->hdr.length  != sizeof(settings_t))  return false;

    if (crc32_calc(&img->data, sizeof(settings_t)) != img->hdr.crc32) return false;

    memcpy(out, &img->data, sizeof(settings_t));
    if (flash_ecc_fault)                         return false;
    if (out->params_init_key != PARAMS_ARE_INITIALIZED_VALUE) return false;

    return true;
}

/* ==================================================================== */
/*  Defaults — compile-time constants only, safe to call at any point   */
/*  (values mirror AFE_System_Init)                                     */
/* ==================================================================== */
void set_default_settings(settings_t *s)
{
    memset(s, 0, sizeof(*s));

    s->Fs_trq                 = 20;        /* log rate [kHz] (fast loop) */

    s->ocd_thres              = 100.0f;    /* Protections_Init(...)      */
    s->ovp_thres              = 500.0f;
    s->uvp_thres              = 340.0f;
    s->grid_ovp_thres         = 225.0f;
    s->igbt_temp_derate_thres = 75.0f;
    s->igbt_temp_max_thres    = 90.0f;
    s->mcu_max_temp           = MCU_MAX_TEMP;
    s->vdc_ref                = AFE_VDC_REF;

    s->pll_kp = PLL_KP;  s->pll_ki = PLL_KI;
    s->cc_kp  = CC_KP;   s->cc_ki  = CC_KI;
    s->vc_kp  = VC_KP;   s->vc_ki  = VC_KI;

    s->data_logger_ts_div = 1;             /* log every fast-loop tick   */
    s->log_channels = MAX_LOG_CHANNELS;   /* = 14, the hard cap */

    /* Default channel set: PLL / grid-sync debugging.
     * Va Vb Vc | theta w Vg_d Vg_q Vg_mag locked | Vdc Vdc_ref |
     * Id_ref Id Iq | state | msgcnt                                     */
    {
        static const uint8_t def_slots[MAX_LOG_CHANNELS] = {
            4, 5, 6,          /* Va Vb Vc                    */
            7, 9, 10,         /* theta, Vg_d, Vg_q           */
            12,               /* pll_locked                  */
            13, 14,           /* Vdc, Vdc_ref                */
            15, 16, 17, 18,   /* Id_ref, Iq_ref, Id, Iq      */
            32                /* startup_state               */
        };
        memcpy(s->log_slot, def_slots, sizeof(def_slots));
    }
    /* log_scales stay 0 => firmware LOG_TABLE defaults apply            */

    s->params_init_key = PARAMS_ARE_INITIALIZED_VALUE;
}

/* ==================================================================== */
/*  Background handler — call from the main loop.                       */
/*  Consumes the GUI Save-to-Flash / Reset-Defaults flags.              */
/*  Refuses while the AFE is running; MCU resets after a write.         */
/* ==================================================================== */
HAL_StatusTypeDef handle_settings(settings_t *settings)
{
    HAL_StatusTypeDef ret = HAL_OK;

    if (!sett_control.reset_flash && !sett_control.save_to_flash)
        return HAL_OK;

    uint8_t afe_idle = (startup.state == STARTUP_OFF || startup.state == STARTUP_FAULT)
                       && !afe_enable_cmd;

    if (afe_idle)
    {
        if (sett_control.reset_flash) {
            set_default_settings(settings);
            ret = settings_save_to_flash(settings);
            NVIC_SystemReset();
        }
        if (sett_control.save_to_flash) {
            ret = settings_save_to_flash(settings);   /* live settings already applied */
            NVIC_SystemReset();
        }
    }

    /* refused (AFE running) — drop the request instead of latching it */
    sett_control.reset_flash   = 0;
    sett_control.save_to_flash = 0;
    return ret;
}
