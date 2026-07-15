/*
 * flash_address.h — flash layout + settings persistence API (AFE, STM32H723ZG)
 *
 * H723ZG: 1 MB flash, single bank, 8 sectors x 128 KB.
 * The LAST sector (7, 0x080E0000) is reserved for settings storage —
 * the linker script FLASH length is reduced to 896K so code never
 * collides with it.
 */

#ifndef INC_FLASH_ADDRESS_H_
#define INC_FLASH_ADDRESS_H_

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "stm32h7xx_hal.h"
#include "log_data.h"        /* settings_t, sett_control */

/* ---- H723ZG sector map (128 KB each, bank 1) ---- */
#define ADDR_FLASH_SECTOR_0   0x08000000UL
#define ADDR_FLASH_SECTOR_1   0x08020000UL
#define ADDR_FLASH_SECTOR_2   0x08040000UL
#define ADDR_FLASH_SECTOR_3   0x08060000UL
#define ADDR_FLASH_SECTOR_4   0x08080000UL
#define ADDR_FLASH_SECTOR_5   0x080A0000UL
#define ADDR_FLASH_SECTOR_6   0x080C0000UL
#define ADDR_FLASH_SECTOR_7   0x080E0000UL

/* ---- settings storage location ---- */
#define USER_CONFIG_ADDR      ADDR_FLASH_SECTOR_7
#define USER_CONFIG_BANK      FLASH_BANK_1

/* Marker meaning "settings struct has been initialized" */
#define PARAMS_ARE_INITIALIZED_VALUE   0xA5A5A5A5UL

extern volatile uint8_t flash_ecc_fault;   /* set by NMI on flash ECC error */

/* ---- API ---- */
uint32_t          GetSector(uint32_t Address);
HAL_StatusTypeDef settings_save_to_flash(const settings_t *settings);
bool              settings_load_from_flash(settings_t *out);
void              set_default_settings(settings_t *settings);
HAL_StatusTypeDef handle_settings(settings_t *settings);

#endif /* INC_FLASH_ADDRESS_H_ */
