#ifndef INC_FLASH_ADDRESS_H_
#define INC_FLASH_ADDRESS_H_

#include "types.h"

/*__Definitions__ */
#define ADDR_FLASH_SECTOR_0     ((uint32_t)0x08000000) /* Base address of Sector 0, 128 Kbytes */  /*Application*/
#define ADDR_FLASH_SECTOR_1     ((uint32_t)0x08020000) /* Base address of Sector 1, 128 Kbytes */  /*Application*/
#define ADDR_FLASH_SECTOR_2     ((uint32_t)0x08040000) /* Base address of Sector 2, 128 Kbytes */  /*Application*/
#define ADDR_FLASH_SECTOR_3     ((uint32_t)0x08060000) /* Base address of Sector 3, 128 Kbytes */  /*Application*/
#define ADDR_FLASH_SECTOR_4     ((uint32_t)0x08080000) /* Base address of Sector 4, 128 Kbytes */
#define ADDR_FLASH_SECTOR_5     ((uint32_t)0x080A0000) /* Base address of Sector 5, 128 Kbytes */
#define ADDR_FLASH_SECTOR_6     ((uint32_t)0x080C0000) /* Base address of Sector 6, 128 Kbytes */
#define ADDR_FLASH_SECTOR_7     ((uint32_t)0x080E0000) /* Base address of Sector 7, 128 Kbytes */

#define USER_CONFIG_BANK        FLASH_BANK_1
#define USER_CONFIG_ADDR   		(ADDR_FLASH_SECTOR_4)
#define RESOLVER_OFFSET_ADDR    (ADDR_FLASH_SECTOR_6)
//__________________________________________________
#define PARAMS_ARE_INITIALIZED_VALUE	(0x00112233)

extern HAL_StatusTypeDef Timers_DeInit();

extern uint8_t save_offset_buf_flag;
extern uint8_t load_offset_buf_flag;
extern uint16_t offset_buf[OFFSET_BUF_SIZE];
extern uint16_t single_offset;

extern Errors_t GD_Enable(InvStatus *invstatus, Pwr_Lim *pwrlim, Start_t status);
extern settings_t temp_settings;
bool settings_load_from_flash(settings_t *out);
HAL_StatusTypeDef handle_settings(settings_t *settings);
HAL_StatusTypeDef mem_get_settings(settings_t *settings);
void set_default_settings(settings_t* settings);
void handle_resolver_offset();

#endif /* INC_FLASH_ADDRESS_H_ */
