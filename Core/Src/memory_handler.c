
#include "flash_address.h"

uint8_t memo_cnt;

//--------------------------------------------------------
// GetSector
// brief: calculate the memory sector
//	that data will be stored. (utility function).
//--------------------------------------------------------
uint32_t GetSector(uint32_t Address)
{
  uint32_t sector = 0;

	  if((Address < ADDR_FLASH_SECTOR_1) && (Address >= ADDR_FLASH_SECTOR_0))
	  {
		  sector = FLASH_SECTOR_0;
	  }
	  else if((Address < ADDR_FLASH_SECTOR_2) && (Address >= ADDR_FLASH_SECTOR_1))
	  {
		  sector = FLASH_SECTOR_1;
	  }
	  else if((Address < ADDR_FLASH_SECTOR_3) && (Address >= ADDR_FLASH_SECTOR_2))
	  {
		  sector = FLASH_SECTOR_2;
	  }
	  else if((Address < ADDR_FLASH_SECTOR_4) && (Address >= ADDR_FLASH_SECTOR_3))
	  {
		  sector = FLASH_SECTOR_3;
	  }
	  else if((Address < ADDR_FLASH_SECTOR_5) && (Address >= ADDR_FLASH_SECTOR_4))
	  {
		  sector = FLASH_SECTOR_4;
	  }
	  else if((Address < ADDR_FLASH_SECTOR_6) && (Address >= ADDR_FLASH_SECTOR_5))
	  {
		  sector = FLASH_SECTOR_5;
	  }
	  else if((Address < ADDR_FLASH_SECTOR_7) && (Address >= ADDR_FLASH_SECTOR_6))
	  {
		  sector = FLASH_SECTOR_6;
	  }
	  else if(Address >= ADDR_FLASH_SECTOR_7)
	  {
		  sector = FLASH_SECTOR_7;
	  }

  return sector;
}

// Optional A/B slots (wear leveling). For now use one slot:
#define SETTINGS_SLOT_ADDR    (USER_CONFIG_ADDR)
#define SETTINGS_SLOT_SIZE    (128 * 1024UL)   // size of that sector (H7: depends on your option bytes)

// --- Header so we can validate what we read back ---
typedef struct __attribute__((packed))
{
    uint32_t magic;    // 'SETS'
    uint16_t version;  // bump when struct layout changes
    uint16_t reserved; // align
    uint32_t length;   // bytes of settings_t
    uint32_t crc32;    // CRC32 over settings_t payload only
} settings_hdr_t;

#define SETTINGS_MAGIC   (0x53455453UL) // 'S''E''T''S'
#define SETTINGS_VERSION (1)

// Forward decls
static uint32_t crc32_calc(const void *data, size_t len);

// The image written to flash = header + plain settings bytes
typedef struct {
    settings_hdr_t hdr;
    // NOTE: keep alignment to 4. The struct you provided already aligns nicely.
    settings_t     data;
} settings_image_t;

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

//HAL_StatusTypeDef settings_save_to_flash(const settings_t *settings)
//{
//    if (!settings) return HAL_ERROR;
//
//    // Prepare the image in RAM
//    settings_image_t img = {0};
//    img.hdr.magic   = SETTINGS_MAGIC;
//    img.hdr.version = SETTINGS_VERSION;
//    img.hdr.reserved= 0;
//    img.hdr.length  = (uint32_t)sizeof(settings_t);
//    memcpy(&img.data, settings, sizeof(settings_t));
//    img.hdr.crc32   = crc32_calc(&img.data, sizeof(settings_t));
//
//    // Compute total bytes to program
//    const size_t total = sizeof(settings_image_t);
//
//    // Flash erase setup
//    FLASH_EraseInitTypeDef erase = {0};
//    uint32_t sector_err = 0;
//
//    erase.TypeErase    = FLASH_TYPEERASE_SECTORS;
//    erase.Banks        = USER_CONFIG_BANK;
//    erase.Sector       = GetSector(SETTINGS_SLOT_ADDR);
//    erase.NbSectors    = 1;
//    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
//
//    HAL_StatusTypeDef st = HAL_FLASH_Unlock();
//    if (st != HAL_OK) return st;
//
//    st = HAL_FLASHEx_Erase(&erase, &sector_err);
//    if (st != HAL_OK) goto out_lock;  // sector_err can be inspected if needed
//
//    // Program in 32-byte units (FLASHWORD)
//    // We’ll pack each chunk into a local 8x32-bit buffer.
//    uintptr_t dst = (uintptr_t)SETTINGS_SLOT_ADDR;
//    const uint8_t *src = (const uint8_t *)&img;
//
//    for (size_t off = 0; off < total; off += 32) {
//    	__attribute__((aligned(32))) uint32_t scratch[8];  // 8*4 = 32 bytes
//        size_t   remain = total - off;
//        size_t   chunk  = (remain >= 32) ? 32 : remain;
//
//        // Fill scratch with payload, pad the tail (0xFF is common, but any is fine)
//        memset(scratch, 0xFF, sizeof(scratch));
//        memcpy(scratch, src + off, chunk);
//
//        st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
//                               (uint32_t)(dst + off),
//                               (uint64_t)(uintptr_t)scratch);
//        if (st != HAL_OK) goto out_lock;
//    }
//
//    // If you execute code from Flash, consider invalidating I-Cache after programming.
//     SCB_InvalidateICache();  // optional on H7 if you ever execute near this region.
//
//out_lock:
//    HAL_FLASH_Lock();
//    return st;
//}

settings_image_t rd = {0};
HAL_StatusTypeDef settings_save_to_flash(const settings_t *settings)
{
    if (!settings) return HAL_ERROR;

    // Prepare the image in RAM (zeroed to avoid padding garbage)
    settings_image_t img = {0};
    img.hdr.magic    = SETTINGS_MAGIC;
    img.hdr.version  = SETTINGS_VERSION;
    img.hdr.reserved = 0;
    img.hdr.length   = (uint32_t)sizeof(settings_t);
    memcpy(&img.data, settings, sizeof(settings_t));
    img.hdr.crc32    = crc32_calc(&img.data, sizeof(settings_t));

    const size_t total = sizeof(settings_image_t);

    // Flash erase setup
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t sector_err = 0;

    erase.TypeErase    = FLASH_TYPEERASE_SECTORS;
    erase.Banks        = USER_CONFIG_BANK;
    erase.Sector       = GetSector(SETTINGS_SLOT_ADDR);
    erase.NbSectors    = 1;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    HAL_StatusTypeDef st = HAL_FLASH_Unlock();
    if (st != HAL_OK) return st;

    st = HAL_FLASHEx_Erase(&erase, &sector_err);
    if (st != HAL_OK) goto out_lock;

    // Program in 32-byte units (FLASHWORD)
    uintptr_t dst = (uintptr_t)SETTINGS_SLOT_ADDR;
    const uint8_t *src = (const uint8_t *)&img;

    for (size_t off = 0; off < total; off += 32) {
        __attribute__((aligned(32))) uint32_t scratch[8]; // 32 bytes
        size_t remain = total - off;
        size_t chunk  = (remain >= 32) ? 32 : remain;

        memset(scratch, 0xFF, sizeof(scratch));
        memcpy(scratch, src + off, chunk);

        st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                               (uint32_t)(dst + off),
                               (uint64_t)(uintptr_t)scratch);
        if (st != HAL_OK) goto out_lock;
    }

    // Ensure flash programming completes and is visible to the core
    __DSB();
    __ISB();

    // Invalidate caches for the programmed flash region so reads come from flash,
    // not from a stale D-cache line.
    // (Align start down to 32B, round length up to 32B)
    uintptr_t start = (uintptr_t)SETTINGS_SLOT_ADDR;
    uintptr_t start_aligned = start & ~(uintptr_t)31;
    size_t    len_aligned   = (size_t)((total + (start - start_aligned) + 31) & ~((size_t)31));

    SCB_InvalidateDCache_by_Addr((uint32_t *)start_aligned, (int32_t)len_aligned);
    __DSB();
    __ISB();

    // Also safe to invalidate I-cache (not required for data reads, but harmless)
    SCB_InvalidateICache();
    __DSB();
    __ISB();

    // ---- DEBUG READBACK ----
    // Read raw bytes from flash using a volatile pointer to force actual loads.
    volatile const uint8_t *flashp = (volatile const uint8_t *)SETTINGS_SLOT_ADDR;
    uint8_t *rdp = (uint8_t *)&rd;

    for (size_t i = 0; i < total; i++) {
        rdp[i] = flashp[i];
    }

    // Now you can inspect 'rd' in debugger, or compare it to what you wrote.
    // If this fails, the flash content truly differs from 'img'.
    if (memcmp(&rd, &img, total) != 0) {
        // Optional: set a breakpoint here or return an error code.
        // HAL_ERROR is generic; you could define your own status.
        st = HAL_ERROR;
        goto out_lock;
    }

out_lock:
    HAL_FLASH_Lock();
    return st;
}

static inline void invalidate_flash_read_cache(uint32_t addr, uint32_t size)
{
    const uint32_t line = 32u; // M7 D-cache line
    uint32_t a = addr & ~(line - 1u);
    uint32_t end = (addr + size + (line - 1u)) & ~(line - 1u);
    uint32_t s = end - a;

    SCB_InvalidateDCache_by_Addr((uint32_t*)a, (int32_t)s);
    __DSB();
    __ISB();
}

bool settings_load_from_flash(settings_t *out)
{
    if (!out) return false;

    const settings_image_t *img = (const settings_image_t *)SETTINGS_SLOT_ADDR;

    // Basic header checks
    if (img->hdr.magic   != SETTINGS_MAGIC)   return false;
    if (img->hdr.version <  1 || img->hdr.version > SETTINGS_VERSION)
    	return false;
    if (img->hdr.length  != sizeof(settings_t)) return false;

    // CRC check
    uint32_t crc = crc32_calc(&img->data, sizeof(settings_t));
    if (crc != img->hdr.crc32) return false;

    memcpy(out, &img->data, sizeof(settings_t));
    if (out->params_init_key != PARAMS_ARE_INITIALIZED_VALUE) return false;

    return true;
}

settings_image_t img;

volatile uint16_t img_size;

//bool settings_load_from_flash(settings_t *out)
//{
//    if (!out) return false;
//
//    invalidate_flash_read_cache((uintptr_t)SETTINGS_SLOT_ADDR, sizeof(settings_image_t));
//
//    memcpy(&img, (uint32_t *)SETTINGS_SLOT_ADDR, sizeof(settings_image_t));
//
//    img_size = sizeof(settings_t);
//    // Basic header checks
//    if (img.hdr.magic   != SETTINGS_MAGIC)   return false;
//    if (img.hdr.version <  1 || img.hdr.version > SETTINGS_VERSION)
//    	return false;
//    if (img.hdr.length  != sizeof(settings_t)) return false;
//
//    // CRC check
//    uint32_t crc = crc32_calc(&img.data, sizeof(settings_t));
//    if (crc != img.hdr.crc32) return false;
//
//    memcpy(out, &img.data, sizeof(settings_t));
//    if (out->params_init_key != PARAMS_ARE_INITIALIZED_VALUE) return false;
//
//    return true;
//}

//bool settings_load_from_flash(settings_t *out)
//{
//    if (!out) return false;
//
////    invalidate_flash_read_cache((uintptr_t)SETTINGS_SLOT_ADDR, sizeof(settings_image_t));
//
//
//   img = (const settings_image_t *)SETTINGS_SLOT_ADDR;
//
//    // Basic header checks
//    if (img->hdr.magic   != SETTINGS_MAGIC)   return false;
//    if (img->hdr.version <  1 || img->hdr.version > SETTINGS_VERSION)
//    	return false;
//    if (img->hdr.length  != sizeof(settings_t)) return false;
//
//    // CRC check
//    uint32_t crc = crc32_calc(&img->data, sizeof(settings_t));
//    if (crc != img->hdr.crc32) return false;
//
//    memcpy(out, &img->data, sizeof(settings_t));
//    if (out->params_init_key != PARAMS_ARE_INITIALIZED_VALUE) return false;
//
//    return true;
//}

void set_default_settings(settings_t* settings)
{
	settings->motor_type = DEF_MOTOR_TYPE;
	settings->sensor = DEF_SENSOR;
	settings->motor_connection = DEF_MOT_CONNECTION;
	settings->sampling_timing = DEF_TIMING;
	settings->mode = DEF_MODE;
	settings->sensored_control = DEF_SENS_CONTROL;
	settings->Fs_trq = DEF_FS_TRQ;
	settings->Fs_speed = DEF_FS_SPD;
	settings->Fsw = DEF_FSW;
	settings->zero_sequence = DEF_ZERO_SEQ;

	settings->Imax_ph = DEF_I_MAX_PH;
	settings->Inom_ph = DEF_I_NOM_PH;
	settings->I_o_ph = DEF_I_O_PH;
	settings->overload_interval = DEF_OVERLOAD_INTERVAL;
	settings->overload_limiter = DEF_OVERLOAD_LIMITER;
	settings->t_drop = DEF_T_DROP;

	settings->motor_temp_derate_thres = DEF_MOTOR_TEMP_DERATE_THRESHOLD;
	settings->motor_temp_max_thres = DEF_MOTOR_TEMP_MAX_THRESHOLD;
	settings->igbt_temp_derate_thres = DEF_IGBT_TEMP_DERATE_THRESHOLD;
	settings->igbt_temp_max_thres = DEF_IGBT_TEMP_MAX_THRESHOLD;

	settings->v_base = DEF_V_BASE;
	settings->I_base = DEF_I_BASE;
	settings->no_load_rpm = DEF_NO_LOAD_RPM;
	settings->nom_rpm = DEF_NOM_RPM;
	settings->max_rpm = DEF_MAX_RPM;
	settings->min_rpm = DEF_MIN_RPM;
	settings->Rs = DEF_Rs;
	settings->Rr = DEF_Rr;
	settings->Lls = DEF_Lls;
	settings->Llr = DEF_Llr;
	settings->Lm = DEF_Lm;
	settings->Lsig = DEF_Lsig;
	settings->psi_nom = DEF_PSI_NOM;
	settings->psi_min = DEF_PSI_MIN;
	settings->J = DEF_J;
	settings->b = DEF_B;
	settings->np = DEF_NP;
	settings->Ld = DEF_LD;
	settings->Lq = DEF_LQ;

	settings->max_trq_num = DEF_MAX_TRQ_NUM;
	settings->cc_trise = DEF_CC_TRISE;
	settings->spdc_trise = DEF_SPDC_TRISE;
	settings->mcm_trise = DEF_MCM_TRISE;
	settings->scvm_trise = DEF_SCVM_TRISE;
	settings->fw_trise = DEF_FW_TRISE;
	settings->foc_lamda = DEF_FOC_LAMDA;

	settings->current_ramp_time = DEF_CURRENT_RAMP_TIME;
	settings->velocity_ramp_time = DEF_VELOCITY_RAMP_TIME;
	settings->spd_ref_offset = DEF_SPEED_REF_OFFSET;
	settings->low_rpm_thres = DEF_LOW_RPM_THRESHOLD;
	settings->min_freq = DEF_MIN_FREQUENCY;

	settings->max_power = DEF_MAX_POWER;
	settings->min_power = DEF_MIN_POWER;

	settings->voltage_trise = DEF_VOLTAGE_RISE_TIME;
	settings->voltage_tfall = DEF_VOLTAGE_FALL_TIME;

	settings->ocd_thres = DEF_OCD_THRESHOLD;
	settings->overvoltage_thres = DEF_OVERVOLTAGE_THRESHOLD;
	settings->undervoltage_thres = DEF_UNDERVOLTAGE_THRESHOLD;

	settings->use_single_encoder_offset = DEF_USE_SINGLE_ENCODER_OFFSET;
	settings->encoder_max_value  = DEF_ENCODER_MAX_VALUE;
	settings->encoder_sample_div = DEF_ENCODER_SAMPLE_DIV;

	settings->resolver_np = DEF_RESOLVER_NP;
	settings->resolver_exc_freq = DEF_RESOLVER_EXCITATION;
	settings->resolver_resolution = DEF_RESOLVER_RESOLUTION;

	settings->ma1max = DEF_MA1MAX;
	settings->ma3 = DEF_MA3;

	settings->mcu_max_temp = DEF_MCU_MAX_TEMP;

	settings->dtclut_flux_hyst = DEF_FLUX_HYST;
	settings->dtclut_trq_hyst = DEF_TRQ_HYST;
	settings->dtclut_trq_hyst_prcnt = DEF_TRQ_HYST_PRCNT;
	settings->dtclut_trq_hyst_max = DEF_TRQ_HYST_MAX;
	settings->dtclut_trq_hyst_min = DEF_TRQ_HYST_MIN;
	settings->dtclut_use_prcnt_trq_hyst = DEF_USE_PRCNT_TRQ_HYST;
	settings->dtcsvm_Kp_flux = DEF_DTC_KP_FLUX;
	settings->dtcsvm_Ki_flux = DEF_DTC_KI_FLUX;
	settings->dtcsvm_Kp_trq = DEF_DTC_KP_TRQ;
	settings->dtcsvm_Ki_trq = DEF_DTC_KI_TRQ;
	settings->dtcsvm_use_i_x_r = DEF_USE_I_TIMES_R;
	settings->dtcsvm_use_dec = DEF_USE_DECOUPLING;
	settings->dtc_lamda = DEF_DTC_LAMDA;

	settings->wh1_timeout_thres = DEF_WHILE_TIMEOUT_THRESHOLD;
	settings->warning_interval = DEF_WARNING_INTERVAL;
	settings->error_reset_interval = DEF_ERROR_RESET_INTERVAL;
	settings->startup_time = DEF_STARTUP_TIME;
	settings->mcu_reset_interval = DEF_MCU_TOTAL_RESET_INTERVAL;

	settings->data_logger_ts_div = DEF_DATA_LOGGER_TS_DIV;
	settings->params_init_key = PARAMS_ARE_INITIALIZED_VALUE;
}

settings_t temp_settings;

HAL_StatusTypeDef handle_settings(settings_t *settings)
{

	volatile HAL_StatusTypeDef ret = HAL_OK;

	if((sett_control.reset_flash || sett_control.save_to_flash)
			&& invstatus.actual_state != INVERTER_ENABLE)
	{
		Timers_DeInit();

		if(sett_control.reset_flash)
		{
			set_default_settings(settings);
			ret = settings_save_to_flash(settings);

			NVIC_SystemReset();
		}

		if(sett_control.save_to_flash)
		{
			memcpy(settings, &temp_settings, sizeof(settings_t));
			ret = settings_save_to_flash(settings);
			NVIC_SystemReset();
		}
	}

	return ret;
}

// ----------------- Config -----------------
#define OFFSET_MAGIC      0x4F464653u  // 'OFFS'
#define OFFSET_VERSION    0x0002u      // v2 includes single_offset
#define OFFSET_HDR_SIZE   32u          // MUST be 32B so payload starts 32B-aligned (FLASHWORD)

// ----------------- Types ------------------
typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    uint32_t length;   // payload bytes
    uint32_t crc32;    // CRC over payload bytes
    uint8_t  pad[OFFSET_HDR_SIZE - 16u]; // pad header to exactly 32 bytes
} offset_hdr_t;

// Helper: payload layout for v2
// [0 .. 2*OFFSET_BUF_SIZE-1]          -> offset_buf bytes
// [2*OFFSET_BUF_SIZE .. +1]           -> single_offset (uint16_t)
// [+2 .. +3] (optional padding)       -> 0xFFFF (keeps payload 4B multiple; not strictly required)
static inline uint32_t offset_payload_len_v2(void)
{
    const uint32_t buf_bytes = (uint32_t)(sizeof(uint16_t) * OFFSET_BUF_SIZE);
    uint32_t len = buf_bytes + (uint32_t)sizeof(uint16_t); // + single_offset

    // pad payload length up to 32B (FLASHWORD). Padding bytes will be 0xFF in flash.
    len = (len + 31u) & ~31u;
    return len;
}
// ----------------- Save -------------------
HAL_StatusTypeDef offset_save_to_flash(const uint16_t *offset_buf, uint16_t single_offset)
{
    if (!offset_buf) return HAL_ERROR;

    if (((uint32_t)RESOLVER_OFFSET_ADDR & 31u) != 0u) return HAL_ERROR;

    const uint32_t buf_bytes   = (uint32_t)(sizeof(uint16_t) * OFFSET_BUF_SIZE);
    const uint32_t payload_len = offset_payload_len_v2();

    const uint32_t base         = (uint32_t)RESOLVER_OFFSET_ADDR;
    const uint32_t payload_addr = base + (uint32_t)sizeof(offset_hdr_t); // +32 aligned
    const size_t   total        = (size_t)sizeof(offset_hdr_t) + (size_t)payload_len;

    // ---- Erase ----
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t sector_err = 0;

    erase.TypeErase    = FLASH_TYPEERASE_SECTORS;
    erase.Banks        = USER_CONFIG_BANK;
    erase.Sector       = GetSector(RESOLVER_OFFSET_ADDR);
    erase.NbSectors    = 2; // ensure total fits in this erased sector
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    HAL_StatusTypeDef st = HAL_FLASH_Unlock();
    if (st != HAL_OK) return st;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    st = HAL_FLASHEx_Erase(&erase, &sector_err);
    if (st != HAL_OK) goto out_lock;

    __attribute__((aligned(32))) uint32_t scratch[8];

    // ---- 1) Program payload in 32-byte FLASHWORD chunks ----
    const uint8_t *buf_src = (const uint8_t*)offset_buf;

    for (size_t off = 0; off < payload_len; off += 32) {

        // default padding = 0xFF
        memset(scratch, 0xFF, sizeof(scratch));

        // Fill this 32B block from the logical payload stream
        // payload stream:
        //   [0 .. buf_bytes-1]                = offset_buf bytes
        //   [buf_bytes .. buf_bytes+1]        = single_offset (LE)
        //   [rest .. payload_len-1]           = 0xFF padding
        for (size_t i = 0; i < 32; i++) {
            size_t p = off + i;
            uint8_t v = 0xFFu;

            if (p < buf_bytes) {
                v = buf_src[p];
            } else if (p < (buf_bytes + sizeof(uint16_t))) {
                size_t k = p - buf_bytes; // 0 or 1
                v = (uint8_t)((single_offset >> (8u * k)) & 0xFFu);
            } else {
                v = 0xFFu;
            }

            ((uint8_t*)scratch)[i] = v;
        }

        st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                               (uint32_t)(payload_addr + (uint32_t)off),
                               (uint64_t)(uintptr_t)scratch);
        if (st != HAL_OK) goto out_lock;
    }

    __DSB();
    __ISB();

    // Invalidate D-cache for the payload region we wrote (important on H7)
    {
        uintptr_t start = (uintptr_t)payload_addr;
        uintptr_t start_aligned = start & ~(uintptr_t)31;
        size_t len_aligned = (size_t)((payload_len + (start - start_aligned) + 31) & ~(size_t)31);
        SCB_InvalidateDCache_by_Addr((uint32_t*)start_aligned, (int32_t)len_aligned);
        __DSB(); __ISB();
    }

    // ---- 2) Compute CRC over payload in FLASH using your one-shot function ----
    const void *flash_payload = (const void*)payload_addr;
    uint32_t payload_crc = crc32_calc(flash_payload, (size_t)payload_len);

    // ---- 3) Program header LAST (so it contains correct CRC) ----
    offset_hdr_t hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.magic    = OFFSET_MAGIC;
    hdr.version  = OFFSET_VERSION;
    hdr.reserved = 0;
    hdr.length   = payload_len;
    hdr.crc32    = payload_crc;

    memset(scratch, 0xFF, sizeof(scratch));
    memcpy(scratch, &hdr, sizeof(hdr));

    st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                           (uint32_t)base,
                           (uint64_t)(uintptr_t)scratch);
    if (st != HAL_OK) goto out_lock;

    __DSB();
    __ISB();

    // Invalidate D-cache for header too
    {
        uintptr_t start = (uintptr_t)base;
        uintptr_t start_aligned = start & ~(uintptr_t)31;
        size_t len_aligned = (size_t)((total + (start - start_aligned) + 31) & ~(size_t)31);
        SCB_InvalidateDCache_by_Addr((uint32_t*)start_aligned, (int32_t)len_aligned);
        __DSB(); __ISB();
    }

    // ---- Verify ----
    {
        volatile const offset_hdr_t *fh = (volatile const offset_hdr_t *)base;

        if (fh->magic != OFFSET_MAGIC ||
            fh->version != OFFSET_VERSION ||
            fh->length != payload_len ||
            fh->crc32 != payload_crc)
        {
            st = HAL_ERROR;
            goto out_lock;
        }

        uint32_t flash_crc = crc32_calc((const void*)payload_addr, (size_t)payload_len);
        if (flash_crc != payload_crc) {
            st = HAL_ERROR;
            goto out_lock;
        }
    }

out_lock:
    if (!primask) __enable_irq();
    HAL_FLASH_Lock();
    return st;
}

// ----------------- Load -------------------
bool offset_load_from_flash(uint16_t *offset_buf_out, uint16_t *single_offset_out)
{
    if (!offset_buf_out || !single_offset_out) return false;

    const uint32_t base = (uint32_t)RESOLVER_OFFSET_ADDR;
    const volatile offset_hdr_t *hdr = (const volatile offset_hdr_t *)base;

    if (hdr->magic != OFFSET_MAGIC) return false;
    if (hdr->version != OFFSET_VERSION) return false;

    const uint32_t buf_bytes   = (uint32_t)(sizeof(uint16_t) * OFFSET_BUF_SIZE);
    const uint32_t payload_len = offset_payload_len_v2();

    if (hdr->length != payload_len) return false;

    const volatile uint8_t *payload =
        (const volatile uint8_t *)(base + (uint32_t)sizeof(offset_hdr_t)); // +32

    // CRC check (over full padded payload)
    const uint32_t crc = crc32_calc((const void*)payload, (size_t)hdr->length);
    if (crc != hdr->crc32) return false;

    // Copy table
    memcpy(offset_buf_out, (const void*)payload, (size_t)buf_bytes);

    // Read single_offset (little-endian) right after the table bytes
    const uint8_t *p = (const uint8_t*)payload + buf_bytes;
    *single_offset_out = (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));

    return true;
}


bool offs_load_ret;
bool offs_save_ret;
//uint16_t offset_buf_out[OFFSET_BUF_SIZE];
void handle_resolver_offset()
{
	if(save_offset_buf_flag)
	{
		invstatus.forced_state = INVERTER_DISABLE;
		GD_Enable(&invstatus, &pwrlim, 1);
		offs_save_ret = offset_save_to_flash(offset_buf, single_offset);
		save_offset_buf_flag = 0;
		NVIC_SystemReset();
	}

	if(load_offset_buf_flag)
	{
		offs_load_ret = offset_load_from_flash(offset_buf, &single_offset);
		load_offset_buf_flag = 0;
	}
}

