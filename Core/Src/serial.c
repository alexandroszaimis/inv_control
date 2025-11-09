
#include "serial.h"

static const uint32_t HEADER_LE = 0x788D3478;

//float uart_temp_data[UART_BUFF_SIZE/4];
//
//uint8_t uartTxData[UART_BUFF_SIZE] __attribute__((aligned(32), section(".uart_dma_sec")));
//uint8_t uartRxData[UART_BUFF_SIZE] __attribute__((aligned(32), section(".uart_dma_sec")));
//
//uint32_t uarttime, uarttick;
//
//void uart_append_tx_data();
static uint16_t crc16_ccitt(const uint8_t *data, uint32_t len);

// Portable "packed" macro (GCC/Clang/MSVC)
#if defined(_MSC_VER)
  #define PACKED_STRUCT_BEGIN __pragma(pack(push, 1))
  #define PACKED_STRUCT_END   __pragma(pack(pop))
  #define PACKED
#else
  #define PACKED_STRUCT_BEGIN
  #define PACKED_STRUCT_END
  #define PACKED __attribute__((packed))
#endif

PACKED_STRUCT_BEGIN
typedef struct PACKED
{
    uint16_t critical_hw_status;
    uint8_t  aux_hw_status;
    uint8_t  last_error;
    uint8_t  sys_status;
    uint8_t  handler_status;
    uint8_t  latched_error;
    uint8_t  actual_state;
    uint8_t  control_mode_actual;
    uint8_t  limiter_flags;

    float    Id_ref;
    float    Iq_ref;
    float    Id_filt;
    float    Iq_filt;
    float    trq_ref;
    float    trq_actual;
    float    flux_ref;
    float    flux_actual;
    float    pwr_ref;
    float    pwr_actual;

    int16_t  motor_rpm;
    float    Vdc;
    float    Vdc_max;
    int16_t  num_max_trq;
    uint16_t vcu_max_velocity;
    float    Imax_total;
    float    Imin_total;
    float    Iq_ref_request;
    int16_t max_velocity;

    int16_t min_velocity;
    float    motor_temp;
    float    igbt_temp;
    float 	 nom_rpm;
    float    I1;
    float    I2;
    float    I3;
    float    I1max;
    float    I2max;
    float    I3max;
    float    ambient_temp;
    float    ambient_humidity;
    float 	 cc_time;
    float    cc_ts;
    float 	 sp_time;
    float    sp_ts;

} monitor_struct_t;
PACKED_STRUCT_END

//uint8_t uart_send_data(uint32_t tx_time)
//{
//	uint8_t status = 0;
//
//	uarttime = TIME_US() - uarttime;
//
//	if(uarttime > tx_time){
//
//		uart_append_tx_data();
//
//		status = HAL_UART_Transmit_DMA(&huart8, (uint8_t *)uartTxData, sizeof(uartTxData));
//
//		uarttime = TIME_US();
//	}
//	return status;
//}
//
//uint16_t usbcnt = 0;
//
//void uart_append_tx_data()
//{
//	if(settings.mode == FOC || settings.mode == V_F)
//	{
//		uart_temp_data[0] = foc_out.Id_ref;
//		uart_temp_data[1] = foc_out.Id;
//		uart_temp_data[3] = 0;
//
//		uart_temp_data[2] = foc_out.Iq_ref;
//		uart_temp_data[4] = foc_out.Iq;
//
//		uart_temp_data[6] = foc_out.motor_rpm_actual;
//		uart_temp_data[7] = inc_enc.velocity_tmp *60.0/M_TWOPI;
//
//		uart_temp_data[8] = sqrtf(powf(ctrl.Vd_sat, 2.0f) + powf(ctrl.Vq_sat, 2.0f))*M_SQRT3/M_SQRT2;
//	}
//	if(settings.mode == DTC_LUT || settings.mode == DTC_SVM)
//	{
//		uart_temp_data[9] = (float)usbcnt;
//		uart_temp_data[1] = dtc.psi_actual;
//		uart_temp_data[3] = dtc.psi_ref;
//		uart_temp_data[2] = dtc.trq_ref;
//		uart_temp_data[4] = dtc.trq_actual;
//		uart_temp_data[6] = foc_out.motor_rpm;
//		uart_temp_data[7] = dtc.V1_fb;
//		uart_temp_data[8] = igbt_temp.temp;
//	}
//
//	usbcnt++;
//
//	memcpy(uartTxData, uart_temp_data, sizeof(uart_temp_data));
//
//	uartTxData[248] = '\r';
//	uartTxData[249] = '\n';
//}

//static volatile uint16_t idx_usb;
static volatile uint8_t usb_cplt_flag,usb_hlf_cplt_flag;
uint32_t tick_usb_dat,time_usb_dat;

uint32_t tick_usb_dat2,time_usb_dat2;

uint32_t batch_cnt;

uint16_t usb_temp_data[CHANNELS*BATCH_SAMPLES];

uint32_t usbtime,usbtick;

// --- two TX frames, 32B-aligned & (ideally) non-cacheable ---
__attribute__((aligned(32), section(".usb_dma_sec")))
static uint8_t usbTxHalf0[PKT_BYTES];
__attribute__((aligned(32), section(".usb_dma_sec")))
static uint8_t usbTxHalf1[PKT_BYTES];

static volatile uint32_t idx_usb = 0;          // counts 16-bit samples [0 .. 2*HALF_SAMPLES)
static volatile uint8_t  half0_ready = 0;
static volatile uint8_t  half1_ready = 0;
static volatile uint8_t  usb_tx_busy = 0;

uint8_t cb_cnt;
void usb_send_data(uint8_t *buf, uint32_t len, uint8_t cmd);
int8_t usb_get_settings(const uint8_t *payload, uint16_t payload_len);
void fill_monitor_struct(monitor_struct_t *m);
int8_t usb_get_control_comm(const uint8_t *payload, uint16_t payload_len);

void CDC_TxCpltCallback(void) { usb_tx_busy = 0; cb_cnt++;}

uint8_t umcnt, uscnt;

// Accumulator
static struct {
    uint8_t  buf[MAX_FRAME + 64];
    uint16_t len;
} rx_acc;

// Your one-per-frame handler
extern void usb_rx_frame_ready(uint8_t cmd, const uint8_t *payload, uint16_t len);

uint8_t  cmd;
uint16_t pay_len;
uint16_t crc_rx, crc_calc;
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

        // resync to header
        uint16_t off = 0;
        while (off + 4 <= rx_acc.len && memcmp(rx_acc.buf + off, hdr, 4) != 0) off++;
        if (off) {
            if (off >= rx_acc.len) { rx_acc.len = 0; return; }
            memmove(rx_acc.buf, rx_acc.buf + off, rx_acc.len - off);
            rx_acc.len -= off;
            if (rx_acc.len < FRAME_HDR_SIZE) return;
        }

        cmd     = rx_acc.buf[4];
        pay_len = (uint16_t)rx_acc.buf[5] | ((uint16_t)rx_acc.buf[6] << 8);
        if (pay_len > PAYLOAD_SIZE) {
            memmove(rx_acc.buf, rx_acc.buf + 4, rx_acc.len - 4);
            rx_acc.len -= 4;
            continue;
        }

        const uint32_t frame_len = FRAME_HDR_SIZE + pay_len + 2u;
        if (rx_acc.len < frame_len) return;  // wait for more

        crc_rx   = (uint16_t)rx_acc.buf[FRAME_HDR_SIZE + pay_len]
                                | ((uint16_t)rx_acc.buf[FRAME_HDR_SIZE + pay_len + 1] << 8);
        crc_calc = crc16_ccitt(&rx_acc.buf[4], 1 + 2 + pay_len);
        if (crc_rx != crc_calc) {
            // drop header, resync
            memmove(rx_acc.buf, rx_acc.buf + 4, rx_acc.len - 4);
            rx_acc.len -= 4;
            continue;
        }

        usb_rx_frame_ready(cmd, &rx_acc.buf[FRAME_HDR_SIZE], pay_len);

        memmove(rx_acc.buf, rx_acc.buf + frame_len, rx_acc.len - frame_len);
        rx_acc.len -= frame_len;
    }
}

uint8_t usb_cb_cnt;
void usb_rx_data_process(uint8_t* Buf, uint32_t Len)
{
	usb_cb_cnt++;
    if (Len) {
        if (rx_acc.len + Len > sizeof(rx_acc.buf)) rx_acc.len = 0; // overflow guard
        else {
            memcpy(&rx_acc.buf[rx_acc.len], Buf, Len);
            rx_acc.len += (uint16_t)Len;
            process_frames();
        }
    }
    // Re-arm USB receive as usual...
}

monitor_struct_t monitor_struct;
int8_t status_usb;
uint8_t usb_send_data_batch_flag;
void usb_rx_frame_ready(uint8_t cmd, const uint8_t *payload, uint16_t payload_len)
{
	umcnt++;
	switch(cmd)
	{
	case CMD_SEND_DATA:
		usb_send_data_batch_flag = 1;
		uscnt = 1;
		break;
	case CMD_STOP_DATA:
		usb_send_data_batch_flag = 0;
		uscnt = 2;
		break;
	case CMD_SEND_SETTINGS:
		usb_send_data((uint8_t*)&settings, SETTINGS_SIZE, CMD_RECEIVE_SETTINGS);
		uscnt = 3; break;
	case CMD_RECEIVE_SETTINGS:
		status_usb = usb_get_settings(payload, payload_len);
		uscnt = 4;
		break;
	case CMD_SAVE_TO_FLASH:
		sett_control.save_to_flash = 1;
		uscnt = 5;
		break;
	case CMD_RESET_DEFAULTS:
		sett_control.reset_flash = 1;
		uscnt = 6;
		break;
	case CMD_OPERATE_INVERTER:
		invstatus.last_msg = TIME_MS();
		status_usb = usb_get_control_comm(payload, payload_len);
		uscnt = 7;
		break;
	case CMD_REQUEST_DATA:
		usb_reply_monitor();
		uscnt = 8;
		break;
	default:
		break;
	}
}

void usb_reply_monitor()
{
	fill_monitor_struct(&monitor_struct);
	usb_send_data((uint8_t*)&monitor_struct, sizeof(monitor_struct), CMD_DIAG_STATUS);
}

uint8_t st;
#define FRAME_FIXED        (4u + 1u + 2u)   // hdr+cmd+len
uint8_t frame[FRAME_FIXED + PAYLOAD_SIZE + CRC_SIZE];
void usb_send_data(uint8_t *buf, uint32_t len, uint8_t cmd)
{
//    uint8_t frame[FRAME_FIXED + PAYLOAD_SIZE + CRC_SIZE];
    uint32_t pos = 0;

    // ---- HEADER (4B) ----
    memcpy(&frame[pos], &HEADER_LE, 4);
    pos += 4;

    // ---- CMD (1B): SEND_SETTINGS ----
    frame[pos++] = cmd;

    // ---- LEN (2B): 1024 ----
    frame[pos++] = (uint8_t)(len & 0xFF);
    frame[pos++] = (uint8_t)(len >> 8);

    // ---- PAYLOAD: struct + zero-pad ----
    memset(&frame[pos], 0x00, PAYLOAD_SIZE);
    memcpy(&frame[pos], buf, len);
    pos += len;

    // ---- CRC ----
    // over [CMD + LEN + PAYLOAD]
    uint16_t crc = crc16_ccitt(&frame[4], 1 + 2 + len);
    frame[pos++] = (uint8_t)(crc & 0xFF);
    frame[pos++] = (uint8_t)(crc >> 8);

    // ---- USB TX ----
    // You should use your USB CDC TX here
    // Will auto-chunk into 64B packets (normal)
    st = CDC_Transmit_HS(frame, pos);
    if(st == 0) HAL_GPIO_TogglePin(CAN1_IND_GPIO_Port, CAN1_IND_Pin);
    else HAL_GPIO_WritePin(CAN1_IND_GPIO_Port, CAN1_IND_Pin, 1);
}



uint32_t rx_header;
uint8_t  rx_cmd;
uint16_t rx_len;
uint16_t rx_crc;

uint32_t gather_info_time, gather_info_tick;
uint16_t temp_idx;
uint8_t temp_buf[PAYLOAD_SIZE];
uint32_t wait_time, wait_tick;

float dumm_data;
void capture_local_monitor(uint32_t time)
{
	gather_info_time = TIME_MS() - gather_info_tick;
	if(usb_send_data_batch_flag && gather_info_time > time && temp_idx < sizeof(temp_buf))
	{
		memcpy(&temp_buf[temp_idx], &ctrl.num_max_trq, sizeof(ctrl.num_max_trq));
		temp_idx += sizeof(ctrl.num_max_trq);

		memcpy(&temp_buf[temp_idx], &ctrl.num_min_trq, sizeof(ctrl.num_min_trq));
		temp_idx += sizeof(ctrl.num_min_trq);

		memcpy(&temp_buf[temp_idx], &ctrl.vcu_max_velocity, sizeof(ctrl.vcu_max_velocity));
		temp_idx += sizeof(ctrl.vcu_max_velocity);

		memcpy(&temp_buf[temp_idx], &ctrl.vcu_min_velocity, sizeof(ctrl.vcu_min_velocity));
		temp_idx += sizeof(ctrl.vcu_min_velocity);

		memcpy(&temp_buf[temp_idx], &ctrl.velocity_request, sizeof(ctrl.velocity_request));
		temp_idx += sizeof(ctrl.velocity_request);

		memcpy(&temp_buf[temp_idx], &ctrl.num_trq_req, sizeof(ctrl.num_trq_req));
		temp_idx += sizeof(ctrl.num_trq_req);

		memcpy(&temp_buf[temp_idx], &control_mode_command, sizeof(control_mode_command));
		temp_idx += sizeof(control_mode_command);

		memcpy(&temp_buf[temp_idx], &invstatus.vcu_command, sizeof(invstatus.vcu_command));
		temp_idx += sizeof(invstatus.vcu_command);

		fill_monitor_struct(&monitor_struct);
		memcpy(&temp_buf[temp_idx], &monitor_struct, sizeof(monitor_struct_t));
		temp_idx += sizeof(monitor_struct_t);

		gather_info_tick = TIME_MS();
		dumm_data +=1;
	}
	if(usb_send_data_batch_flag) wait_tick = TIME_MS();

	wait_time = TIME_MS() - wait_tick;
	if(!usb_send_data_batch_flag && temp_idx && wait_time > 500)
	{
		usb_send_data(temp_buf, temp_idx, CMD_TEMP_DATA);
		memset(temp_buf, 0, temp_idx);
		temp_idx = 0;
	}
}

int8_t usb_get_control_comm(const uint8_t *payload, uint16_t payload_len)
{
	uint16_t idx = 0;
	memcpy(&ctrl.num_max_trq, &payload[idx], sizeof(ctrl.num_max_trq));
	idx += sizeof(ctrl.num_max_trq);

	memcpy(&ctrl.num_min_trq, &payload[idx], sizeof(ctrl.num_min_trq));
	idx += sizeof(ctrl.num_min_trq);

	memcpy(&ctrl.vcu_max_velocity, &payload[idx], sizeof(ctrl.vcu_max_velocity));
	idx += sizeof(ctrl.vcu_max_velocity);

	memcpy(&ctrl.vcu_min_velocity, &payload[idx], sizeof(ctrl.vcu_min_velocity));
	idx += sizeof(ctrl.vcu_min_velocity);

	memcpy(&ctrl.velocity_request, &payload[idx], sizeof(ctrl.velocity_request));
	idx += sizeof(ctrl.velocity_request);

	memcpy(&ctrl.num_trq_req, &payload[idx], sizeof(ctrl.num_trq_req));
	idx += sizeof(ctrl.num_trq_req);

	memcpy(&control_mode_command, &payload[idx], sizeof(control_mode_command));
	idx += sizeof(control_mode_command);

	memcpy(&invstatus.vcu_command, &payload[idx], sizeof(invstatus.vcu_command));
	idx += sizeof(invstatus.vcu_command);

	if(idx > payload_len) return -1;

	return 0;
}

int8_t usb_get_settings(const uint8_t *payload, uint16_t payload_len)
{
    memcpy(&temp_settings, payload, SETTINGS_SIZE);

    return 0;
}

uint16_t log_buf[16];
float val1,val2,val3;
// ---- ISR: accumulate directly into the proper half's payload (no memcpy) ----
void usb_accumulate_data(void)
{
    // choose which half we're filling
    uint8_t *frame = (idx_usb < HALF_SAMPLES) ? usbTxHalf0 : usbTxHalf1;
    uint32_t pos    = (idx_usb < HALF_SAMPLES) ? idx_usb : (idx_usb - HALF_SAMPLES);

    // write header once at the start of each half
    if (pos == 0) {
        *(uint32_t*)(frame + 0) = HEADER_LE;   // little-endian magic
        *(uint8_t*)(frame + HEADER_SIZE) = CMD_LOG_PAYLOAD;
        *(uint16_t*)(frame + HEADER_SIZE+CMD_SIZE) = HALF_BYTES;
    }

    // payload pointer for this half
    uint16_t *tx16 = (uint16_t*)(frame + FRAME_HDR_SIZE);

    get_log_buf(log_buf);

    for(int i=0; i<CHANNELS; i++)
    {
    	tx16[pos + i] = log_buf[i];
    }
//    // write one sample set (advance 'pos' by CHANNELS later)
//    tx16[pos + 0] = (uint16_t)TIME_US();
//    tx16[pos + 1] = (int16_t)((int32_t)(1));//* 100000.0f) >> 8);
//    tx16[pos + 2] = (int16_t)((int32_t)(2));//    * 100000.0f) >> 8);
//    tx16[pos + 3] = (int16_t)((int32_t)(3));//   * 100000.0f) >> 8);
//    tx16[pos + 4] = (int16_t)((int32_t)(4));// * 100000.0f) >> 8);
//    tx16[pos + 5] = (int16_t)((int32_t)(5));// 	   * 1000.0f) >> 8);
//    tx16[pos + 6] = (int16_t)((int32_t)(6));// 	   * 1000.0f) >> 8);
//    tx16[pos + 7] = (int16_t)((int32_t)(7));//  * 100000.0f) >> 8);
//    tx16[pos + 8] = (int16_t)((int32_t)(8));//  * 100000.0f) >> 8);
//    tx16[pos + 9] = (int16_t)((int32_t)(9));// 	   * 100000.0f) >> 8);
//    tx16[pos + 10] = (int16_t)((int32_t)(10));//    * 100000.0f) >> 8);
//    tx16[pos + 11] = (int16_t)((int32_t)(11));//    * 100000.0f) >> 8);

    idx_usb += CHANNELS;

    if (idx_usb == HALF_SAMPLES)             half0_ready = 1;           // first half done
    else if (idx_usb == 2*HALF_SAMPLES) {    half1_ready = 1; idx_usb = 0; } // second half done

	  val1 = (float)((int16_t)log_buf[1] << 8)/100000.0;
	  val2 = (float)((int16_t)log_buf[2] << 8)/100000.0;
	  val3 = (float)(log_buf[14] << 8)/100000.0;
}

// ---- non-ISR context: send any ready half ----
uint8_t usb_send_data_batch(void)
{
    uint8_t st = USBD_OK;

    if (half0_ready && !usb_tx_busy) {
        half0_ready = 0;
        usb_tx_busy = 1;
        SCB_CleanDCache_by_Addr((uint32_t*)usbTxHalf0, PKT_BYTES);
        st = CDC_Transmit_HS(usbTxHalf0, PKT_BYTES);   // send header+payload
        if (st != USBD_OK) usb_tx_busy = 0;           // allow retry if start failed
    }

    if (half1_ready && !usb_tx_busy) {
        half1_ready = 0;
        usb_tx_busy = 1;
        SCB_CleanDCache_by_Addr((uint32_t*)usbTxHalf1, PKT_BYTES);
        st = CDC_Transmit_HS(usbTxHalf1, PKT_BYTES);
        if (st != USBD_OK) usb_tx_busy = 0;
    }

    return st;
}

static uint16_t crc16_ccitt(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b=0; b<8; b++) {
            if (crc & 0x8000) crc = (crc<<1) ^ 0x1021;
            else              crc = (crc<<1);
        }
    }
    return crc;
}

static inline uint8_t build_limiter_flags(void)
{
    return (uint8_t)(
        (limiter_status.SpeedLimiter  << 5) |
        (limiter_status.PowerLimiter  << 4) |
        (limiter_status.StallLimiter  << 3) |
        (limiter_status.I2tLimiter    << 2) |
        (limiter_status.MotorTemp     << 1) |
        (limiter_status.IGBTTemp)
    );
}

void fill_monitor_struct(monitor_struct_t *m)
{
    // ---- block 1 ----
    m->critical_hw_status = invstatus.hw_status_type.critical_hw_status;
    m->last_error         = error_handler.last_error;

    m->Id_ref        = foc_out.Id_ref;
    m->Iq_ref        = foc_out.Iq_ref;
    m->Id_filt       = foc_out.Id_filt;
    m->Iq_filt       = foc_out.Iq_filt;
    m->Iq_ref_request= foc_out.Iq_ref_request;

    m->flux_ref      = pwrlim.psi_ref;
    m->flux_actual   = pwrlim.psi_actual;
    m->trq_ref       = pwrlim.trq_ref;
    m->pwr_ref       = pwrlim.pwr_ref;
    m->pwr_actual    = pwrlim.pwr_actual;
    m->Vdc_max       = foc_out.Vdc_max;

    m->I1         = foc_out.I1;
    m->I2         = foc_out.I2;
    m->I3         = foc_out.I3;

    m->I1max         = foc_out.I1max;
    m->I2max         = foc_out.I2max;
    m->I3max         = foc_out.I3max;

    m->limiter_flags = build_limiter_flags();

    m->ambient_temp     = supply.ambient_temp;
    m->ambient_humidity = supply.ambient_humidity;

    // ---- block 2 ----
    m->sys_status          = error_handler.sys_status;
    m->handler_status      = error_handler.handler_status;
    m->latched_error       = error_handler.latched_error;
    m->actual_state        = invstatus.actual_state;      // <- see note above
    m->control_mode_actual = control_mode_actual;

    m->num_max_trq     = (int16_t)ctrl.num_max_trq;
    m->vcu_max_velocity= (uint16_t)ctrl.vcu_max_velocity;

    m->Vdc             = foc_out.Vdc;
    m->motor_temp      = motor_temp.temp;

    m->motor_rpm       = (int16_t)foc_out.motor_rpm;      // <- see note above
    m->igbt_temp       = igbt_temp.temp;

    m->nom_rpm         = mot_par.nom_rpm;
    m->aux_hw_status   = invstatus.hw_status_type.aux_hw_status;

    m->trq_actual      = pwrlim.trq_actual;
    m->Imax_total      = ctrl.Imax_total;
    m->Imin_total      = ctrl.Imin_total;

    m->max_velocity    = ctrl.limit.max_velocity;
    m->min_velocity    = ctrl.limit.min_velocity;

    m->cc_time = cc_time/550.0;
    m->cc_ts   = fast_loop_ts/550.0;
    m->sp_time = sp_time/550.0;
    m->sp_ts   = slow_loop_ts/550.0;
}
