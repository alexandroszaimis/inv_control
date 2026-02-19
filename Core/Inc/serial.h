/*
 * serial.h
 *
 *  Created on: Sep 18, 2025
 *      Author: alexa
 */

#ifndef SERIAL_H_
#define SERIAL_H_

#include "usbd_cdc_if.h"
#include "log_data.h"

#define UART_BUFF_SIZE 250

#define USB_SETTINGS_BUF_SIZE 1024+9

#define BATCH_SAMPLES 2000

#define HALF_SAMPLES (MAX_LOG_CHANNELS * (BATCH_SAMPLES/2))
#define HALF_BYTES   (HALF_SAMPLES * sizeof(uint16_t))

// --- sizes ---
#define HEADER_SIZE   4
#define CMD_SIZE      1
#define LEN_SIZE      2
#define FRAME_HDR_SIZE (HEADER_SIZE + CMD_SIZE + LEN_SIZE)
#define SETTINGS_SIZE sizeof(settings_t)
#define PAYLOAD_SIZE 16384   // full buffer
#define CRC_SIZE     2
#define MAX_FRAME            (FRAME_HDR_SIZE + PAYLOAD_SIZE + 2u)

#define HALF_SAMPLES   (MAX_LOG_CHANNELS * (BATCH_SAMPLES/2))
#define HALF_BYTES     (HALF_SAMPLES * sizeof(uint16_t))
#define PKT_BYTES      (FRAME_HDR_SIZE + HALF_BYTES)

extern interval_t intervals;

extern UART_HandleTypeDef huart8;

extern uint8_t mode;

extern uint8_t usb_send_data_batch_flag;

extern uint8_t uartRxData[UART_BUFF_SIZE];

void capture_local_monitor(uint32_t time);

void usb_reply_monitor();

uint8_t uart_send_data(uint32_t tx_time);

void usb_rx_data_process(uint8_t* Buf, uint32_t Len);

uint8_t usb_send_data_batch();

void usb_accumulate_data();

void CDC_TxCpltCallback(void);

void set_slot(uint8_t slot, uint8_t table_idx);

void get_log_buf(uint16_t *out);

#endif /* SERIAL_H_ */
