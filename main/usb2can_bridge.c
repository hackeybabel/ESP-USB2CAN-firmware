/*
 * ESP USB to CAN – bridge for ESP32-C3
 * Uses native USB Serial/JTAG for host link and TWAI (CAN) for the bus.
 * Binary protocol for the ESP-USB2CAN app (host).
 */

#include <stdio.h>
#include <string.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "driver/twai.h"
#include "driver/usb_serial_jtag.h"

static const char *TAG = "usb2can";

/* ----- Build-time config ----- */
#ifndef TWAI_TX_GPIO
#define TWAI_TX_GPIO  0
#endif
#ifndef TWAI_RX_GPIO
#define TWAI_RX_GPIO  1
#endif

#define USB_RX_BUF_SIZE  1024
#define USB_TX_BUF_SIZE  1024
#define CAN_RX_QUEUE_LEN 32
#define CAN_TX_QUEUE_LEN 8

/* ----- Binary protocol (host <-> device) ----- */
#define CMD_OPEN       0x01
#define CMD_CLOSE      0x02
#define CMD_SET_BAUD   0x03
#define CMD_SET_MODE   0x04
#define CMD_TX_FRAME   0x10
#define MSG_RX_FRAME   0x20
#define MSG_ACK        0x00

#define ACK_OK         0x00
#define ACK_ERR        0x01

#define MODE_NORMAL    0x00
#define MODE_LOOPBACK  0x01

/* Frame payload: 4B id (LE) + 1B flags + 1B dlc + 8B data = 14 bytes */
#define FRAME_PAYLOAD_LEN  14
#define FRAME_FLAG_EXT     (1 << 0)
#define FRAME_FLAG_RTR     (1 << 1)

/* Baud index -> bitrate (for SET_BAUD) */
static const uint32_t baud_table[] = { 125000, 250000, 500000, 1000000 };
#define BAUD_TABLE_LEN  (sizeof(baud_table) / sizeof(baud_table[0]))

static bool can_started = false;
static bool loopback_mode = false;
static uint32_t current_baud = 500000;

/* Install/reinstall TWAI at given bitrate (stopped). Call before OPEN or to change baud when closed. */
static esp_err_t twai_apply_baud(uint32_t bitrate)
{
    twai_timing_config_t t_config;
    if (bitrate == 125000) {
        t_config = (twai_timing_config_t)TWAI_TIMING_CONFIG_125KBITS();
    } else if (bitrate == 250000) {
        t_config = (twai_timing_config_t)TWAI_TIMING_CONFIG_250KBITS();
    } else if (bitrate == 500000) {
        t_config = (twai_timing_config_t)TWAI_TIMING_CONFIG_500KBITS();
    } else if (bitrate == 1000000) {
        t_config = (twai_timing_config_t)TWAI_TIMING_CONFIG_1MBITS();
    } else {
        return ESP_ERR_INVALID_ARG;
    }

    if (can_started) {
        twai_stop();
        can_started = false;
    }
    twai_driver_uninstall();

    twai_mode_t op_mode = loopback_mode ? TWAI_MODE_NO_ACK : TWAI_MODE_NORMAL;
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(TWAI_TX_GPIO, TWAI_RX_GPIO, op_mode);
    g_config.tx_queue_len = CAN_TX_QUEUE_LEN;
    g_config.rx_queue_len = CAN_RX_QUEUE_LEN;
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    return twai_driver_install(&g_config, &t_config, &f_config);
}

static void send_ack(uint8_t status)
{
    uint8_t buf[2] = { MSG_ACK, status };
    int n = usb_serial_jtag_write_bytes(buf, 2, pdMS_TO_TICKS(50));
    (void)n;
}

static void send_rx_frame_to_host(uint32_t id, uint8_t flags, uint8_t dlc, const uint8_t *data)
{
    uint8_t buf[1 + FRAME_PAYLOAD_LEN];
    buf[0] = MSG_RX_FRAME;
    buf[1] = (uint8_t)(id);
    buf[2] = (uint8_t)(id >> 8);
    buf[3] = (uint8_t)(id >> 16);
    buf[4] = (uint8_t)(id >> 24);
    buf[5] = flags;
    buf[6] = dlc;
    memcpy(buf + 7, data, 8);
    int n = usb_serial_jtag_write_bytes(buf, sizeof(buf), pdMS_TO_TICKS(50));
    (void)n;
}

/* Task: read from CAN and push to USB */
static void can_rx_task(void *arg)
{
    twai_message_t msg;
    uint8_t data[8];

    while (1) {
        if (!can_started) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        esp_err_t ret = twai_receive(&msg, pdMS_TO_TICKS(50));
        if (ret != ESP_OK) continue;

        uint8_t flags = 0;
        if (msg.flags & TWAI_MSG_FLAG_EXTD) flags |= FRAME_FLAG_EXT;
        if (msg.flags & TWAI_MSG_FLAG_RTR)  flags |= FRAME_FLAG_RTR;
        memset(data, 0, 8);
        if (msg.data_length_code > 0 && !(msg.flags & TWAI_MSG_FLAG_RTR))
            memcpy(data, msg.data, msg.data_length_code);

        send_rx_frame_to_host(msg.identifier, flags, msg.data_length_code, data);
    }
}

/* Task: read from USB and either handle commands or send TX frames */
static void usb_rx_task(void *arg)
{
    uint8_t buf[1 + FRAME_PAYLOAD_LEN];
    size_t idx = 0;
    int need = 1;

    while (1) {
        uint8_t byte;
        int r = usb_serial_jtag_read_bytes(&byte, 1, pdMS_TO_TICKS(10));
        if (r <= 0) continue;

        buf[idx++] = (uint8_t)byte;
        if (idx == 1) {
            switch (byte) {
                case CMD_OPEN:
                    need = 1;
                    break;
                case CMD_CLOSE:
                    need = 1;
                    break;
                case CMD_SET_BAUD:
                    need = 2;  /* cmd + 1 byte baud index */
                    break;
                case CMD_SET_MODE:
                    need = 2;  /* cmd + 1 byte mode */
                    break;
                case CMD_TX_FRAME:
                    need = 1 + FRAME_PAYLOAD_LEN;
                    break;
                default:
                    idx = 0;
                    need = 1;
                    continue;
            }
        }

        if (idx < (size_t)need) continue;

        /* Full message received */
        if (buf[0] == CMD_OPEN) {
            esp_err_t ret = twai_start();
            if (ret == ESP_OK) {
                can_started = true;
                send_ack(ACK_OK);
            } else {
                send_ack(ACK_ERR);
            }
        } else if (buf[0] == CMD_CLOSE) {
            if (can_started) {
                twai_stop();
                can_started = false;
            }
            send_ack(ACK_OK);
        } else if (buf[0] == CMD_SET_BAUD) {
            uint8_t baud_idx = buf[1];
            if (baud_idx < BAUD_TABLE_LEN && !can_started) {
                current_baud = baud_table[baud_idx];
                esp_err_t ret = twai_apply_baud(current_baud);
                send_ack(ret == ESP_OK ? ACK_OK : ACK_ERR);
            } else {
                send_ack(ACK_ERR);
            }
        } else if (buf[0] == CMD_SET_MODE) {
            uint8_t mode = buf[1];
            if (!can_started && (mode == MODE_NORMAL || mode == MODE_LOOPBACK)) {
                loopback_mode = (mode == MODE_LOOPBACK);
                esp_err_t ret = twai_apply_baud(current_baud);
                send_ack(ret == ESP_OK ? ACK_OK : ACK_ERR);
            } else {
                send_ack(ACK_ERR);
            }
        } else if (buf[0] == CMD_TX_FRAME) {
            if (!can_started) {
                idx = 0;
                need = 1;
                continue;
            }
            uint32_t id = (uint32_t)buf[1] | ((uint32_t)buf[2] << 8) | ((uint32_t)buf[3] << 16) | ((uint32_t)buf[4] << 24);
            uint8_t flags = buf[5];
            uint8_t dlc = buf[6];
            if (dlc > 8) dlc = 8;

            twai_message_t tx;
            memset(&tx, 0, sizeof(tx));
            tx.identifier = id;
            tx.data_length_code = dlc;
            if (flags & FRAME_FLAG_EXT) tx.flags |= TWAI_MSG_FLAG_EXTD;
            if (flags & FRAME_FLAG_RTR) tx.flags |= TWAI_MSG_FLAG_RTR;
            if (loopback_mode) tx.flags |= TWAI_MSG_FLAG_SELF;
            if (!(flags & FRAME_FLAG_RTR)) memcpy(tx.data, buf + 7, 8);

            esp_err_t ret = twai_transmit(&tx, pdMS_TO_TICKS(50));
            (void)ret;
        }

        idx = 0;
        need = 1;
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "USB2CAN bridge starting (TWAI TX=%d RX=%d)", TWAI_TX_GPIO, TWAI_RX_GPIO);

    /* Install USB Serial/JTAG driver for our protocol (not console) */
    usb_serial_jtag_driver_config_t usb_config = {
        .rx_buffer_size = USB_RX_BUF_SIZE,
        .tx_buffer_size = USB_TX_BUF_SIZE,
    };
    esp_err_t ret = usb_serial_jtag_driver_install(&usb_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "USB serial install failed: %s", esp_err_to_name(ret));
        return;
    }

    /* Initial TWAI install at default 500k (stopped until host sends CMD_OPEN) */
    current_baud = 500000;
    twai_mode_t op_mode = loopback_mode ? TWAI_MODE_NO_ACK : TWAI_MODE_NORMAL;
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(TWAI_TX_GPIO, TWAI_RX_GPIO, op_mode);
    g_config.tx_queue_len = CAN_TX_QUEUE_LEN;
    g_config.rx_queue_len = CAN_RX_QUEUE_LEN;
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    ret = twai_driver_install(&g_config, &t_config, &f_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "TWAI install failed: %s", esp_err_to_name(ret));
        return;
    }
    /* Do not twai_start() yet; wait for host CMD_OPEN so baud can be set first if desired */

    xTaskCreate(usb_rx_task, "usb_rx", 4096, NULL, 5, NULL);
    xTaskCreate(can_rx_task, "can_rx", 4096, NULL, 5, NULL);

    ESP_LOGI(TAG, "Bridge ready. Send CMD_SET_BAUD/CMD_SET_MODE (optional) then CMD_OPEN from host.");
}
