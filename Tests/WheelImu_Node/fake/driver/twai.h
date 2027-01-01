/* fake/driver/twai.h - the ESP32's CAN controller (ESP-IDF's TWAI driver), as much as the node uses
   Part of the wheel IMU node's test harness (folder Tests/WheelImu_Node of the Boards repository).
   Written 2027 by Claude (Anthropic) for renatorgr.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (Firmware/v4.5_AiO_WEB/COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
#pragma once
#include <cstdint>
typedef int esp_err_t;
typedef int gpio_num_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_INVALID_STATE 0x103
#define ESP_ERR_TIMEOUT 0x107
#define TWAI_MODE_NORMAL 0
#define TWAI_ALERT_BUS_RECOVERED 0x0020
#define TWAI_ALERT_BUS_OFF 0x1000
struct twai_general_config_t { int mode; gpio_num_t tx_io, rx_io; uint32_t tx_queue_len, rx_queue_len, alerts_enabled; };
struct twai_timing_config_t { uint32_t bitrate; };
struct twai_filter_config_t { uint32_t acceptance_mask; };
struct twai_message_t { uint32_t identifier; uint8_t data_length_code; uint8_t data[8]; };
struct twai_status_info_t { uint32_t msgs_to_tx; };
#define TWAI_GENERAL_CONFIG_DEFAULT(tx, rx, mode) { mode, tx, rx, 5, 5, 0 }
#define TWAI_TIMING_CONFIG_250KBITS() { 250000 }
#define TWAI_FILTER_CONFIG_ACCEPT_ALL() { 0xFFFFFFFF }
esp_err_t twai_driver_install(const twai_general_config_t*, const twai_timing_config_t*, const twai_filter_config_t*);
esp_err_t twai_driver_uninstall();
esp_err_t twai_start();
esp_err_t twai_stop();
esp_err_t twai_transmit(const twai_message_t*, uint32_t ticks);
esp_err_t twai_receive(twai_message_t*, uint32_t ticks);
esp_err_t twai_read_alerts(uint32_t*, uint32_t ticks);
esp_err_t twai_initiate_recovery();
esp_err_t twai_get_status_info(twai_status_info_t*);
