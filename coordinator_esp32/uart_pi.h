// =============================================================
// uart_pi.h  -  UART0 (CH340 USB) bridge between Coordinator and Pi 3
// Hardware: Raspberry Pi 3 USB <-> ESP32 DevKit onboard CH340 (UART0 / Serial)
// Baud: 115200, 8N1 (matches open_serial_transport default)
// =============================================================
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"
#include "robot_registry.h"

// Giao tiep truc tiep qua cong USB CH340 tren board ESP32 DevKit (UART0 / Serial)
#define UART_PI_PORT        0
#define UART_PI_BAUD        115200
#define UART_JSON_DOC_SIZE  1024

// Macro debug log: Mac dinh TAT (0) de tren Serial (UART0) CHI xuat duy nhat
// cac goi JSON-Lines hop le ({"version":1,...}\n), tuyet doi khong lan log text
// gay loi parser JSON tren Raspberry Pi 3.
// Neu can debug ngoai qua Serial2 (GPIO17 TX), dat COORD_ENABLE_DEBUG_LOG = 1.
#ifndef COORD_ENABLE_DEBUG_LOG
#define COORD_ENABLE_DEBUG_LOG 0
#endif

#if COORD_ENABLE_DEBUG_LOG
#include <Arduino.h>
#define COORD_DEBUG_LOG(...) Serial2.printf(__VA_ARGS__)
#else
#define COORD_DEBUG_LOG(...) do {} while (0)
#endif

// Initialise UART0 (Serial) for Pi <-> Coordinator JSON-Lines communication
void uart_pi_init(void);

// Read one newline-terminated line from UART0 (Serial).
// Returns number of bytes written to buf (excluding '\n'), or 0 on timeout.
// Call from uart_rx_task only.
uint16_t uart_pi_readline(char *buf, uint16_t max_len, uint32_t timeout_ms);

// Parse a raw JSON line into a PiCommand.
// Returns true on success, false if malformed or version mismatch.
bool uart_pi_parse(const char *buf, uint16_t len, PiCommand *out_cmd);

// Enqueue a pre-formatted PiResponse for transmission by uart_tx_task.
bool uart_pi_enqueue_response(const PiResponse *resp);

// Low-level write of one pre-formatted response to UART0 (called by task_uart_tx).
void uart_pi_write_response(const PiResponse *resp);

// Build and enqueue an ACK response for a given sequence number.
void uart_pi_send_ack(uint16_t seq, const char *status_str);

// Build and enqueue an ACK kem day du pose xe (x_mm,y_mm,yaw_rad,tick_A,tick_B,move_id,wp_index,...).
// Dung cho REACHED/ARRIVED (status "reached"/"completed") va ERROR (status "error" + error_code).
void uart_pi_send_ack_pose(uint16_t seq, const char *status_str, const RobotInfo *ri);

// Build and enqueue a robot_status kem pose day du (cho ca MOVING telemetry dinh ky).
void uart_pi_send_robot_status_pose(const RobotInfo *ri, const char *status_str, const char *position);

// Build and enqueue an ACK response containing full roster details (online_ids & missing_ids).
void uart_pi_send_ping_ack(uint16_t seq, const char *status_str,
                           uint8_t target_robot_id, const RosterSummary *roster);

// Build and enqueue a robot_status event to Pi (with battery & RSSI).
void uart_pi_send_robot_status(uint8_t robot_id, const char *status_str,
                               const char *position, uint8_t battery, int8_t rssi_dbm = 0);

// Build and enqueue a fault event to Pi.
void uart_pi_send_fault(const char *message, int robot_id);  // robot_id=-1 if system

// Build and enqueue a system_info / telemetry event to Pi (with online_ids & missing_ids).
void uart_pi_send_system_info(const RosterSummary *roster, uint32_t free_heap);
