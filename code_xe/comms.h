// comms.h - ESP-NOW phia xe: nhan lenh tu Coordinator, gui trang thai ve
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "espnow_protocol.h"

// Khung lenh tho (18 byte) lay ra tu hang doi
typedef struct { uint8_t raw[sizeof(RobotCmdPacket)]; } RxFrame;

bool comms_resolve_robot_id(void);
bool comms_init(void);
// Lay 1 khung lenh (khong block). true neu co.
bool comms_poll(RxFrame *out);
// Xoa het lenh dang cho (dung khi dung khan cap)
void comms_flush(void);
void comms_set_line_state(uint8_t lineStateByte);
uint8_t comms_get_line_state(void);
bool comms_send_status(uint8_t status, uint8_t move_id, uint8_t wp_index, uint8_t error_code);
// Gui goi MOVING telemetry best-effort (khong dua vao hang doi retry, khong chan vong lap 200Hz)
bool comms_send_moving_best_effort(uint8_t move_id, uint8_t wp_index, uint8_t error_code, uint8_t line_state = 0, uint8_t status = ROBOT_STATUS_MOVING);
void comms_service(void);
