#pragma once

#include <stdbool.h>
#include <stdint.h>

void pid_init(void);
void pid_update(bool navigationIdle);
void pid_cancel_learning(void);
void pid_stop_line_run(void);
void pid_set_line_run(bool enabled);
void pid_set_status_led(bool enabled);

bool pid_line_read_error(float *error, uint16_t *sumOut);
bool pid_line_is_intersection(uint8_t *activeCountOut);
void pid_reset_navigation(void);
void pid_reset_line_tracking(void);
float pid_turn_output(float error);
float pid_line_output(float error);

void pid_reset_server_line(void);
uint8_t pid_server_line_step(float &left, float &right);
