#pragma once

#include <stdbool.h>
#include <stdint.h>

void pid_init(void);
void pid_update(bool navigationIdle);
void pid_cancel_learning(void);
void pid_stop_line_run(void);
void pid_set_line_run(bool enabled);
void pid_set_status_led(bool enabled);

typedef enum : uint8_t {
    NODE_KIND_UNKNOWN = 0,
    NODE_KIND_BAY     = 1,
    NODE_KIND_EDGE    = 2, // B1, B3, A2, C2 (nga ba chu T 90 do)
    NODE_KIND_CORNER  = 3, // A1, C1, A3, C3 (goc ban co: canh 0/90/180 hoac cheo 45/135)
    NODE_KIND_CENTER  = 4, // B2 (tam ban co 8 nhanh 45 do)
} BoardNodeKind;

bool pid_line_read_error(float *error, uint16_t *sumOut);
bool pid_line_is_intersection(uint8_t *activeCountOut);
uint8_t pid_line_read_bits(bool *contrastOkOut);
uint8_t pid_line_read_bits_filtered(uint8_t sampleCount, bool *contrastOkOut);
BoardNodeKind pid_classify_board_node(float x_mm, float y_mm);
bool pid_verify_node_line_bits(BoardNodeKind nodeKind, float targetHeadingRad, uint8_t bits5);
uint8_t pid_build_line_state_byte(BoardNodeKind nodeKind, float targetHeadingRad, bool *verifiedOut);
void pid_format_line_bits(uint8_t bits5, char outStr[6]);
void pid_reset_navigation(void);
void pid_reset_line_tracking(void);
float pid_turn_output(float error);
float pid_line_output(float error);

void pid_reset_server_line(void);
uint8_t pid_server_line_step(float &left, float &right);
