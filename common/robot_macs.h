// =============================================================
// common/robot_macs.h - Bang dia chi MAC STA cua 6 xe tu hanh
// =============================================================
#pragma once
#include <stdint.h>

#define ROBOT_MAC_COUNT 6

// MAC thuc te 6 xe. Xe N <-> marker ArUco ID N (xe 1 = QR id 1, ...).
static const uint8_t ROBOT_MACS[ROBOT_MAC_COUNT][6] = {
    {0x70, 0x4B, 0xCA, 0x6D, 0x8F, 0xAC},  // Xe 1 (Team 1) 70:4B:CA:6D:8F:AC
    {0xA8, 0x42, 0xE3, 0x4A, 0x29, 0xAC},  // Xe 2 (Team 1) A8:42:E3:4A:29:AC
    {0xCC, 0xDB, 0xA7, 0x2D, 0xD6, 0x4C},  // Xe 3 (Team 1) CC:DB:A7:2D:D6:4C
    {0xF0, 0x08, 0xD1, 0x7C, 0x13, 0xD8},  // Xe 4 (Team 2) F0:08:D1:7C:13:D8
    {0x04, 0x83, 0x08, 0x59, 0x43, 0x6C},  // Xe 5 (Team 2) 04:83:08:59:43:6C
    {0xB0, 0x3F, 0xD3, 0x5B, 0x44, 0x60},  // Xe 6 (Team 2) B0:3F:D3:5B:44:60
};
