// =============================================================
// common/robot_macs.h - Bang dia chi MAC STA cua 6 xe tu hanh
// =============================================================
#pragma once
#include <stdint.h>

#define ROBOT_MAC_COUNT 6

// MAC thuc te 6 xe. Xe N <-> marker ArUco ID N (xe 1 = QR id 1, ...).
static const uint8_t ROBOT_MACS[ROBOT_MAC_COUNT][6] = {
    {0x70, 0x4B, 0xCA, 0x6D, 0x8F, 0xAC},  // Xe 1 (Team 1) 70:4B:CA:6D:8F:AC
    {0x94, 0xE6, 0x86, 0x0A, 0x3B, 0x98},  // Xe 2 (Team 1) 94:E6:86:0A:3B:98
    {0x94, 0xE6, 0x86, 0x0A, 0x7A, 0xEC},  // Xe 3 (Team 1) 94:E6:86:0A:7A:EC
    {0x8C, 0xAA, 0xB5, 0x31, 0x41, 0x04},  // Xe 4 (Team 2) 8C:AA:B5:31:41:04
    {0x8C, 0xAA, 0xB5, 0x30, 0xD4, 0x38},  // Xe 5 (Team 2) 8C:AA:B5:30:D4:38
    {0x8C, 0xAA, 0xB5, 0x30, 0xDC, 0x94},  // Xe 6 (Team 2) 8C:AA:B5:30:DC:94
};
