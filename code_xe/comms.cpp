#include "comms.h"
#include "config.h"
#include "drive.h"
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_mac.h>
#include <string.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

uint8_t g_robotId = 0;

static QueueHandle_t s_rxQueue = NULL;
static QueueHandle_t s_txQueue = NULL;
static QueueHandle_t s_sendResultQueue = NULL;
static RobotStatusPacket s_activeStatus = {};
static bool s_txActive = false;
static bool s_txWaitingCallback = false;
static uint8_t s_txAttempts = 0;
static uint32_t s_txSentAt = 0, s_txRetryAt = 0;
static bool s_ready = false;
static std::atomic<bool> s_stopPending{false};
static volatile int8_t s_lastCoordinatorRssiDbm = ROBOT_RSSI_UNAVAILABLE;
static volatile uint8_t s_lineStateByte = LINE_STATE_DEFAULT_WHITE;

void comms_set_line_state(uint8_t lineStateByte) {
    s_lineStateByte = lineStateByte;
}

uint8_t comms_get_line_state(void) {
    return s_lineStateByte;
}

static void delete_queues(void) {
    if (s_rxQueue) vQueueDelete(s_rxQueue);
    if (s_txQueue) vQueueDelete(s_txQueue);
    if (s_sendResultQueue) vQueueDelete(s_sendResultQueue);
    s_rxQueue = NULL;
    s_txQueue = NULL;
    s_sendResultQueue = NULL;
}

static void handle_rx(const uint8_t *mac, const uint8_t *data, int len, int8_t rssiDbm) {
    if (!mac || !data) return;
    if (memcmp(mac, COORDINATOR_MAC, sizeof(COORDINATOR_MAC)) != 0) {
        Serial.println("[ESPNOW] bo qua: sai MAC nguon");
        return;
    }
    if (len != (int)sizeof(RobotCmdPacket)) {
        Serial.printf("[ESPNOW] bo qua: sai do dai %d (can %u)\n", len, (unsigned)sizeof(RobotCmdPacket));
        return;
    }
    if (data[1] != g_robotId) {
        Serial.printf("[ESPNOW] bo qua: sai robot_id=%u\n", data[1]);
        return;
    }
    switch (data[0]) {
        case ROBOT_CMD_TURN:
        case ROBOT_CMD_DRIVE:
        case ROBOT_CMD_WAYPOINT:
        case ROBOT_CMD_EMERGENCY_STOP:
        case ROBOT_CMD_PING:
        case ROBOT_CMD_SET_LED:
        case ROBOT_CMD_LINE_RUN:
        case ROBOT_CMD_STATUS_LED:
            break;
        default:
            Serial.printf("[ESPNOW] bo qua: ma lenh khong hop le 0x%02X\n", data[0]);
            return;
    }
    s_lastCoordinatorRssiDbm = rssiDbm;
    if (data[0] == ROBOT_CMD_EMERGENCY_STOP) {
        s_stopPending.store(true);
        return;
    }
    if (!s_rxQueue) {
        Serial.println("[ESPNOW] bo qua: hang doi RX chua san sang");
        return;
    }
    RxFrame f;
    memcpy(f.raw, data, sizeof(f.raw));
    if (xQueueSend(s_rxQueue, &f, 0) != pdTRUE) {
        Serial.println("[ESPNOW] bo qua: hang doi RX day");
    }
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    const int8_t rssiDbm = info && info->rx_ctrl ? info->rx_ctrl->rssi : ROBOT_RSSI_UNAVAILABLE;
    handle_rx(info ? info->src_addr : NULL, data, len, rssiDbm);
}
static void on_sent(const wifi_tx_info_t *info, esp_now_send_status_t st) {
    (void)info;
    uint8_t result = st == ESP_NOW_SEND_SUCCESS ? 1 : 0;
    if (s_sendResultQueue) xQueueSend(s_sendResultQueue, &result, 0);
}
#else
static void on_recv(const uint8_t *mac, const uint8_t *data, int len) {
    handle_rx(mac, data, len, ROBOT_RSSI_UNAVAILABLE);
}
static void on_sent(const uint8_t *mac, esp_now_send_status_t st) {
    (void)mac;
    uint8_t result = st == ESP_NOW_SEND_SUCCESS ? 1 : 0;
    if (s_sendResultQueue) xQueueSend(s_sendResultQueue, &result, 0);
}
#endif

bool comms_resolve_robot_id(void) {
    uint8_t localMac[6] = {};
    if (!WiFi.mode(WIFI_STA)) {
        g_robotId = 0;
        Serial.println("[IDENTITY] Khong khoi tao duoc WiFi STA");
        return false;
    }

    esp_err_t macResult = esp_wifi_get_mac(WIFI_IF_STA, localMac);
    if (macResult != ESP_OK) {
        g_robotId = 0;
        Serial.printf("[IDENTITY] Khong doc duoc MAC STA tu chip, loi=%d\n", macResult);
        return false;
    }

    for (uint8_t i = 0; i < ROBOT_MAC_COUNT; ++i) {
        if (memcmp(localMac, ROBOT_MACS[i], sizeof(localMac)) == 0) {
            g_robotId = i + 1;
            Serial.printf("[IDENTITY] MAC=%02X:%02X:%02X:%02X:%02X:%02X -> xe %u (team %u)\n",
                          localMac[0], localMac[1], localMac[2], localMac[3], localMac[4], localMac[5],
                          g_robotId, g_robotId <= 3 ? 1 : 2);
            return true;
        }
    }
    g_robotId = 0;
    Serial.printf("[IDENTITY] MAC=%02X:%02X:%02X:%02X:%02X:%02X khong co trong danh sach Coordinator\n",
                  localMac[0], localMac[1], localMac[2], localMac[3], localMac[4], localMac[5]);
    return false;
}

bool comms_init(void) {
    s_ready = false;
    s_rxQueue = xQueueCreate(CMD_QUEUE_LEN, sizeof(RxFrame));
    s_txQueue = xQueueCreate(CMD_QUEUE_LEN, sizeof(RobotStatusPacket));
    s_sendResultQueue = xQueueCreate(4, sizeof(uint8_t));
    if (!s_rxQueue || !s_txQueue || !s_sendResultQueue) {
        Serial.println("[ESPNOW] loi tao hang doi");
        delete_queues();
        return false;
    }

    if (!WiFi.mode(WIFI_STA)) {
        Serial.println("[ESPNOW] WiFi STA init FAILED");
        delete_queues();
        return false;
    }
    WiFi.disconnect();

    esp_err_t promiscResult = esp_wifi_set_promiscuous(true);
    if (promiscResult != ESP_OK) {
        Serial.printf("[ESPNOW] khong bat duoc promiscuous mode, loi=%d\n", promiscResult);
        delete_queues();
        return false;
    }
    esp_err_t channelResult = esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_err_t promiscOffResult = esp_wifi_set_promiscuous(false);
    if (channelResult != ESP_OK || promiscOffResult != ESP_OK) {
        Serial.printf("[ESPNOW] set channel/mode loi channel=%d promiscuous_off=%d\n",
                      channelResult, promiscOffResult);
        delete_queues();
        return false;
    }

    uint8_t staMac[6] = {};
    esp_err_t macResult = esp_wifi_get_mac(WIFI_IF_STA, staMac);
    if (macResult != ESP_OK) {
        Serial.printf("[ESPNOW] khong doc duoc MAC STA, loi=%d\n", macResult);
        delete_queues();
        return false;
    }
    if (g_robotId < 1 || g_robotId > ROBOT_MAC_COUNT ||
        memcmp(staMac, ROBOT_MACS[g_robotId - 1], sizeof(staMac)) != 0) {
        Serial.printf("[ESPNOW] MAC STA khong khop robot_id=%u\n", g_robotId);
        delete_queues();
        return false;
    }
    Serial.printf("[ESPNOW] init robot=%u MAC=%02X:%02X:%02X:%02X:%02X:%02X channel=%d\n",
                  g_robotId, staMac[0], staMac[1], staMac[2], staMac[3], staMac[4], staMac[5], ESPNOW_CHANNEL);

    esp_err_t initResult = esp_now_init();
    if (initResult != ESP_OK) {
        Serial.printf("[ESPNOW] init FAILED loi=%d\n", initResult);
        delete_queues();
        return false;
    }

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, COORDINATOR_MAC, sizeof(peer.peer_addr));
    peer.channel = ESPNOW_CHANNEL;
    peer.encrypt = false;
    esp_err_t peerResult = esp_now_add_peer(&peer);
    if (peerResult != ESP_OK && peerResult != ESP_ERR_ESPNOW_EXIST) {
        Serial.printf("[ESPNOW] add Coordinator peer FAILED loi=%d\n", peerResult);
        esp_now_deinit();
        delete_queues();
        return false;
    }

    esp_err_t recvResult = esp_now_register_recv_cb(on_recv);
    esp_err_t sendResult = esp_now_register_send_cb(on_sent);
    if (recvResult != ESP_OK || sendResult != ESP_OK) {
        Serial.printf("[ESPNOW] register callback FAILED recv=%d send=%d\n", recvResult, sendResult);
        esp_now_deinit();
        delete_queues();
        return false;
    }

    s_ready = true;
    Serial.printf("[ESPNOW] READY robot=%u coordinator=%02X:%02X:%02X:%02X:%02X:%02X channel=%d\n",
                  g_robotId, COORDINATOR_MAC[0], COORDINATOR_MAC[1], COORDINATOR_MAC[2],
                  COORDINATOR_MAC[3], COORDINATOR_MAC[4], COORDINATOR_MAC[5], ESPNOW_CHANNEL);
    return true;
}

bool comms_poll(RxFrame *out) {
    if (!s_ready || !out) return false;
    if (s_stopPending.exchange(false)) {
        *out = {};
        out->raw[0] = ROBOT_CMD_EMERGENCY_STOP;
        out->raw[1] = g_robotId;
        return true;
    }
    return xQueueReceive(s_rxQueue, out, 0) == pdTRUE;
}

void comms_flush(void) {
    if (s_rxQueue) xQueueReset(s_rxQueue);
}

bool comms_send_status(uint8_t status, uint8_t move_id, uint8_t wp_index, uint8_t error_code) {
    if (!s_ready || !s_txQueue) return false;
    RobotStatusPacket p = {};
    p.robot_id    = g_robotId;
    p.status      = status;
    p.move_id     = move_id;
    p.wp_index    = wp_index;
    p.battery_pct = ROBOT_BATTERY_UNAVAILABLE;
    p.rssi_dbm    = s_lastCoordinatorRssiDbm;
    p.error_code  = error_code;
    p.line_state  = s_lineStateByte;
    p.x_mm        = g_pose.x_mm;
    p.y_mm        = g_pose.y_mm;
    p.yaw_rad     = g_pose.theta;
    int32_t ticksA, ticksB;
    drive_encoder_get_ticks(&ticksA, &ticksB);
    p.encoder_ticks_a = ticksA;
    p.encoder_ticks_b = ticksB;
    if (xQueueSend(s_txQueue, &p, 0) == pdTRUE) return true;
    Serial.println("[ESPNOW] loi: hang doi status day");
    return false;
}

bool comms_send_moving_best_effort(uint8_t move_id, uint8_t wp_index, uint8_t error_code, uint8_t line_state, uint8_t status) {
    if (!s_ready) return false;
    // Neu dang doi callback cua goi tin cay (REACHED/ARRIVED/ERROR/PONG) thi bo qua lan telemetry nay
    // de callback on_sent khong bi nham giua goi best-effort va goi tin cay.
    if (s_txActive && s_txWaitingCallback) return false;

    RobotStatusPacket p = {};
    p.robot_id    = g_robotId;
    p.status      = status;
    p.move_id     = move_id;
    p.wp_index    = wp_index;
    p.battery_pct = ROBOT_BATTERY_UNAVAILABLE;
    p.rssi_dbm    = s_lastCoordinatorRssiDbm;
    p.error_code  = error_code;
    p.line_state  = line_state;
    p.x_mm        = g_pose.x_mm;
    p.y_mm        = g_pose.y_mm;
    p.yaw_rad     = get_robot_heading_rad();
    int32_t ticksA = 0, ticksB = 0;
    drive_encoder_get_ticks(&ticksA, &ticksB);
    p.encoder_ticks_a = ticksA;
    p.encoder_ticks_b = ticksB;
    return esp_now_send(COORDINATOR_MAC, (const uint8_t *)&p, sizeof(p)) == ESP_OK;
}

void comms_service(void) {
    if (!s_ready || !s_txQueue || !s_sendResultQueue) return;
    const uint32_t now = millis();
    uint8_t result;
    while (xQueueReceive(s_sendResultQueue, &result, 0) == pdTRUE) {
        if (!s_txActive || !s_txWaitingCallback) continue;
        s_txWaitingCallback = false;
        if (result) {
            s_txActive = false;
            s_txAttempts = 0;
        } else {
            s_txRetryAt = now + ESPNOW_STATUS_RETRY_DELAY_MS;
        }
    }

    if (s_txActive && s_txWaitingCallback && now - s_txSentAt >= ESPNOW_STATUS_ACK_TIMEOUT_MS) {
        Serial.println("[ESPNOW] status callback timeout, thu lai");
        s_txWaitingCallback = false;
        s_txRetryAt = now + ESPNOW_STATUS_RETRY_DELAY_MS;
    }
    if (!s_txActive) {
        if (xQueueReceive(s_txQueue, &s_activeStatus, 0) != pdTRUE) return;
        s_txActive = true;
        s_txAttempts = 0;
        s_txRetryAt = now;
    }
    if (s_txWaitingCallback || (int32_t)(now - s_txRetryAt) < 0) return;
    if (s_txAttempts > ESPNOW_STATUS_RETRY_LIMIT) {
        Serial.printf("[ESPNOW] status handoff that bai sau %u lan\n", s_txAttempts);
        s_txActive = false;
        return;
    }

    esp_err_t err = esp_now_send(COORDINATOR_MAC, (const uint8_t *)&s_activeStatus, sizeof(s_activeStatus));
    s_txAttempts++;
    if (err == ESP_OK) {
        s_txWaitingCallback = true;
        s_txSentAt = now;
    } else {
        Serial.printf("[ESPNOW] esp_now_send loi %d, thu lai\n", err);
        s_txRetryAt = now + ESPNOW_STATUS_RETRY_DELAY_MS;
    }
}
