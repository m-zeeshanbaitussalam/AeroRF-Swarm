/*
 * AeroRF-Swarm v2 — ESP32-S3 Wi-Fi CSI Streaming Node Firmware (aerorf_csi_v1)
 * Author: Muhammad Zeeshan | License: MIT
 *
 * Upgraded in v2:
 * - Monotonic sequence numbers (seq) for ground-station packet-loss monitoring
 * - Wi-Fi auto-reconnect watchdog + heartbeat status LED
 * - Configurable CSI channel & streaming rate limit (~25 Hz)
 * - Clean critical-section double-buffer copy inside IRAM_ATTR ISR
 *
 * Board: ESP32-S3 (Arduino ESP32 core 3.x / ESP-IDF 5.x)
 * NOTE: Set WIFI_SSID, WIFI_PASS, GROUND_IP, and NODE_ID before flashing.
 *       Use only on authorized networks and within local RF regulations.
 */

#include <WiFi.h>
#include <WiFiUdp.h>
#include "esp_wifi.h"

// ---- Configure per drone node ----
const char* WIFI_SSID = "AERORF_MESH";
const char* WIFI_PASS = "CHANGE_ME_STRONG_PASS";
const char* GROUND_IP = "192.168.4.1";
const uint16_t GROUND_PORT = 5500;
const char* NODE_ID = "D1";

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

// Rate limit streaming (~25 Hz) so UDP never saturates the swarm link
const uint32_t MIN_INTERVAL_US = 40000;
const uint32_t RECONNECT_MS = 3000;

static volatile uint32_t last_send_us = 0;
static uint32_t pkt_seq = 0;
static uint32_t last_led_ms = 0;
static uint32_t last_wifi_check_ms = 0;
static bool led_state = false;

WiFiUDP udp;
portMUX_TYPE csi_mux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t csi_buf[256];
static volatile int csi_len = 0;
static volatile int8_t csi_rssi = 0;
static volatile uint8_t csi_channel = 0;
static volatile uint32_t csi_ts_us = 0;
static volatile bool csi_ready = false;

void IRAM_ATTR on_csi_rx(void* ctx, wifi_csi_info_t* info) {
  (void)ctx;
  if (!info || !info->buf || info->len <= 0) return;
  uint32_t now_us = (uint32_t)esp_timer_get_time();
  if ((uint32_t)(now_us - last_send_us) < MIN_INTERVAL_US) return;

  int copy_len = info->len;
  if (copy_len > 128) copy_len = 128;  // First 64 complex [imag, real] subcarriers

  portENTER_CRITICAL_ISR(&csi_mux);
  memcpy(csi_buf, info->buf, copy_len);
  csi_len = copy_len;
  csi_rssi = info->rx_ctrl.rssi;
  csi_channel = info->rx_ctrl.channel;
  csi_ts_us = now_us;
  csi_ready = true;
  last_send_us = now_us;
  portEXIT_CRITICAL_ISR(&csi_mux);
}

void enable_csi() {
  wifi_csi_config_t cfg = {};
  cfg.lltf_en = true;
  cfg.htltf_en = true;
  cfg.stbc_htltf2_en = true;
  cfg.ltf_merge_en = true;
  cfg.channel_filter_en = false;
  cfg.manu_scale = false;
  cfg.shift = false;

  ESP_ERROR_CHECK(esp_wifi_set_csi_config(&cfg));
  ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(&on_csi_rx, nullptr));
  ESP_ERROR_CHECK(esp_wifi_set_csi(true));
}

void connect_wifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // Disable modem sleep for deterministic CSI timing
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting to AeroRF mesh");
  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
    delay(250);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\nNode %s connected. IP: %s\n", NODE_ID, WiFi.localIP().toString().c_str());
    udp.begin(GROUND_PORT);
    enable_csi();
  } else {
    Serial.println("\nWi-Fi connect timeout; will retry in loop.");
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  connect_wifi();
}

void loop() {
  uint32_t now_ms = millis();

  // Wi-Fi reconnect watchdog
  if (now_ms - last_wifi_check_ms >= RECONNECT_MS) {
    last_wifi_check_ms = now_ms;
    if (WiFi.status() != WL_CONNECTED) {
      Serial.println("Wi-Fi dropped — reconnecting...");
      connect_wifi();
      return;
    }
  }

  // Heartbeat LED (~1 Hz)
  if (now_ms - last_led_ms >= 500) {
    last_led_ms = now_ms;
    led_state = !led_state;
    digitalWrite(LED_BUILTIN, led_state ? HIGH : LOW);
  }

  if (!csi_ready) {
    delay(2);
    return;
  }

  uint8_t local_buf[128];
  int len = 0;
  int8_t rssi = 0;
  uint8_t ch = 0;
  uint32_t ts = 0;

  portENTER_CRITICAL(&csi_mux);
  len = csi_len;
  memcpy(local_buf, csi_buf, len);
  rssi = csi_rssi;
  ch = csi_channel;
  ts = csi_ts_us;
  csi_ready = false;
  portEXIT_CRITICAL(&csi_mux);

  char packet[1260];
  int pos = snprintf(
      packet, sizeof(packet),
      "{\"schema\":\"aerorf_csi_v1\",\"node_id\":\"%s\",\"seq\":%lu,\"ts_us\":%lu,"
      "\"channel\":%u,\"rssi\":%d,\"csi_iq\":[",
      NODE_ID, (unsigned long)(++pkt_seq), (unsigned long)ts, (unsigned)ch, (int)rssi);

  for (int i = 0; i < len && pos < (int)sizeof(packet) - 24; i++) {
    pos += snprintf(packet + pos, sizeof(packet) - pos, "%s%d",
                    (i > 0 ? "," : ""), (int)((int8_t)local_buf[i]));
  }
  pos += snprintf(packet + pos, sizeof(packet) - pos, "],\"uwb_ranges_m\":{}}");

  udp.beginPacket(GROUND_IP, GROUND_PORT);
  udp.write((const uint8_t*)packet, pos);
  udp.endPacket();
}
