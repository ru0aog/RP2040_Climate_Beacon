// ============================================================================
// src/bt/bt_uart.cpp — реализация драйвера Bluetooth UART и мультиплексора I/O
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "bt_uart.h"
#include "../storage/config_parser.h"

Stream* g_cmd_io = &Serial;

static HardwareSerial* s_bt_port = nullptr;
static bool s_bt_ready = false;
static bool s_bt_active = false;

static bool is_uart0_tx(int8_t p) { return p == 0 || p == 12 || p == 16 || p == 28; }
static bool is_uart0_rx(int8_t p) { return p == 1 || p == 13 || p == 17 || p == 29; }
static bool is_uart1_tx(int8_t p) { return p == 4 || p == 8  || p == 20 || p == 24; }
static bool is_uart1_rx(int8_t p) { return p == 5 || p == 9  || p == 21 || p == 25; }

static bool probe_at_ok(HardwareSerial* port, uint32_t baud) {
  port->end();
  port->begin(baud);
  delay(40);
  while (port->available()) port->read();
  port->print("AT\r\n");
  port->flush();
  uint32_t t0 = millis();
  char buf[16] = {0};
  uint8_t n = 0;
  while ((uint32_t)(millis() - t0) < 150u && n < sizeof(buf) - 1) {
    if (port->available()) {
      buf[n++] = (char)port->read();
      buf[n] = 0;
      if (strstr(buf, "OK") != nullptr) return true;
    }
  }
  return false;
}

void bt_uart_init(void) {
  s_bt_ready = false;
  s_bt_port = nullptr;
  s_bt_active = false;
  g_cmd_io = &Serial;

  int8_t rx = hw_cfg.pin_bt_rx;
  int8_t tx = hw_cfg.pin_bt_tx;
  if (rx < 0 || tx < 0) return;

  // Защита от конфликта с пинами GPS
  if (hw_cfg.pin_gps_rx >= 0 && (rx == hw_cfg.pin_gps_rx || tx == hw_cfg.pin_gps_rx)) {
    Serial.println(F("[BT] ошибка: пины BT конфликтуют с PIN_GPS_RX"));
    return;
  }

  pinMode((pin_size_t)rx, INPUT_PULLUP); // защита от наводок на RX при отключённом JDY-33

  HardwareSerial* port = nullptr;
  if (is_uart0_rx(rx) && is_uart0_tx(tx)) {
    Serial1.setRX((pin_size_t)rx);
    Serial1.setTX((pin_size_t)tx);
    port = &Serial1;
  } else if (is_uart1_rx(rx) && is_uart1_tx(tx)) {
    Serial2.setRX((pin_size_t)rx);
    Serial2.setTX((pin_size_t)tx);
    port = &Serial2;
  } else {
    Serial.printf("[BT] ошибка: пара RX=GP%d TX=GP%d не принадлежит одному аппаратному UART\r\n",
                  (int)rx, (int)tx);
    return;
  }

  // Проверяем, настроен ли JDY-33 уже на 115200 бод; если отвечает на 9600 — переводим на 115200
  if (!probe_at_ok(port, 115200UL)) {
    if (probe_at_ok(port, 9600UL)) {
      port->print("AT+BAUD8\r\n"); // 8 = 115200 бод в JDY-33
      port->flush();
      delay(150);
    }
    port->end();
    port->begin(115200UL);
    delay(30);
  }
  while (port->available()) port->read();

  s_bt_port = port;
  s_bt_ready = true;
  Serial.printf("[BT] JDY-33 UART готов: RX=GP%d TX=GP%d (115200 бод)\r\n", (int)rx, (int)tx);
}

bool bt_uart_ready(void) {
  return s_bt_ready && (s_bt_port != nullptr);
}

Stream* bt_uart_stream(void) {
  return s_bt_ready ? (Stream*)s_bt_port : nullptr;
}

void bt_uart_set_active(bool bt_active) {
  if (bt_active && bt_uart_ready()) {
    s_bt_active = true;
    g_cmd_io = s_bt_port;
  } else {
    s_bt_active = false;
    g_cmd_io = &Serial;
  }
}

bool bt_uart_is_active(void) {
  return s_bt_active && bt_uart_ready();
}

void bt_uart_sleep(bool sleep_en) {
  if (!bt_uart_ready()) return;
  if (sleep_en) {
    s_bt_port->print("AT+SLEEP\r\n");
    s_bt_port->flush();
  } else {
    // Для выхода JDY-33 из сна достаточно подать короткий байт пробуждения
    s_bt_port->write((uint8_t)0xFF);
    s_bt_port->flush();
    delay(30);
    while (s_bt_port->available()) s_bt_port->read();
  }
}

