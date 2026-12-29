#pragma once
// ============================================================================
// src/bt/bt_uart.h — драйвер Bluetooth UART (JDY-33 SPP/BLE) и роутер консоли
// ============================================================================
#include <Arduino.h>

// Активный поток для вывода ответов команд и телеметрии [ST] (USB Serial или BT UART)
extern Stream* g_cmd_io;

// Инициализация Bluetooth UART по пинам [PIN_BT_RX] / [PIN_BT_TX] из SET.TXT
void bt_uart_init(void);

// Доступен ли и инициализирован ли BT UART
bool bt_uart_ready(void);

// Указатель на Serial1/Serial2, к которому подключён BT (или nullptr)
Stream* bt_uart_stream(void);

// Переключение активного источника команд (true = Bluetooth, false = USB Serial)
void bt_uart_set_active(bool bt_active);
bool bt_uart_is_active(void);

// Перевод модуля JDY-33 в спящий режим (AT+SLEEP) / пробуждение
void bt_uart_sleep(bool sleep_en);

