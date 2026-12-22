#pragma once

// ─── OTA-обновление прошивки по Rev3 (docs/descriptions/Алгоритм_обновления_прошивки_Rev3.md) ───
//
// Текстовое MVP-представление поверх единого обработчика команд (protocol.c):
// работает одинаково по UART (COM) и BLE NUS. Формат — строки, payload в HEX.
// Решения по «открытым вопросам» Rev3 §13 зафиксированы в
// docs/descriptions/Протокол_OTA_MVP_ESP32.md.
//
// Команды (обрабатываются в protocol.c):
//   OTA_GETINFO                       → сводка прибора (state, session, max_chunk…)
//   OTA_START <total_len> <crc32hex>  → старт сессии, слот B (ota_0/ota_1)
//   OTA_DATA <offset> <len> <crc16hex> <hex payload> → запись чанка, OK/NACK
//   OTA_STATUS                        → состояние сессии
//   OTA_VERIFY                        → esp_ota_end + CRC32 по чтению из B
//   OTA_INSTALL                       → set_boot_partition + перезагрузка
//   OTA_ABORT                         → сброс сессии в IDLE
//
// Состояния: IDLE → RECEIVING → VERIFYING → READY → INSTALLING → reboot → IDLE.
// Простой сессии 10 минут и ABORT переводят в IDLE (не ERROR), как в Rev3 §1.

#include <stddef.h>
#include <stdint.h>

/** Инициализация: читает last_install_status из NVS. Вызвать один раз из app_main. */
void ota_update_init(void);

// Обработчики команд (пишут текст ответа в response, как protocol_execute).
void ota_cmd_get_info(char *response, size_t max_len);
void ota_cmd_start(const char *args, char *response, size_t max_len);
void ota_cmd_data(const char *args, char *response, size_t max_len);
void ota_cmd_status(char *response, size_t max_len);
void ota_cmd_verify(char *response, size_t max_len);
void ota_cmd_install(char *response, size_t max_len);
void ota_cmd_abort(char *response, size_t max_len);

/** CRC32, совместимый с Python zlib.crc32 (IEEE, poly 0xEDB88320, init/xor 0xFFFFFFFF). */
uint32_t ota_crc32(const uint8_t *data, size_t len);

/** CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF, без рефлексии и xorout). */
uint16_t ota_crc16(const uint8_t *data, size_t len);
