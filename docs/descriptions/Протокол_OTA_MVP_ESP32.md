# Протокол OTA: MVP-реализация на ESP32 (UART + BLE NUS)

> Реализация алгоритма из [Алгоритм_обновления_прошивки_Rev3.md](Алгоритм_обновления_прошивки_Rev3.md)
> на отладочной плате elephant-air-quality (ESP32 WROOM, слоты `ota_0`/`ota_1`).
> Этот документ фиксирует решения по «открытым вопросам» Rev3 §13 для прототипа.
> Код: `src/ota_update.c` (прибор), `tools/ota_host.py` (хост).

## Каналы

Команды обрабатываются в `protocol_execute()` — единая точка для UART (COM),
BLE NUS и HTTP. Текстовый формат выбран сознательно:

- отладка через любой терминал на COM13 (115200 8N1), без спецутилит;
- HEX-кодирование payload (Rev3 §5) делает всю строку printable — безопасно
  для обоих каналов и для логов;
- интерпретатор Rev3 (§0) требует только HEX payload; бинарные кадры
  `[SOF][addr]…` — оптимизация следующей итерации.

## Команды (строки, терминатор `\n`)

| Команда | Формат | Ответ |
|---|---|---|
| `OTA_GETINFO` | — | `OTA: responder=APP state=… session=… fw=… slotB=… max_chunk=… last_install=…` |
| `OTA_START` | `OTA_START <total_len> <crc32_hex>` | `OK session=<id> next_offset=0 chunk=96` / `NACK <код>` |
| `OTA_DATA` | `OTA_DATA <offset> <len> <crc16_hex> <hex payload>` | `OK offset=… next_offset=…` / `NACK <код>` |
| `OTA_STATUS` | — | `OTA: state=… received=… total=… next_offset=…` |
| `OTA_VERIFY` | — | `OK READY fw=… crc32=…` / `NACK VERIFY_FAIL …` / `NACK NOT_COMPLETE …` |
| `OTA_INSTALL` | — | `OK INSTALLING reboot`, затем ребут через 400 мс |
| `OTA_ABORT` | — | `OK IDLE` |

Ответы ошибок — `NACK <код>`: `BAD_STATE`, `BAD_ARGS`, `BAD_SESSION`,
`DUPLICATE expected_offset=…`, `OUT_OF_ORDER expected_offset=…`, `BAD_CRC`,
`TOO_LARGE`, `NO_SPACE`, `INVALID_RANGE`, `NOT_COMPLETE next_offset=…`,
`BUSY`, `NO_SLOT`, `INTERNAL`.

## Решения по §13 Rev3 (MVP)

| Открытый вопрос Rev3 | Решение в MVP |
|---|---|
| Байтовый формат, SOF, макс. кадр | Строки ASCII; SOF/addr не нужны — линия p2p; кадр = строка ≤ 256 символов |
| Параметры CRC32 | zlib-совместимый (IEEE poly `0xEDB88320`, init/xor `0xFFFFFFFF`), по payload целиком |
| Параметры CRC16 | CCITT-FALSE (poly `0x1021`, init `0xFFFF`), по декодированным байтам чанка |
| Числовые коды ошибок | Текстовые коды (таблица выше); числовые — после бинарного кадра |
| Формат build_id | `build_id` не передаётся; версия из `esp_app_desc_t` (задаёт `version.txt`) |
| Порог заряда | Не проверяется (плата питается от USB); поле зарезервировано |
| SERVICE-режим / разблокировка | Один режим (эквивалент SERVICE: payload без заголовка, но с CRC32); заголовок VALIDATED появится после утверждения формата заголовка |
| Бинарное кодирование | Не реализовано; HEX — базовый способ |
| Протокол моста между МК | Не реализовано (`bridge_target` отсутствует) |
| Таймауты | Ответ на DATA: 2 с × 3 повтора (хост); простой сессии 10 мин → IDLE (прибор) |
| `max_chunk` | 96 байт декодированных (= строка ~216 символов; буферы UART/BLE 256) |

## Отличия от Rev3 (осознанные упрощения)

1. **Поле `addr` отсутствует** в текстовых кадрах — канал p2p; вернётся при
   переходе на бинарный кадр и RS485.
2. **Нет режима VALIDATED** — формат заголовка образа ещё не утверждён (§13);
   прибор проверяет размер и CRC32, приложение валидирует `esp_ota_end`.
3. **INSTALL не копирует B→A** — на ESP32 загрузчик IDF сам выбирает раздел
   (`esp_ota_set_boot_partition`); это «зона прошивки МК» по §0/§12.
4. **Нет докачки через мост** и реконнект-кэша: реконнект живёт, пока прибор
   не ребутнулся (`OTA_GETINFO` показывает `session`/`next_offset`).
5. **CRC16 на хосте обязателен** — несмотря на HEX, защита от опечаток при
   ручном вводе тоже работает.

## Хост

```bat
:: UART (плата на COM13)
python tools\ota_host.py --port COM13 release\ble-esp32-app-v1.0.11.bin

:: BLE NUS
python tools\ota_host.py --ble 24:DC:C3:CF:E9:FA release\ble-esp32-app-v1.0.11.bin

:: по UART чанк можно поднять (строка до 256 символов):
python tools\ota_host.py --port COM13 --chunk 200 release\ble-esp32-app-v1.0.11.bin
```

Хост делает: `OTA_GETINFO` → `OTA_START` → `OTA_DATA…` → `OTA_VERIFY` →
`OTA_INSTALL` → пауза → `OTA_GETINFO` (сверка `state`/`last_install`).
Ретрай ×3 с таймаутом; при фатальной ошибке — `OTA_ABORT`.

Зависимости: `pip install pyserial bleak` (для UART/BLE соответственно).

## Что проверить при экспериментах

- [ ] `OTA_GETINFO` по COM13 и по BLE — одинаково
- [ ] Прошивка обновляется с UART: версия в `fw=` меняется, `last_install=OK`
- [ ] То же через BLE NUS (медленнее, ~96 байт/кадр)
- [ ] Обрыв связи на середине: повторный `OTA_START` + докачка с `next_offset`
- [ ] Ребут прибора на середине: сессия сбрасывается, новая сессия с нуля
- [ ] `OTA_VERIFY` до конца приёма → `NACK NOT_COMPLETE`
- [ ] Плохой CRC32 в `OTA_START` → `NACK VERIFY_FAIL` на верификации
- [ ] Откат: ручной выбор раздела (esptool / bootloader) — обновление на
      предыдущую версию проходит без anti-rollback (Rev3 §0)
