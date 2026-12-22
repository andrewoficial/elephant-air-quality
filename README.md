# elephant-air-quality

> **Переезд выполнен 22.12.2026.** Репозиторий переименован с
> [`ble-esp-demo`](https://github.com/andrewoficial/ble-esp-demo) в
> `elephant-air-quality` (rename сохранил историю, старый адрес даёт
> редирект). Локальная папка переехала из `active\ble\elephant-embed-ble\esp32`
> в `active\elephant-air-quality`.

Отладочный BLE-стенд на ESP32: датчики → красивый WebUI → BLE-реклама и GATT.

> **Важно про расположение.** Папка теперь лежит в `active\elephant-air-quality` (до 22.12.2026 — `active\ble\elephant-embed-ble\esp32`, откуда она переехала: в `elephant-embed-ble\` проект оказался исторически при переезде со старого ПК). Этот проект — **не часть elephant-ble и не прошивка elephant-embed-ble**: это самостоятельное устройство и продолжение наработки **air-quality** (папка `active\air-quality` удалена как выполненная). Папки `esp32\`, `stm32\`, `wch\` в `elephant-embed-ble\` — зарезервированные места под тестовые прошивки для платформ: если здесь появится тестовая прошивка под другую платформу, она может переехать туда по той же схеме.

## Роль проекта

**Главный тестовый девайс для отладки [`elephant-ble`](https://github.com/andrewoficial/elephant-ble)** — скан с разбором рекламы, подключение, дерево GATT, NUS-обмен проверяются живым устройством.

## Что на плате и что умеет

| Блок | Детали |
|---|---|
| Датчик давления/температуры | **BMP180** по I2C (`src/bmp180.c`), с компенсацией и проверкой диапазона |
| PID-сенсор (газ, аналоговый) | читается в милливольтах (`app_get_pid_millivolts`, диапазон 0–3500 мВ) |
| BLE-реклама | manufacturer data: company ID `0xFFFF` + IPv4-адрес устройства + PID в милливольтах (`src/ble_nus.c`) — по рекламе видно адрес WebUI и уровень сигнала датчика |
| GATT | NUS-совместимый сервис: команды и поток данных (`src/protocol.c`, `src/ble_nus.c`) |
| WebUI | **«Orbit — ESP32»**: панель устройства — мониторинг и управление (`src/web_page.h`, `src/web_server.c`) |
| Хранение | `src/storage.c`, таблица разделов `partitions.csv` |

## Сборка

Проект собирается как ESP-IDF (`src/CMakeLists.txt`, `sdkconfig.esp32dev`) и открывается в PlatformIO (`platformio.ini`).

- `managed_components\` в `.gitignore`: восстанавливается ESP-IDF из `idf_component.yml` + `dependencies.lock` (оба в git).
- Артефакты `.pio\` и `release\` игнорируются; релизные заметки — `FIRMWARE_RELEASE.md`.
- Внутри репо есть локальные `refs/agents/...` и `refs/cline/...` — чекпоинты прежних агентов, это не ветки.

## Документация

- [`docs/descriptions/`](docs/descriptions/) — описания алгоритмов и протоколов:
  - [Алгоритм обновления прошивки (Rev. 3)](docs/descriptions/Алгоритм_обновления_прошивки_Rev3.md) — унифицированный протокол OTA «хост ↔ прибор» (состояния, хендшейк, передача частей, верификация, мост для многоплатных приборов). Оригинал — docx в той же папке.
  - [Протокол OTA: MVP на ESP32](docs/descriptions/Протокол_OTA_MVP_ESP32.md) — реализация Rev3 на этой плате: команды `OTA_*` по UART/BLE NUS, решения по открытым вопросам §13, чек-лист экспериментов.

## Смежное

- [`elephant-ble`](https://github.com/andrewoficial/elephant-ble) — BLE-библиотека (C-ядро + JNA), для которой этот стенд — живой тестовый девайс.
- `active\air-quality` — наработка по качеству воздуха, от которой проект ответвился (папка удалена 22.12.2026, продолжение — этот репозиторий).
