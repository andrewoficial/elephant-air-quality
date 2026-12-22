// ─── OTA-обновление прошивки по Rev3: машина состояний + слот B через esp_ota ───
//
// Слоты на ESP32: A = текущий app-раздел, B = esp_ota_get_next_update_partition()
// (ota_0/ota_1 из partitions.csv). «INSTALL» по Rev3 — это set_boot_partition +
// ребут: физическое копирование B→A на ESP32 не требуется, загрузчик IDF
// выбирает раздел сам (зона ответственности прошивки МК, Rev3 §0/§12).
//
// SESSION живёт в RAM: ребут прибора = сброс сессии, B недействителен (Rev3 §6).
// ACK на OTA_DATA отдаётся только после esp_ota_write (устойчивая запись, §12).
// VERIFY считает CRC32 по чтению из B (не из буфера приёма, §12).
//
// Замечание по потокам: esp_ota_write выполняется в контексте вызвавшей задачи
// (serial_task / NimBLE host task), как в web_server.c (httpd task). Для
// MVP-экспериментов этого достаточно.

#include "ota_update.h"

#include "app.h"

#include "esp_log.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_partition.h"
#include "esp_ota_ops.h"
#include "esp_app_desc.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static const char *TAG = "ota";

// ─── Константы протокола (MVP, см. docs/descriptions/Протокол_OTA_MVP_ESP32.md) ───
#define OTA_MAX_CHUNK        96    // декодированных байт на OTA_DATA (строка ≤ 256)
#define OTA_IDLE_TIMEOUT_S   600   // Rev3 §8: простой 10 мин → IDLE
#define OTA_REBOOT_DELAY_MS  400   // успеть отправить ответ перед esp_restart()

typedef enum {
    OTA_STATE_IDLE = 0,
    OTA_STATE_RECEIVING,
    OTA_STATE_VERIFYING,
    OTA_STATE_READY,
    OTA_STATE_INSTALLING,
    OTA_STATE_ERROR,
} ota_state_t;

static ota_state_t s_state = OTA_STATE_IDLE;
static uint32_t s_session_id = 0;          // 0 = сессии нет
static uint32_t s_total_len = 0;           // ожидаемая длина payload
static uint32_t s_expected_crc32 = 0;      // CRC32 payload из START_UPDATE
static uint32_t s_received_len = 0;        // сколько байт уже записано в B
static int64_t s_last_activity_us = 0;     // для таймаута 10 мин
static esp_ota_handle_t s_handle = 0;
static const esp_partition_t *s_target = NULL;
static char s_error[48] = "";              // причина ERROR (VERIFY_FAIL, NO_SPACE…)
static char s_last_install[16] = "NONE";   // NONE / OK / FAILED (NVS)

// ─── Время (монотонное) ───
static int64_t now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
}

static const char *state_name(ota_state_t st)
{
    switch (st) {
    case OTA_STATE_RECEIVING:  return "RECEIVING";
    case OTA_STATE_VERIFYING:  return "VERIFYING";
    case OTA_STATE_READY:      return "READY";
    case OTA_STATE_INSTALLING: return "INSTALLING";
    case OTA_STATE_ERROR:      return "ERROR";
    default:                   return "IDLE";
    }
}

// ─── CRC32 (zlib-совместимый), с инкрементальным ядром для чтения блоками ───

// Шаг CRC32: state — предыдущее значение (0 в начале), возвращает новое.
static uint32_t crc32_step(uint32_t state, const uint8_t *data, size_t len)
{
    uint32_t crc = state ^ 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

uint32_t ota_crc32(const uint8_t *data, size_t len)
{
    return crc32_step(0, data, len);
}

// CRC16-CCITT-FALSE: poly 0x1021, init 0xFFFF, без рефлексии и xorout.
uint16_t ota_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)(crc << 1) ^ 0x1021 : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

// ─── NVS: last_install_status ───
static void load_last_install(void)
{
    nvs_handle_t h;
    if (nvs_open("ota", NVS_READONLY, &h) == ESP_OK) {
        char val[16] = "NONE";
        size_t sz = sizeof(val);
        if (nvs_get_str(h, "last", val, &sz) == ESP_OK) {
            strlcpy(s_last_install, val, sizeof(s_last_install));
        }
        nvs_close(h);
    }
}

static void save_last_install(const char *val)
{
    strlcpy(s_last_install, val, sizeof(s_last_install));
    nvs_handle_t h;
    if (nvs_open("ota", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "last", val);
        nvs_commit(h);
        nvs_close(h);
    }
}

void ota_update_init(void)
{
    load_last_install();
    ESP_LOGI(TAG, "ota_update ready, last_install=%s", s_last_install);
}

// ─── Таймаут простоя (Rev3 §8): ленивая проверка на входе любой команды ───
static bool idle_timeout_expired(void)
{
    if (s_state == OTA_STATE_IDLE || s_state == OTA_STATE_INSTALLING) {
        return false;
    }
    if (now_us() - s_last_activity_us > (int64_t)OTA_IDLE_TIMEOUT_S * 1000000LL) {
        ESP_LOGW(TAG, "session idle timeout, back to IDLE");
        if (s_handle) {
            esp_ota_abort(s_handle);
            s_handle = 0;
        }
        s_state = OTA_STATE_IDLE;
        s_session_id = 0;
        s_received_len = 0;
        return true;
    }
    return false;
}

static void touch_session(void)
{
    s_last_activity_us = now_us();
}

// ─── HEX-декодирование (payload передаётся в HEX, Rev3 §5) ───
static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static int hex_decode(const char *hex, size_t hex_len,
                      uint8_t *out, size_t out_cap, size_t *out_len)
{
    if (hex_len == 0 || hex_len % 2 != 0) return -1;
    size_t n = hex_len / 2;
    if (n > out_cap) return -1;
    for (size_t i = 0; i < n; i++) {
        int hi = hex_nibble(hex[2 * i]);
        int lo = hex_nibble(hex[2 * i + 1]);
        if (hi < 0 || lo < 0) return -1;
        out[i] = (uint8_t)((hi << 4) | lo);
    }
    *out_len = n;
    return 0;
}

// ─── OTA_GETINFO ───
void ota_cmd_get_info(char *response, size_t max_len)
{
    idle_timeout_expired();
    const esp_app_desc_t *app = esp_app_get_description();
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
    snprintf(response, max_len,
             "OTA: responder=APP state=%s session=%08lx fw=%s hw=%s "
             "running=%s slotB=%s slot_size=%lu received=%lu total=%lu "
             "max_chunk=%d last_install=%s error=%s",
             state_name(s_state),
             (unsigned long)s_session_id,
             app->version, APP_HARDWARE_VERSION,
             running ? running->label : "?",
             next ? next->label : "?",
             next ? (unsigned long)next->size : 0UL,
             (unsigned long)s_received_len,
             (unsigned long)s_total_len,
             OTA_MAX_CHUNK,
             s_last_install,
             s_state == OTA_STATE_ERROR ? s_error : "-");
}

// ─── OTA_STATUS ───
void ota_cmd_status(char *response, size_t max_len)
{
    idle_timeout_expired();
    snprintf(response, max_len,
             "OTA: state=%s session=%08lx received=%lu total=%lu next_offset=%lu error=%s",
             state_name(s_state),
             (unsigned long)s_session_id,
             (unsigned long)s_received_len,
             (unsigned long)s_total_len,
             (unsigned long)s_received_len,
             s_state == OTA_STATE_ERROR ? s_error : "-");
}

// ─── OTA_START <total_len> <crc32hex> ───
void ota_cmd_start(const char *args, char *response, size_t max_len)
{
    idle_timeout_expired();

    if (s_state == OTA_STATE_INSTALLING) {
        snprintf(response, max_len, "NACK BUSY installing");
        return;
    }
    if (s_state != OTA_STATE_IDLE && s_state != OTA_STATE_ERROR) {
        snprintf(response, max_len, "NACK BAD_STATE state=%s (OTA_ABORT first)",
                 state_name(s_state));
        return;
    }

    char total_s[16] = "", crc_s[16] = "";
    if (sscanf(args, "%15s %15s", total_s, crc_s) != 2) {
        snprintf(response, max_len, "NACK BAD_ARGS usage: OTA_START <total_len> <crc32_hex>");
        return;
    }
    errno = 0;
    char *end = NULL;
    unsigned long total = strtoul(total_s, &end, 10);
    if (errno || end == total_s || *end != '\0' || total == 0) {
        snprintf(response, max_len, "NACK BAD_ARGS total_len");
        return;
    }
    uint32_t crc = (uint32_t)strtoul(crc_s, &end, 16);
    if (errno || end == crc_s || *end != '\0') {
        snprintf(response, max_len, "NACK BAD_ARGS crc32_hex");
        return;
    }

    s_target = esp_ota_get_next_update_partition(NULL);
    if (!s_target) {
        snprintf(response, max_len, "NACK NO_SLOT no update partition");
        return;
    }
    if (total > s_target->size) {
        snprintf(response, max_len, "NACK NO_SPACE total=%lu slot=%lu",
                 total, (unsigned long)s_target->size);
        return;
    }

    esp_err_t err = esp_ota_begin(s_target, total, &s_handle);
    if (err != ESP_OK) {
        s_handle = 0;
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
        snprintf(response, max_len, "NACK INTERNAL %s", esp_err_to_name(err));
        return;
    }

    s_state = OTA_STATE_RECEIVING;
    s_session_id = esp_random();
    s_total_len = (uint32_t)total;
    s_expected_crc32 = crc;
    s_received_len = 0;
    s_error[0] = '\0';
    touch_session();

    snprintf(response, max_len, "OK session=%08lx next_offset=0 chunk=%d",
             (unsigned long)s_session_id, OTA_MAX_CHUNK);
}

// ─── OTA_DATA <offset> <len> <crc16hex> <hex payload> ───
void ota_cmd_data(const char *args, char *response, size_t max_len)
{
    idle_timeout_expired();

    if (s_state == OTA_STATE_IDLE) {
        snprintf(response, max_len, "NACK BAD_SESSION no session (OTA_START first)");
        return;
    }
    if (s_state != OTA_STATE_RECEIVING) {
        snprintf(response, max_len, "NACK BAD_STATE state=%s", state_name(s_state));
        return;
    }

    char offset_s[16] = "", len_s[16] = "", crc_s[8] = "";
    size_t args_used = 0;
    if (sscanf(args, "%15s %15s %7s %zn", offset_s, len_s, crc_s, &args_used) != 3 ||
        args[args_used] == '\0') {
        snprintf(response, max_len,
                 "NACK BAD_ARGS usage: OTA_DATA <offset> <len> <crc16_hex> <hex>");
        return;
    }
    const char *hex = args + args_used + 1;

    errno = 0;
    char *end = NULL;
    unsigned long offset = strtoul(offset_s, &end, 10);
    if (errno || end == offset_s || *end != '\0') {
        snprintf(response, max_len, "NACK BAD_ARGS offset");
        return;
    }
    unsigned long declared = strtoul(len_s, &end, 10);
    if (errno || end == len_s || *end != '\0' || declared == 0) {
        snprintf(response, max_len, "NACK BAD_ARGS len");  // len = 0 недопустим (Rev3 §5)
        return;
    }

    // Дубликат: точное повторение уже принятого диапазона (Rev3 §5).
    if (offset + declared <= s_received_len) {
        snprintf(response, max_len, "NACK DUPLICATE expected_offset=%lu",
                 (unsigned long)s_received_len);
        return;
    }
    if (offset != s_received_len) {
        snprintf(response, max_len, "NACK OUT_OF_ORDER expected_offset=%lu",
                 (unsigned long)s_received_len);
        return;
    }
    if (offset + declared > s_total_len) {
        snprintf(response, max_len, "NACK INVALID_RANGE total=%lu", (unsigned long)s_total_len);
        return;
    }
    if (declared > OTA_MAX_CHUNK) {
        snprintf(response, max_len, "NACK TOO_LARGE chunk=%d", OTA_MAX_CHUNK);
        return;
    }

    static uint8_t chunk[OTA_MAX_CHUNK];
    size_t decoded = 0;
    if (hex_decode(hex, strlen(hex), chunk, sizeof(chunk), &decoded) != 0 ||
        decoded != (size_t)declared) {
        snprintf(response, max_len, "NACK BAD_ARGS hex payload");
        return;
    }

    // CRC16 по декодированным байтам (Rev3 §5).
    uint16_t crc_given = (uint16_t)strtoul(crc_s, &end, 16);
    if (errno || end == crc_s || *end != '\0') {
        snprintf(response, max_len, "NACK BAD_ARGS crc16_hex");
        return;
    }
    uint16_t crc_calc = ota_crc16(chunk, decoded);
    if (crc_calc != crc_given) {
        snprintf(response, max_len, "NACK BAD_CRC crc=%04x expected_offset=%lu",
                 crc_calc, (unsigned long)s_received_len);
        return;
    }

    esp_err_t err = esp_ota_write(s_handle, chunk, decoded);
    if (err != ESP_OK) {
        s_state = OTA_STATE_ERROR;
        strlcpy(s_error, "INTERNAL", sizeof(s_error));
        ESP_LOGE(TAG, "esp_ota_write failed: %s", esp_err_to_name(err));
        snprintf(response, max_len, "NACK INTERNAL %s", esp_err_to_name(err));
        return;
    }

    s_received_len += (uint32_t)decoded;
    touch_session();
    snprintf(response, max_len, "OK offset=%lu next_offset=%lu",
             offset, (unsigned long)s_received_len);
}

// ─── OTA_VERIFY: esp_ota_end + CRC32 по чтению из B (Rev3 §7, §12) ───
void ota_cmd_verify(char *response, size_t max_len)
{
    idle_timeout_expired();

    if (s_state != OTA_STATE_RECEIVING) {
        snprintf(response, max_len, "NACK BAD_STATE state=%s", state_name(s_state));
        return;
    }
    if (s_received_len != s_total_len) {
        snprintf(response, max_len, "NACK NOT_COMPLETE next_offset=%lu total=%lu",
                 (unsigned long)s_received_len, (unsigned long)s_total_len);
        return;
    }

    s_state = OTA_STATE_VERIFYING;

    esp_err_t err = esp_ota_end(s_handle);
    s_handle = 0;
    if (err != ESP_OK) {
        s_state = OTA_STATE_ERROR;
        strlcpy(s_error, "VERIFY_FAIL", sizeof(s_error));
        save_last_install("FAILED");
        ESP_LOGE(TAG, "esp_ota_end failed: %s", esp_err_to_name(err));
        snprintf(response, max_len, "NACK VERIFY_FAIL %s", esp_err_to_name(err));
        return;
    }

    // CRC32 по фактически записанному: чтение слота B из flash блоками.
    static uint8_t buf[1024];
    uint32_t crc_calc = 0;
    bool read_ok = true;
    for (uint32_t off = 0; off < s_total_len; off += sizeof(buf)) {
        uint32_t part = s_total_len - off;
        if (part > sizeof(buf)) part = sizeof(buf);
        if (esp_partition_read(s_target, off, buf, part) != ESP_OK) {
            read_ok = false;
            break;
        }
        crc_calc = crc32_step(crc_calc, buf, part);
    }
    if (!read_ok) {
        s_state = OTA_STATE_ERROR;
        strlcpy(s_error, "VERIFY_FAIL", sizeof(s_error));
        save_last_install("FAILED");
        snprintf(response, max_len, "NACK VERIFY_FAIL read_back");
        return;
    }
    if (crc_calc != s_expected_crc32) {
        s_state = OTA_STATE_ERROR;
        strlcpy(s_error, "VERIFY_FAIL", sizeof(s_error));
        save_last_install("FAILED");
        ESP_LOGE(TAG, "CRC32 mismatch: calc=%08lx expected=%08lx",
                 (unsigned long)crc_calc, (unsigned long)s_expected_crc32);
        snprintf(response, max_len, "NACK VERIFY_FAIL crc32=%08lx expected=%08lx",
                 (unsigned long)crc_calc, (unsigned long)s_expected_crc32);
        return;
    }

    // Версия нового образа из заголовка приложения (esp_app_format).
    esp_app_desc_t desc;
    bool have_desc = esp_ota_get_partition_description(s_target, &desc) == ESP_OK;
    s_state = OTA_STATE_READY;
    snprintf(response, max_len, "OK READY fw=%s crc32=%08lx",
             have_desc ? desc.version : "?", (unsigned long)crc_calc);
}

// ─── OTA_INSTALL: set_boot_partition + ребут (Rev3 §7) ───
void ota_cmd_install(char *response, size_t max_len)
{
    idle_timeout_expired();

    if (s_state == OTA_STATE_INSTALLING) {
        snprintf(response, max_len, "NACK BUSY installing");
        return;
    }
    if (s_state != OTA_STATE_READY) {
        snprintf(response, max_len, "NACK BAD_STATE state=%s (OTA_VERIFY first)",
                 state_name(s_state));
        return;
    }

    esp_err_t err = esp_ota_set_boot_partition(s_target);
    if (err != ESP_OK) {
        s_state = OTA_STATE_ERROR;
        strlcpy(s_error, "INTERNAL", sizeof(s_error));
        save_last_install("FAILED");
        ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
        snprintf(response, max_len, "NACK INTERNAL %s", esp_err_to_name(err));
        return;
    }

    save_last_install("OK");
    s_state = OTA_STATE_INSTALLING;
    snprintf(response, max_len, "OK INSTALLING reboot");

    // Дать вызвавшей задаче отправить ответ, затем ребут.
    vTaskDelay(pdMS_TO_TICKS(OTA_REBOOT_DELAY_MS));
    esp_restart();
}

// ─── OTA_ABORT ───
void ota_cmd_abort(char *response, size_t max_len)
{
    idle_timeout_expired();

    if (s_state == OTA_STATE_INSTALLING) {
        snprintf(response, max_len, "NACK BAD_STATE installing");
        return;
    }
    if (s_state == OTA_STATE_IDLE) {
        snprintf(response, max_len, "OK IDLE");
        return;
    }
    if (s_handle) {
        esp_ota_abort(s_handle);
        s_handle = 0;
    }
    s_state = OTA_STATE_IDLE;
    s_session_id = 0;
    s_received_len = 0;
    s_error[0] = '\0';
    snprintf(response, max_len, "OK IDLE");
}
