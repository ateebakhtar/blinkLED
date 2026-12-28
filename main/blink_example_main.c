#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs_flash.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

/* Connections from the MAX7219 module's IN header to the ESP32. */
#define MATRIX_MOSI_GPIO 23  // DIN
#define MATRIX_CLK_GPIO  18  // CLK
#define MATRIX_CS_GPIO    5   // CS

#define MATRIX_MODULES    4
#define MATRIX_HEIGHT     8
#define MATRIX_BRIGHTNESS 1   // 0 (dim) to 15 (bright)
#define MAX_TEXT_CHARS    64
#define SCROLL_DELAY_MS   100
#define STATIC_HOLD_MS    2000
#define MESSAGE_GAP_MS    300
#define MESSAGE_REPEAT_COUNT 2
#define DISPLAY_QUEUE_LENGTH 16
#define DISPLAY_TEXT      "BLE READY"
#define DISPLAY_TASK_STACK_SIZE  3072
#define BLE_DEVICE_NAME   "PixelDisplay"

/* MAX7219 register addresses. */
#define MAX7219_REG_DECODE_MODE  0x09
#define MAX7219_REG_INTENSITY    0x0A
#define MAX7219_REG_SCAN_LIMIT   0x0B
#define MAX7219_REG_SHUTDOWN     0x0C
#define MAX7219_REG_DISPLAY_TEST 0x0F

static const char *TAG = "matrix";
static spi_device_handle_t matrix_spi;
static QueueHandle_t display_message_queue;
static uint8_t ble_address_type;

/* Nordic UART Service UUIDs: service and phone-to-display (RX) characteristic. */
static const ble_uuid128_t ble_service_uuid =
    BLE_UUID128_INIT(0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
                     0x93, 0xf3, 0xa3, 0xb5, 0x01, 0x00, 0x40, 0x6e);
static const ble_uuid128_t ble_text_characteristic_uuid =
    BLE_UUID128_INIT(0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
                     0x93, 0xf3, 0xa3, 0xb5, 0x02, 0x00, 0x40, 0x6e);

typedef struct {
    char text[MAX_TEXT_CHARS + 1];
} display_message_t;

typedef struct {
    char character;
    uint8_t rows[MATRIX_HEIGHT];
} glyph_t;

/* Seven-pixel-tall glyphs. Bit 7 is the leftmost pixel. */
static const glyph_t font[] = {
    {'A', {0x7C, 0x82, 0x82, 0xFE, 0x82, 0x82, 0x82, 0x00}},
    {'B', {0xFC, 0x82, 0x82, 0xFC, 0x82, 0x82, 0xFC, 0x00}},
    {'C', {0x7C, 0x82, 0x80, 0x80, 0x80, 0x82, 0x7C, 0x00}},
    {'D', {0xFC, 0x82, 0x82, 0x82, 0x82, 0x82, 0xFC, 0x00}},
    {'E', {0xFE, 0x80, 0x80, 0xFC, 0x80, 0x80, 0xFE, 0x00}},
    {'F', {0xFE, 0x80, 0x80, 0xFC, 0x80, 0x80, 0x80, 0x00}},
    {'G', {0x7C, 0x82, 0x80, 0x8E, 0x82, 0x82, 0x7C, 0x00}},
    {'H', {0x82, 0x82, 0x82, 0xFE, 0x82, 0x82, 0x82, 0x00}},
    {'I', {0xFE, 0x10, 0x10, 0x10, 0x10, 0x10, 0xFE, 0x00}},
    {'J', {0x0E, 0x02, 0x02, 0x02, 0x82, 0x82, 0x7C, 0x00}},
    {'K', {0x84, 0x88, 0x90, 0xE0, 0x90, 0x88, 0x84, 0x00}},
    {'L', {0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0xFE, 0x00}},
    {'M', {0x82, 0xC6, 0xAA, 0x92, 0x82, 0x82, 0x82, 0x00}},
    {'N', {0xC2, 0xA2, 0x92, 0x8A, 0x86, 0x82, 0x82, 0x00}},
    {'O', {0x7C, 0x82, 0x82, 0x82, 0x82, 0x82, 0x7C, 0x00}},
    {'P', {0xFC, 0x82, 0x82, 0xFC, 0x80, 0x80, 0x80, 0x00}},
    {'Q', {0x7C, 0x82, 0x82, 0x82, 0x8A, 0x84, 0x7A, 0x00}},
    {'R', {0xFC, 0x82, 0x82, 0xFC, 0x88, 0x84, 0x82, 0x00}},
    {'S', {0x7E, 0x80, 0x80, 0x7C, 0x02, 0x02, 0xFC, 0x00}},
    {'T', {0xFE, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x00}},
    {'U', {0x82, 0x82, 0x82, 0x82, 0x82, 0x82, 0x7C, 0x00}},
    {'V', {0x82, 0x82, 0x82, 0x82, 0x44, 0x28, 0x10, 0x00}},
    {'W', {0x82, 0x82, 0x82, 0x92, 0xAA, 0xC6, 0x82, 0x00}},
    {'X', {0x82, 0x44, 0x28, 0x10, 0x28, 0x44, 0x82, 0x00}},
    {'Y', {0x82, 0x44, 0x28, 0x10, 0x10, 0x10, 0x10, 0x00}},
    {'Z', {0xFE, 0x04, 0x08, 0x10, 0x20, 0x40, 0xFE, 0x00}},
    {'0', {0x7C, 0x86, 0x8A, 0x92, 0xA2, 0xC2, 0x7C, 0x00}},
    {'1', {0x10, 0x30, 0x50, 0x10, 0x10, 0x10, 0x7C, 0x00}},
    {'2', {0x7C, 0x82, 0x02, 0x0C, 0x30, 0x40, 0xFE, 0x00}},
    {'3', {0xFC, 0x02, 0x02, 0x3C, 0x02, 0x02, 0xFC, 0x00}},
    {'4', {0x0C, 0x14, 0x24, 0x44, 0xFE, 0x04, 0x04, 0x00}},
    {'5', {0xFE, 0x80, 0x80, 0xFC, 0x02, 0x02, 0xFC, 0x00}},
    {'6', {0x7C, 0x80, 0x80, 0xFC, 0x82, 0x82, 0x7C, 0x00}},
    {'7', {0xFE, 0x02, 0x04, 0x08, 0x10, 0x20, 0x20, 0x00}},
    {'8', {0x7C, 0x82, 0x82, 0x7C, 0x82, 0x82, 0x7C, 0x00}},
    {'9', {0x7C, 0x82, 0x82, 0x7E, 0x02, 0x02, 0x7C, 0x00}},
    {'!', {0x18, 0x18, 0x18, 0x18, 0x18, 0x00, 0x18, 0x00}},
    {'"', {0x66, 0x66, 0x44, 0x00, 0x00, 0x00, 0x00, 0x00}},
    {'#', {0x24, 0x24, 0x7E, 0x24, 0x7E, 0x24, 0x24, 0x00}},
    {'$', {0x10, 0x7C, 0x90, 0x7C, 0x12, 0x7C, 0x10, 0x00}},
    {'%', {0xC2, 0xC4, 0x08, 0x10, 0x20, 0x46, 0x86, 0x00}},
    {'&', {0x70, 0x88, 0x90, 0x60, 0x92, 0x8C, 0x72, 0x00}},
    {'\'', {0x18, 0x18, 0x10, 0x20, 0x00, 0x00, 0x00, 0x00}},
    {'(', {0x0C, 0x10, 0x20, 0x20, 0x20, 0x10, 0x0C, 0x00}},
    {')', {0x60, 0x10, 0x08, 0x08, 0x08, 0x10, 0x60, 0x00}},
    {'*', {0x00, 0x44, 0x28, 0xFE, 0x28, 0x44, 0x00, 0x00}},
    {'+', {0x00, 0x10, 0x10, 0x7C, 0x10, 0x10, 0x00, 0x00}},
    {',', {0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x10}},
    {'-', {0x00, 0x00, 0x00, 0x7E, 0x00, 0x00, 0x00, 0x00}},
    {'.', {0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x00}},
    {'/', {0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x00}},
    {':', {0x00, 0x18, 0x18, 0x00, 0x18, 0x18, 0x00, 0x00}},
    {';', {0x00, 0x18, 0x18, 0x00, 0x18, 0x18, 0x10, 0x20}},
    {'<', {0x00, 0x0C, 0x30, 0xC0, 0x30, 0x0C, 0x00, 0x00}},
    {'=', {0x00, 0x00, 0x7E, 0x00, 0x7E, 0x00, 0x00, 0x00}},
    {'>', {0x00, 0xC0, 0x30, 0x0C, 0x30, 0xC0, 0x00, 0x00}},
    {'?', {0x7C, 0x82, 0x02, 0x0C, 0x10, 0x00, 0x10, 0x00}},
    {'@', {0x7C, 0x82, 0x9E, 0xAA, 0x9E, 0x80, 0x7C, 0x00}},
    {'^', {0x10, 0x28, 0x44, 0x82, 0x00, 0x00, 0x00, 0x00}},
    {'_', {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFE, 0x00}},
    {' ', {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
};

/* Send one register value to each chained MAX7219 chip. */
static void max7219_write(uint8_t reg, const uint8_t values[MATRIX_MODULES])
{
    uint8_t tx[MATRIX_MODULES * 2];

    /* The first bytes shifted in travel to the farthest module. */
    for (int slot = 0; slot < MATRIX_MODULES; slot++) {
        int module = MATRIX_MODULES - 1 - slot;
        tx[slot * 2] = reg;
        tx[slot * 2 + 1] = values[module];
    }

    spi_transaction_t transaction = {
        .length = sizeof(tx) * 8,
        .tx_buffer = tx,
    };
    ESP_ERROR_CHECK(spi_device_polling_transmit(matrix_spi, &transaction));
}

static void max7219_write_all(uint8_t reg, uint8_t value)
{
    uint8_t values[MATRIX_MODULES];
    memset(values, value, sizeof(values));
    max7219_write(reg, values);
}

static const uint8_t *find_glyph(char character)
{
    const uint8_t *fallback = font[0].rows;

    if (character >= 'a' && character <= 'z') {
        character = (char)(character - 'a' + 'A');
    }

    for (size_t i = 0; i < sizeof(font) / sizeof(font[0]); i++) {
        if (font[i].character == '?') {
            fallback = font[i].rows;
        }
        if (font[i].character == character) {
            return font[i].rows;
        }
    }

    /* Unsupported characters are displayed as a question mark. */
    return fallback;
}

static void draw_text_window(const char *text, size_t length, size_t offset)
{
    size_t text_width = length * 8;
    size_t animation_width = text_width + MATRIX_MODULES * 8;

    for (int row = 0; row < MATRIX_HEIGHT; row++) {
        uint8_t visible_rows[MATRIX_MODULES] = {0};
        uint8_t chain_rows[MATRIX_MODULES];

        for (int screen_x = 0; screen_x < MATRIX_MODULES * 8; screen_x++) {
            size_t text_x = (offset + (size_t)screen_x) % animation_width;
            size_t character = text_x / 8;
            int glyph_x = (int)(text_x % 8);

            if (text_x < text_width && character < length &&
                (find_glyph(text[character])[row] & (0x80U >> glyph_x))) {
                visible_rows[screen_x / 8] |= (uint8_t)(0x80U >> (screen_x % 8));
            }
        }

        for (int module = 0; module < MATRIX_MODULES; module++) {
            /* This board's visible modules run opposite to its data-chain order. */
            chain_rows[module] = visible_rows[MATRIX_MODULES - 1 - module];
        }

        /* MAX7219 digit registers 1 through 8 represent the eight rows. */
        max7219_write((uint8_t)(row + 1), chain_rows);
    }
}

/* Add a complete message to the ordered display queue. */
static esp_err_t queue_display_text(const char *text)
{
    if (text == NULL || display_message_queue == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t length = strnlen(text, MAX_TEXT_CHARS + 1);
    if (length > MAX_TEXT_CHARS) {
        ESP_LOGE(TAG, "Text is too long; maximum is %d characters", MAX_TEXT_CHARS);
        return ESP_ERR_INVALID_SIZE;
    }

    display_message_t message = {0};
    memcpy(message.text, text, length);
    message.text[length] = '\0';

    return xQueueSend(display_message_queue, &message, 0) == pdPASS
               ? ESP_OK
               : ESP_ERR_NO_MEM;
}

static void clear_display(void)
{
    draw_text_window("", 0, 0);
}

static void display_task(void *argument)
{
    (void)argument;

    display_message_t message;

    while (true) {
        if (xQueueReceive(display_message_queue, &message, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        size_t length = strnlen(message.text, MAX_TEXT_CHARS);
        bool should_scroll = length > MATRIX_MODULES;
        size_t animation_width = length * 8 + MATRIX_MODULES * 8;

        ESP_LOGI(TAG, "Displaying twice: %s", message.text);

        for (int repeat = 0; repeat < MESSAGE_REPEAT_COUNT; repeat++) {
            if (should_scroll) {
                for (size_t offset = 0; offset < animation_width; offset++) {
                    draw_text_window(message.text, length, offset);
                    vTaskDelay(pdMS_TO_TICKS(SCROLL_DELAY_MS));
                }
            } else {
                draw_text_window(message.text, length, 0);
                vTaskDelay(pdMS_TO_TICKS(STATIC_HOLD_MS));
                clear_display();
                if (repeat + 1 < MESSAGE_REPEAT_COUNT) {
                    vTaskDelay(pdMS_TO_TICKS(MESSAGE_GAP_MS));
                }
            }
        }

        clear_display();
        vTaskDelay(pdMS_TO_TICKS(MESSAGE_GAP_MS));
        ESP_LOGI(TAG, "Finished message: %s", message.text);
    }
}

static int ble_text_access(uint16_t connection_handle, uint16_t attribute_handle,
                           struct ble_gatt_access_ctxt *context, void *argument)
{
    (void)connection_handle;
    (void)attribute_handle;
    (void)argument;

    if (context->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }

    uint16_t length = OS_MBUF_PKTLEN(context->om);
    if (length > MAX_TEXT_CHARS) {
        ESP_LOGW(TAG, "Rejected BLE text with length %u", length);
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }

    char text[MAX_TEXT_CHARS + 1] = {0};
    int result = ble_hs_mbuf_to_flat(context->om, text, MAX_TEXT_CHARS,
                                     &length);
    if (result != 0) {
        ESP_LOGE(TAG, "Could not read BLE text; rc=%d", result);
        return BLE_ATT_ERR_UNLIKELY;
    }

    /* Tolerate text clients that append a line ending. */
    while (length > 0 && (text[length - 1] == '\n' || text[length - 1] == '\r')) {
        length--;
    }
    text[length] = '\0';

    if (queue_display_text(text) != ESP_OK) {
        ESP_LOGW(TAG, "Display queue is full; rejecting BLE message");
        return BLE_ATT_ERR_INSUFFICIENT_RES;
    }

    ESP_LOGI(TAG, "Queued BLE text (%u waiting): %s",
             (unsigned int)uxQueueMessagesWaiting(display_message_queue), text);
    return 0;
}

static const struct ble_gatt_svc_def ble_services[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &ble_service_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &ble_text_characteristic_uuid.u,
                .access_cb = ble_text_access,
                /* Acknowledged writes let the app retry if the queue is full. */
                .flags = BLE_GATT_CHR_F_WRITE,
            },
            {0},
        },
    },
    {0},
};

static void ble_advertise(void);

static int ble_gap_event(struct ble_gap_event *event, void *argument)
{
    (void)argument;

    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            ESP_LOGI(TAG, "BLE client connected");
        } else {
            ESP_LOGW(TAG, "BLE connection failed; status=%d",
                     event->connect.status);
            ble_advertise();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "BLE client disconnected; reason=%d",
                 event->disconnect.reason);
        ble_advertise();
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        ble_advertise();
        return 0;

    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(TAG, "BLE MTU updated to %u", event->mtu.value);
        return 0;

    default:
        return 0;
    }
}

static void ble_advertise(void)
{
    struct ble_hs_adv_fields advertisement = {0};
    advertisement.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    advertisement.uuids128 = (ble_uuid128_t *)&ble_service_uuid;
    advertisement.num_uuids128 = 1;
    advertisement.uuids128_is_complete = 1;

    int result = ble_gap_adv_set_fields(&advertisement);
    if (result != 0) {
        ESP_LOGE(TAG, "Could not set BLE advertisement; rc=%d", result);
        return;
    }

    const char *device_name = ble_svc_gap_device_name();
    struct ble_hs_adv_fields scan_response = {0};
    scan_response.name = (uint8_t *)device_name;
    scan_response.name_len = strlen(device_name);
    scan_response.name_is_complete = 1;

    result = ble_gap_adv_rsp_set_fields(&scan_response);
    if (result != 0) {
        ESP_LOGE(TAG, "Could not set BLE scan response; rc=%d", result);
        return;
    }

    struct ble_gap_adv_params parameters = {0};
    parameters.conn_mode = BLE_GAP_CONN_MODE_UND;
    parameters.disc_mode = BLE_GAP_DISC_MODE_GEN;

    result = ble_gap_adv_start(ble_address_type, NULL, BLE_HS_FOREVER,
                               &parameters, ble_gap_event, NULL);
    if (result != 0) {
        ESP_LOGE(TAG, "Could not start BLE advertising; rc=%d", result);
        return;
    }

    ESP_LOGI(TAG, "BLE advertising as %s", BLE_DEVICE_NAME);
}

static void ble_on_reset(int reason)
{
    ESP_LOGE(TAG, "BLE host reset; reason=%d", reason);
}

static void ble_on_sync(void)
{
    int result = ble_hs_util_ensure_addr(0);
    if (result != 0) {
        ESP_LOGE(TAG, "BLE address unavailable; rc=%d", result);
        return;
    }

    result = ble_hs_id_infer_auto(0, &ble_address_type);
    if (result != 0) {
        ESP_LOGE(TAG, "Could not determine BLE address type; rc=%d", result);
        return;
    }

    ble_advertise();
}

static void ble_host_task(void *argument)
{
    (void)argument;
    ESP_LOGI(TAG, "BLE host task started");
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static esp_err_t configure_ble(void)
{
    esp_err_t error = nvs_flash_init();
    if (error != ESP_OK) {
        ESP_LOGE(TAG, "Could not initialize NVS: %s", esp_err_to_name(error));
        return error;
    }

    error = nimble_port_init();
    if (error != ESP_OK) {
        ESP_LOGE(TAG, "Could not initialize NimBLE: %s", esp_err_to_name(error));
        return error;
    }

    ble_hs_cfg.reset_cb = ble_on_reset;
    ble_hs_cfg.sync_cb = ble_on_sync;

    ble_svc_gap_init();
    ble_svc_gatt_init();

    int result = ble_gatts_count_cfg(ble_services);
    if (result == 0) {
        result = ble_gatts_add_svcs(ble_services);
    }
    if (result != 0) {
        ESP_LOGE(TAG, "Could not register BLE service; rc=%d", result);
        return ESP_FAIL;
    }

    result = ble_svc_gap_device_name_set(BLE_DEVICE_NAME);
    if (result != 0) {
        ESP_LOGE(TAG, "Could not set BLE device name; rc=%d", result);
        return ESP_FAIL;
    }

    nimble_port_freertos_init(ble_host_task);
    return ESP_OK;
}

static void configure_matrix(void)
{
    spi_bus_config_t bus_config = {
        .mosi_io_num = MATRIX_MOSI_GPIO,
        .miso_io_num = -1,
        .sclk_io_num = MATRIX_CLK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = MATRIX_MODULES * 2,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus_config, SPI_DMA_DISABLED));

    spi_device_interface_config_t device_config = {
        .clock_speed_hz = 1000 * 1000,
        .mode = 0,
        .spics_io_num = MATRIX_CS_GPIO,
        .queue_size = 1,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &device_config, &matrix_spi));

    max7219_write_all(MAX7219_REG_DISPLAY_TEST, 0);
    max7219_write_all(MAX7219_REG_DECODE_MODE, 0);
    max7219_write_all(MAX7219_REG_SCAN_LIMIT, 7);
    max7219_write_all(MAX7219_REG_INTENSITY, MATRIX_BRIGHTNESS);
    max7219_write_all(MAX7219_REG_SHUTDOWN, 1);

    /* Clear all eight rows before drawing the message. */
    for (uint8_t row = 1; row <= MATRIX_HEIGHT; row++) {
        max7219_write_all(row, 0);
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting 32x8 MAX7219 matrix");
    configure_matrix();

    display_message_queue = xQueueCreate(DISPLAY_QUEUE_LENGTH,
                                         sizeof(display_message_t));
    if (display_message_queue == NULL) {
        ESP_LOGE(TAG, "Could not create display message queue");
        return;
    }

    ESP_ERROR_CHECK(queue_display_text(DISPLAY_TEXT));

    if (xTaskCreate(display_task, "display_task", DISPLAY_TASK_STACK_SIZE, NULL,
                    5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Could not create display task");
        return;
    }

    ESP_ERROR_CHECK(configure_ble());
}
