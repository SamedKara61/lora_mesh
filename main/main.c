// LoRa <-> BLE mesh relay, native ESP-IDF (no Arduino).
// FreeRTOS task/queue architecture: see chat history for the diagram.
#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_random.h"
#include "nvs_flash.h"

#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_https_ota.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "esp_ota_ops.h"

#include "sx127x.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "lora_mesh";

// ---- ESP32-C3 pinleri ----
#define PIN_SCK   6
#define PIN_MISO  2
#define PIN_MOSI  7
#define PIN_SS    10
#define PIN_RST   5
// DIO0 kullanilmiyor (polling ile calisiyoruz)

#define LORA_FREQ_HZ   868000000L
#define DEVICE_NAME    "SMB-1999CAND"

// NOT: "FF" broadcast icin ayrildi, cihaz ID'sini ondan ayri tutuyoruz
static const char *cihazID = "01";

#define MAX_PAYLOAD 200

typedef struct {
    char hedefID[4];
    char kaynakID[4];
    char msgId[9];
    uint8_t ttl;
    char payload[MAX_PAYLOAD];
} lora_packet_t;

typedef struct {
    char payload[MAX_PAYLOAD];
    size_t len;
} ble_msg_t;

static sx127x_t lora;
static QueueHandle_t bleToLoraQueue;
static QueueHandle_t loraToBleQueue;
static QueueHandle_t ackQueue;
static SemaphoreHandle_t spiMutex;

static volatile bool bleConnected = false;
static uint16_t bleConnHandle = 0;
static uint16_t notifyValHandle = 0;

#define SEEN_CACHE_SIZE 20
static char seenIds[SEEN_CACHE_SIZE][9];
static int seenIdx = 0;

static bool alreadySeen(const char *msgId)
{
    for (int i = 0; i < SEEN_CACHE_SIZE; i++) {
        if (strncmp(seenIds[i], msgId, 8) == 0) return true;
    }
    return false;
}
static void rememberId(const char *msgId)
{
    strncpy(seenIds[seenIdx], msgId, 8);
    seenIds[seenIdx][8] = '\0';
    seenIdx = (seenIdx + 1) % SEEN_CACHE_SIZE;
}
static void genMsgId(char *out9)
{
    snprintf(out9, 9, "%04X%04X", (unsigned)(esp_random() & 0xFFFF), (unsigned)(esp_random() & 0xFFFF));
}

// "PKT:hedef:kaynak:msgId:ttl:payload"
static int serialize(const lora_packet_t *p, char *out, size_t outSize)
{
    return snprintf(out, outSize, "PKT:%s:%s:%s:%u:%s",
                     p->hedefID, p->kaynakID, p->msgId, p->ttl, p->payload);
}

// Format: "PKT:hedef:kaynak:msgId:ttl:payload" (5 alan + payload)
static bool parsePkt5(const char *raw, size_t rawLen, lora_packet_t *out)
{
    if (rawLen < 4 || strncmp(raw, "PKT:", 4) != 0) return false;

    const char *p = raw + 4;
    const char *end = raw + rawLen;
    const char *fieldStart[4];
    size_t fieldLen[4];

    for (int i = 0; i < 4; i++) {
        const char *colon = (i < 3) ? memchr(p, ':', end - p) : end;
        if (!colon) return false;
        fieldStart[i] = p;
        fieldLen[i] = colon - p;
        p = colon + 1;
    }
    const char *payloadStart = p;
    size_t payloadLen = end - p;

    memset(out, 0, sizeof(*out));
    size_t l;
    l = fieldLen[0] < 3 ? fieldLen[0] : 3; memcpy(out->hedefID, fieldStart[0], l);
    l = fieldLen[1] < 3 ? fieldLen[1] : 3; memcpy(out->kaynakID, fieldStart[1], l);
    l = fieldLen[2] < 8 ? fieldLen[2] : 8; memcpy(out->msgId, fieldStart[2], l);

    char ttlBuf[8] = {0};
    l = fieldLen[3] < 7 ? fieldLen[3] : 7; memcpy(ttlBuf, fieldStart[3], l);
    out->ttl = (uint8_t)atoi(ttlBuf);

    l = payloadLen < MAX_PAYLOAD - 1 ? payloadLen : MAX_PAYLOAD - 1;
    memcpy(out->payload, payloadStart, l);
    return true;
}

// ================= TASK: LoRa RX + mesh yonlendirme =================
static void loraRxTask(void *arg)
{
    uint8_t buf[MAX_PAYLOAD];
    for (;;) {
        int len = 0;
        bool got = false;

        if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            int packetSize = sx127x_parse_packet(&lora);
            if (packetSize > 0) {
                while (sx127x_available(&lora) && len < (int)sizeof(buf) - 1) {
                    buf[len++] = (uint8_t)sx127x_read(&lora);
                }
                got = true;
            }
            xSemaphoreGive(spiMutex);
        }

        if (got) {
            buf[len] = '\0';
            if (len >= 4 && memcmp(buf, "ACK:", 4) == 0) {
                char ackId[9] = {0};
                int l = len - 4 < 8 ? len - 4 : 8;
                memcpy(ackId, buf + 4, l);
                xQueueSend(ackQueue, ackId, 0);
            } else {
                lora_packet_t pkt;
                if (parsePkt5((char *)buf, len, &pkt) && !alreadySeen(pkt.msgId)) {
                    rememberId(pkt.msgId);
                    bool forMe = (strcmp(pkt.hedefID, cihazID) == 0) || (strcmp(pkt.hedefID, "FF") == 0);

                    if (forMe) {
                        char ack[16];
                        int ackLen = snprintf(ack, sizeof(ack), "ACK:%s", pkt.msgId);
                        if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                            sx127x_begin_packet(&lora);
                            sx127x_write(&lora, (uint8_t *)ack, ackLen);
                            sx127x_end_packet(&lora);
                            xSemaphoreGive(spiMutex);
                        }
                        ble_msg_t out = {0};
                        strncpy(out.payload, pkt.payload, MAX_PAYLOAD - 1);
                        out.len = strlen(out.payload);
                        xQueueSend(loraToBleQueue, &out, 0);
                    }

                    if (!forMe && pkt.ttl > 0) {
                        pkt.ttl--;
                        char rebroadcast[64 + MAX_PAYLOAD];
                        int rlen = serialize(&pkt, rebroadcast, sizeof(rebroadcast));
                        if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                            sx127x_begin_packet(&lora);
                            sx127x_write(&lora, (uint8_t *)rebroadcast, rlen);
                            sx127x_end_packet(&lora);
                            xSemaphoreGive(spiMutex);
                        }
                    }
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ================= TASK: LoRa TX + ACK bekleme/retry =================
static void loraTxTask(void *arg)
{
    ble_msg_t incoming;
    for (;;) {
        if (xQueueReceive(bleToLoraQueue, &incoming, portMAX_DELAY) == pdTRUE) {
            lora_packet_t pkt = {0};
            strncpy(pkt.hedefID, "FF", 3);
            strncpy(pkt.kaynakID, cihazID, 3);
            genMsgId(pkt.msgId);
            pkt.ttl = 3;
            strncpy(pkt.payload, incoming.payload, MAX_PAYLOAD - 1);

            char raw[64 + MAX_PAYLOAD];
            int rawLen = serialize(&pkt, raw, sizeof(raw));

            bool acked = false;
            for (int attempt = 0; attempt < 3 && !acked; attempt++) {
                if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
                    sx127x_begin_packet(&lora);
                    sx127x_write(&lora, (uint8_t *)raw, rawLen);
                    sx127x_end_packet(&lora);
                    xSemaphoreGive(spiMutex);
                }
                char ackId[9];
                TickType_t start = xTaskGetTickCount();
                while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(1500)) {
                    if (xQueueReceive(ackQueue, ackId, pdMS_TO_TICKS(100)) == pdTRUE &&
                        strncmp(ackId, pkt.msgId, 8) == 0) {
                        acked = true;
                        break;
                    }
                }
            }
            if (!acked) {
                ESP_LOGW(TAG, "ACK alinamadi: %s", pkt.msgId);
            }
        }
    }
}

// ================= TASK: LoRa baglanti izleme =================
static void loraWatchdogTask(void *arg)
{
    static bool linkUp = true;
    for (;;) {
        bool up = linkUp;
        if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            up = sx127x_is_connected(&lora);
            xSemaphoreGive(spiMutex);
        }
        if (!up && linkUp) {
            ESP_LOGW(TAG, "LoRa koptu, yeniden baslatiliyor...");
            if (xSemaphoreTake(spiMutex, portMAX_DELAY) == pdTRUE) {
                sx127x_init(&lora, SPI2_HOST, PIN_SCK, PIN_MISO, PIN_MOSI, PIN_SS, PIN_RST, LORA_FREQ_HZ);
                sx127x_set_spreading_factor(&lora, 7);
                sx127x_set_signal_bandwidth(&lora, 250000);
                sx127x_set_coding_rate4(&lora, 5);
                sx127x_set_tx_power(&lora, 20);
                sx127x_set_preamble_length(&lora, 8);
                sx127x_set_sync_word(&lora, 0xAB);
                sx127x_enable_crc(&lora);
                xSemaphoreGive(spiMutex);
            }
        }
        linkUp = up;
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

// ================= TASK: WiFi + GitHub OTA guncelleme =================
// Cihazin normalde WiFi'si kapali (BLE+LoRa yeterli); sadece BLE'den
// "UPDATE" komutu geldiginde WiFi'ye baglanip GitHub Release'teki .bin'i
// indirir, basariliysa yeniden baslar.
static EventGroupHandle_t wifiEventGroup;
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1

static SemaphoreHandle_t otaTriggerSem;
static volatile bool otaInProgress = false;

static void wifiEventHandler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupSetBits(wifiEventGroup, WIFI_FAIL_BIT);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(wifiEventGroup, WIFI_CONNECTED_BIT);
    }
}

static void wifiStackInit(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifiEventHandler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifiEventHandler, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    wifiEventGroup = xEventGroupCreate();
}

static bool wifiConnectBlocking(void)
{
    wifi_config_t wifiConfig = {0};
    strncpy((char *)wifiConfig.sta.ssid, CONFIG_OTA_WIFI_SSID, sizeof(wifiConfig.sta.ssid) - 1);
    strncpy((char *)wifiConfig.sta.password, CONFIG_OTA_WIFI_PASSWORD, sizeof(wifiConfig.sta.password) - 1);

    xEventGroupClearBits(wifiEventGroup, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT);
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifiConfig));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_connect();

    EventBits_t bits = xEventGroupWaitBits(wifiEventGroup, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                            pdFALSE, pdFALSE, pdMS_TO_TICKS(15000));
    return (bits & WIFI_CONNECTED_BIT) != 0;
}

static void wifiDisconnectAndStop(void)
{
    esp_wifi_disconnect();
    esp_wifi_stop();
}

// esp_https_ota, GitHub'in TLS sertifikasinin tarih araligini dogrular;
// cihaz saati WiFi baglandiktan hemen sonra hala 1970'te oldugu icin
// SNTP ile senkronize etmeden OTA denemek "ESP_FAIL" ile basarisiz olur.
static bool syncTimeViaSntp(void)
{
    esp_sntp_config_t config = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    esp_netif_sntp_init(&config);
    esp_err_t err = esp_netif_sntp_sync_wait(pdMS_TO_TICKS(10000));
    esp_netif_sntp_deinit();
    return err == ESP_OK;
}

static void otaTask(void *arg)
{
    for (;;) {
        if (xSemaphoreTake(otaTriggerSem, portMAX_DELAY) != pdTRUE) continue;
        if (otaInProgress) continue;
        otaInProgress = true;

        if (strlen(CONFIG_OTA_WIFI_SSID) == 0) {
            ESP_LOGE(TAG, "OTA icin WiFi SSID ayarlanmamis (idf.py menuconfig -> LoRa Mesh OTA Ayarlari)");
            otaInProgress = false;
            continue;
        }

        ESP_LOGI(TAG, "OTA guncelleme baslatiliyor, WiFi'ye baglaniliyor...");
        if (!wifiConnectBlocking()) {
            ESP_LOGE(TAG, "WiFi baglantisi kurulamadi, OTA iptal edildi");
            wifiDisconnectAndStop();
            otaInProgress = false;
            continue;
        }

        ESP_LOGI(TAG, "WiFi baglandi, saat senkronize ediliyor (SNTP)...");
        if (!syncTimeViaSntp()) {
            ESP_LOGE(TAG, "SNTP senkronizasyonu basarisiz, OTA iptal edildi");
            wifiDisconnectAndStop();
            otaInProgress = false;
            continue;
        }

        ESP_LOGI(TAG, "WiFi baglandi, firmware indiriliyor: %s", CONFIG_OTA_FIRMWARE_URL);
        // GitHub "latest" linki once github.com'a, oradan da imzali/uzun bir
        // Location basligi ile CDN'e yonlendiriyor; varsayilan 512 baytlik
        // http client tamponu bu basligi sigdiramayip "Out of buffer" ile
        // dusuyordu, bu yuzden tampon buyutuldu.
        esp_http_client_config_t httpCfg = {
            .url = CONFIG_OTA_FIRMWARE_URL,
            .crt_bundle_attach = esp_crt_bundle_attach,
            .keep_alive_enable = true,
            .timeout_ms = 15000,
            .buffer_size = 4096,
            .buffer_size_tx = 1024,
        };
        esp_https_ota_config_t otaCfg = {
            .http_config = &httpCfg,
        };

        esp_err_t err = esp_https_ota(&otaCfg);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "OTA basarili, yeniden baslatiliyor...");
            wifiDisconnectAndStop();
            vTaskDelay(pdMS_TO_TICKS(500));
            esp_restart();
        } else {
            ESP_LOGE(TAG, "OTA basarisiz: %s", esp_err_to_name(err));
            wifiDisconnectAndStop();
        }
        otaInProgress = false;
    }
}

// ================= TASK: LoRa -> BLE bildirim =================
static void bleNotifyTask(void *arg)
{
    ble_msg_t out;
    for (;;) {
        if (xQueueReceive(loraToBleQueue, &out, portMAX_DELAY) == pdTRUE) {
            if (bleConnected && notifyValHandle != 0) {
                struct os_mbuf *om = ble_hs_mbuf_from_flat(out.payload, out.len);
                if (om) {
                    ble_gatts_notify_custom(bleConnHandle, notifyValHandle, om);
                }
            }
        }
    }
}

// ================= NimBLE GATT =================
// UUID'ler orijinal iOS uygulamasiyla (Seizma) ayni: 16-bit formu
// 0000XXXX-0000-1000-8000-00805F9B34FB 128-bit standart tabanina esdegerdir.
#define SVC_UUID       0xFFFF
#define CHR_WRITE_UUID 0xFF01
#define CHR_NOTIFY_UUID 0xFF02
#define CHR_OTA_UUID    0xFF03  // write: "UPDATE" -> GitHub'dan OTA baslat
#define CHR_VERSION_UUID 0xFF04 // read: calisan firmware versiyonu

static int gatt_write_cb(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return 0;

    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len == 0 || len >= MAX_PAYLOAD) return 0;

    ble_msg_t msg = {0};
    ble_hs_mbuf_to_flat(ctxt->om, msg.payload, MAX_PAYLOAD - 1, &len);
    msg.payload[len] = '\0';
    msg.len = len;

    xQueueSend(bleToLoraQueue, &msg, 0);
    return 0;
}

static int gatt_notify_cb(uint16_t conn_handle, uint16_t attr_handle,
                           struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    // sadece notify/read icin var, gercek veri notify ile push ediliyor
    return 0;
}

static int gatt_ota_write_cb(uint16_t conn_handle, uint16_t attr_handle,
                              struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return 0;

    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    char cmd[16] = {0};
    if (len == 0 || len >= sizeof(cmd)) return 0;
    ble_hs_mbuf_to_flat(ctxt->om, cmd, sizeof(cmd) - 1, &len);
    cmd[len] = '\0';

    if (strcmp(cmd, "UPDATE") == 0) {
        ESP_LOGI(TAG, "BLE'den OTA guncelleme komutu alindi");
        xSemaphoreGive(otaTriggerSem);
    }
    return 0;
}

static int gatt_version_read_cb(uint16_t conn_handle, uint16_t attr_handle,
                                 struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) return 0;

    esp_app_desc_t appDesc;
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (esp_ota_get_partition_description(running, &appDesc) == ESP_OK) {
        os_mbuf_append(ctxt->om, appDesc.version, strlen(appDesc.version));
    }
    return 0;
}

static const struct ble_gatt_svc_def gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(SVC_UUID),
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = BLE_UUID16_DECLARE(CHR_WRITE_UUID),
                .access_cb = gatt_write_cb,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = BLE_UUID16_DECLARE(CHR_NOTIFY_UUID),
                .access_cb = gatt_notify_cb,
                .val_handle = &notifyValHandle,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
            },
            {
                .uuid = BLE_UUID16_DECLARE(CHR_OTA_UUID),
                .access_cb = gatt_ota_write_cb,
                .flags = BLE_GATT_CHR_F_WRITE,
            },
            {
                .uuid = BLE_UUID16_DECLARE(CHR_VERSION_UUID),
                .access_cb = gatt_version_read_cb,
                .flags = BLE_GATT_CHR_F_READ,
            },
            { 0 },
        },
    },
    { 0 },
};

static uint8_t own_addr_type;
static int ble_gap_event_cb(struct ble_gap_event *event, void *arg);

static void ble_advertise(void)
{
    struct ble_gap_adv_params advp = {0};
    struct ble_hs_adv_fields fields = {0};

    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (uint8_t *)DEVICE_NAME;
    fields.name_len = strlen(DEVICE_NAME);
    fields.name_is_complete = 1;

    ble_gap_adv_set_fields(&fields);

    advp.conn_mode = BLE_GAP_CONN_MODE_UND;
    advp.disc_mode = BLE_GAP_DISC_MODE_GEN;
    ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &advp, ble_gap_event_cb, NULL);
}

static int ble_gap_event_cb(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                bleConnected = true;
                bleConnHandle = event->connect.conn_handle;
                ESP_LOGI(TAG, "BLE baglandi");
            } else {
                ble_advertise();
            }
            return 0;
        case BLE_GAP_EVENT_DISCONNECT:
            bleConnected = false;
            ESP_LOGI(TAG, "BLE koptu, yayina devam");
            ble_advertise();
            return 0;
        case BLE_GAP_EVENT_ADV_COMPLETE:
            ble_advertise();
            return 0;
        default:
            return 0;
    }
}

static void ble_on_sync(void)
{
    ble_hs_id_infer_auto(0, &own_addr_type);
    ble_advertise();
}

static void ble_on_reset(int reason)
{
    ESP_LOGW(TAG, "NimBLE reset, sebep: %d", reason);
}

static void ble_host_task(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    spiMutex       = xSemaphoreCreateMutex();
    bleToLoraQueue = xQueueCreate(10, sizeof(ble_msg_t));
    loraToBleQueue = xQueueCreate(10, sizeof(ble_msg_t));
    ackQueue       = xQueueCreate(10, 9);
    otaTriggerSem  = xSemaphoreCreateBinary();
    wifiStackInit();

    esp_err_t loraErr = sx127x_init(&lora, SPI2_HOST, PIN_SCK, PIN_MISO, PIN_MOSI, PIN_SS, PIN_RST, LORA_FREQ_HZ);
    if (loraErr == ESP_OK) {
        sx127x_set_spreading_factor(&lora, 7);
        sx127x_set_signal_bandwidth(&lora, 250000);
        sx127x_set_coding_rate4(&lora, 5);
        sx127x_set_tx_power(&lora, 20);
        sx127x_set_preamble_length(&lora, 8);
        sx127x_set_sync_word(&lora, 0xAB);
        sx127x_enable_crc(&lora);
        ESP_LOGI(TAG, "LoRa hazir.");
    } else {
        ESP_LOGE(TAG, "LoRa baslatilamadi! (kablolamayi kontrol edin)");
    }

    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.sync_cb = ble_on_sync;
    ble_hs_cfg.reset_cb = ble_on_reset;
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_gatts_count_cfg(gatt_svcs);
    ble_gatts_add_svcs(gatt_svcs);
    ble_svc_gap_device_name_set(DEVICE_NAME);
    nimble_port_freertos_init(ble_host_task);

    xTaskCreate(loraRxTask,       "lora_rx", 4096, NULL, 6, NULL);
    xTaskCreate(loraTxTask,       "lora_tx", 4096, NULL, 5, NULL);
    xTaskCreate(loraWatchdogTask, "lora_wd", 3072, NULL, 3, NULL);
    xTaskCreate(bleNotifyTask,    "ble_tx",  3072, NULL, 4, NULL);
    xTaskCreate(otaTask,          "ota",     8192, NULL, 2, NULL);
}
