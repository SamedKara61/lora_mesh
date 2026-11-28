// LoRa <-> BLE mesh relay, native ESP-IDF (no Arduino).
// FreeRTOS task/queue architecture: see chat history for the diagram.
#include <string.h>
#include <stdio.h>
#include <ctype.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_random.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_app_desc.h"
#include "dhcpserver/dhcpserver.h"

#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_https_ota.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "esp_ota_ops.h"

#include "sx126x.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "lora_mesh";

// ---- XIAO ESP32S3 + Wio-SX1262 (B2B connector) pinleri ----
#define PIN_SCK   7
#define PIN_MISO  8
#define PIN_MOSI  9
#define PIN_SS    41
#define PIN_RST   42
#define PIN_BUSY  40
// DIO1 kullanilmiyor (polling ile calisiyoruz), BUSY ise SX126x protokolunde
// her SPI islemi oncesi zorunlu bekleme hatti (sx126x_init icinde kullaniliyor)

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

static sx126x_t lora;
static QueueHandle_t bleToLoraQueue;
static QueueHandle_t loraToBleQueue;
static QueueHandle_t ackQueue;
static SemaphoreHandle_t spiMutex;

static volatile bool bleConnected = false;
static uint16_t bleConnHandle = 0;
static uint16_t notifyValHandle = 0;

// Bagli telefonun tam kullanici UUID'si. Telefon baglaninca, ayni baglanti
// uzerinden telefonun kendi GATT sunucusundaki kimlik karakteristiginden
// (FF03) okunur. Uygulama mikro pakette sadece 6 haneli kisa ID gonderdigi
// ve alici uygulama kisa ID'yi tam UUID'ye ceviremedigi icin, booster giden
// paketlerde kisa gonderen ID'yi bu tam UUID ile degistirir.
static char phoneUserId[48] = {0};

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
        // All 4 fields (hedef/kaynak/msgId/ttl) are colon-terminated before
        // payload starts; previously the ttl field ran to `end` instead of
        // its own colon, pushing payloadStart one byte past the buffer and
        // wrapping payloadLen (size_t) to a huge value via the -1 underflow.
        const char *colon = memchr(p, ':', end - p);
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
        int8_t rssi = 0, snr = 0;

        if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            int packetSize = sx126x_parse_packet(&lora);
            if (packetSize > 0) {
                sx126x_get_packet_status(&lora, &rssi, &snr);
                while (sx126x_available(&lora) && len < (int)sizeof(buf) - 1) {
                    buf[len++] = (uint8_t)sx126x_read(&lora);
                }
                got = true;
            }
            xSemaphoreGive(spiMutex);
        }

        if (got) {
            buf[len] = '\0';
            ESP_LOGI(TAG, "RX RSSI=%d dBm SNR=%d dB (%d bytes)", rssi, snr, len);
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
                            sx126x_begin_packet(&lora);
                            sx126x_write(&lora, (uint8_t *)ack, ackLen);
                            sx126x_end_packet(&lora);
                            xSemaphoreGive(spiMutex);
                        }
                        ble_msg_t out = {0};
                        strncpy(out.payload, pkt.payload, MAX_PAYLOAD - 1);
                        out.len = strlen(out.payload);
                        ESP_LOGI(TAG, "Telefona iletiliyor: %s", out.payload);
                        xQueueSend(loraToBleQueue, &out, 0);
                    }

                    if (!forMe && pkt.ttl > 0) {
                        pkt.ttl--;
                        char rebroadcast[64 + MAX_PAYLOAD];
                        int rlen = serialize(&pkt, rebroadcast, sizeof(rebroadcast));
                        if (xSemaphoreTake(spiMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                            sx126x_begin_packet(&lora);
                            sx126x_write(&lora, (uint8_t *)rebroadcast, rlen);
                            sx126x_end_packet(&lora);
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
                    sx126x_begin_packet(&lora);
                    sx126x_write(&lora, (uint8_t *)raw, rawLen);
                    sx126x_end_packet(&lora);
                    xSemaphoreGive(spiMutex);
                } else {
                    ESP_LOGW(TAG, "spiMutex alinamadi, TX denemesi atlandi: %s", pkt.msgId);
                }
                char ackId[9];
                TickType_t start = xTaskGetTickCount();
                // SF12/BW250 airtime for a near-MAX_PAYLOAD packet can run
                // ~6-7s one-way, so the old 1500ms window (fine at SF7) would
                // time out before a real ACK could ever arrive.
                while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(8000)) {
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
            up = sx126x_is_connected(&lora);
            xSemaphoreGive(spiMutex);
        }
        if (!up && linkUp) {
            ESP_LOGW(TAG, "LoRa koptu, yeniden baslatiliyor...");
            if (xSemaphoreTake(spiMutex, portMAX_DELAY) == pdTRUE) {
                sx126x_init(&lora, SPI2_HOST, PIN_SCK, PIN_MISO, PIN_MOSI, PIN_SS, PIN_RST, PIN_BUSY, LORA_FREQ_HZ);
                sx126x_set_spreading_factor(&lora, 12);
                sx126x_set_signal_bandwidth(&lora, 250000);
                sx126x_set_coding_rate4(&lora, 5);
                sx126x_set_tx_power(&lora, 20);
                sx126x_set_preamble_length(&lora, 8);
                sx126x_set_sync_word(&lora, 0xAB);
                sx126x_enable_crc(&lora);
                xSemaphoreGive(spiMutex);
            }
        }
        linkUp = up;
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

// ================= WiFi: kalici baglanti + cogaltici + GitHub OTA =================
// Uygulamadan BLE ile gelen kurulum komutlari (FF01 kanalina yazilir):
//   "S|ssid|sifre" -> ev WiFi'sina KALICI baglan (internete cikis + uzaktan OTA kanali)
//   "A|ssid|sifre" -> cogaltici (repeater) yayini ac, STA internetini NAT ile dagit
// Ayarlar NVS'te saklanir, cihaz her aciliste kendiliginden baglanir.
// OTA: "UPDATE" komutu (FF03) aninda tetikler; internet varken 6 saatte bir
// de kendiliginden GitHub'daki surumu kontrol eder (uzaktan guncelleme).
static EventGroupHandle_t wifiEventGroup;
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1

static SemaphoreHandle_t otaTriggerSem;
static volatile bool otaInProgress = false;

static char staSsid[33] = {0}, staPass[65] = {0};
static char apSsid[33]  = {0}, apPass[65]  = {0};
static bool staConfigured = false, apConfigured = false;
static volatile bool staConnected = false;
static esp_netif_t *staNetif = NULL;
static esp_netif_t *apNetif  = NULL;

// AP istemcilerine STA tarafinin DNS'ini dagit; bu yapilmazsa cogalticiya
// baglanan cihazlar IP alir ama isim cozemedigi icin "internet yok" gorur.
static void applyRepeaterDns(void)
{
    if (!staNetif || !apNetif) return;
    esp_netif_dns_info_t dns;
    if (esp_netif_get_dns_info(staNetif, ESP_NETIF_DNS_MAIN, &dns) == ESP_OK &&
        dns.ip.u_addr.ip4.addr != 0) {
        esp_netif_dhcps_stop(apNetif);
        dhcps_offer_t opt = OFFER_DNS;
        esp_netif_dhcps_option(apNetif, ESP_NETIF_OP_SET, ESP_NETIF_DOMAIN_NAME_SERVER, &opt, sizeof(opt));
        esp_netif_set_dns_info(apNetif, ESP_NETIF_DNS_MAIN, &dns);
        esp_netif_dhcps_start(apNetif);
    }
}

static void wifiEventHandler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        if (staConfigured) esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_START) {
        // NAT ancak AP arayuzu ayaga kalktiktan sonra acilabilir;
        // daha erken cagrilirsa esp_netif_napt_enable hata doner.
        if (apConfigured && apNetif) {
            esp_err_t err = esp_netif_napt_enable(apNetif);
            ESP_LOGI(TAG, "Cogaltici NAT %s", err == ESP_OK ? "aktif: internet paylasiliyor" : "ACILAMADI");
            applyRepeaterDns();
        }
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        staConnected = false;
        xEventGroupSetBits(wifiEventGroup, WIFI_FAIL_BIT);
        if (staConfigured && !otaInProgress) esp_wifi_connect(); // kalici mod: kopunca yeniden dene
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        staConnected = true;
        xEventGroupSetBits(wifiEventGroup, WIFI_CONNECTED_BIT);
        ESP_LOGI(TAG, "WiFi baglandi (internet hazir)");
        if (apConfigured) applyRepeaterDns();
    }
}

static void loadWifiCredsFromNvs(void)
{
    nvs_handle_t h;
    if (nvs_open("booster", NVS_READONLY, &h) != ESP_OK) return;
    size_t len;
    len = sizeof(staSsid); if (nvs_get_str(h, "sta_ssid", staSsid, &len) != ESP_OK) staSsid[0] = '\0';
    len = sizeof(staPass); if (nvs_get_str(h, "sta_pass", staPass, &len) != ESP_OK) staPass[0] = '\0';
    len = sizeof(apSsid);  if (nvs_get_str(h, "ap_ssid",  apSsid,  &len) != ESP_OK) apSsid[0]  = '\0';
    len = sizeof(apPass);  if (nvs_get_str(h, "ap_pass",  apPass,  &len) != ESP_OK) apPass[0]  = '\0';
    nvs_close(h);
    staConfigured = staSsid[0] != '\0';
    apConfigured  = apSsid[0]  != '\0';
    if (staConfigured) ESP_LOGI(TAG, "Kayitli ev WiFi ayari: '%s'", staSsid);
    if (apConfigured)  ESP_LOGI(TAG, "Kayitli cogaltici ayari: '%s'", apSsid);
}

static void saveWifiCredToNvs(const char *ssidKey, const char *ssid, const char *passKey, const char *pass)
{
    nvs_handle_t h;
    if (nvs_open("booster", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_str(h, ssidKey, ssid);
    nvs_set_str(h, passKey, pass);
    nvs_commit(h);
    nvs_close(h);
}

static void startWifiFromConfig(void)
{
    if (!staConfigured && !apConfigured) return;

    if (apConfigured && apNetif == NULL) {
        apNetif = esp_netif_create_default_wifi_ap();
    }

    esp_wifi_set_mode(apConfigured ? WIFI_MODE_APSTA : WIFI_MODE_STA);

    if (staConfigured) {
        wifi_config_t sta = {0};
        strncpy((char *)sta.sta.ssid, staSsid, sizeof(sta.sta.ssid) - 1);
        strncpy((char *)sta.sta.password, staPass, sizeof(sta.sta.password) - 1);
        esp_wifi_set_config(WIFI_IF_STA, &sta);
    }

    if (apConfigured) {
        wifi_config_t ap = {0};
        strncpy((char *)ap.ap.ssid, apSsid, sizeof(ap.ap.ssid) - 1);
        ap.ap.ssid_len = strlen(apSsid);
        ap.ap.max_connection = 8;
        if (apPass[0] != '\0') {
            strncpy((char *)ap.ap.password, apPass, sizeof(ap.ap.password) - 1);
            ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
        } else {
            ap.ap.authmode = WIFI_AUTH_OPEN;
        }
        esp_wifi_set_config(WIFI_IF_AP, &ap);
    }

    esp_wifi_start();
    if (staConfigured) esp_wifi_connect(); // start eventi kacirildiysa; hata zararsiz

    if (apConfigured) {
        ESP_LOGI(TAG, "Cogaltici yayini '%s' aciliyor (NAT, AP ayaga kalkinca etkinlesir)", apSsid);
    }
}

// BLE'den gelen S|/A| kurulum komutlarini isler (LoRa'ya gitmezler)
static void handleProvisionCommand(const char *payload)
{
    char buf[160];
    strncpy(buf, payload, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    char *ssid = buf + 2;
    char *sep = strchr(ssid, '|');
    if (!sep) return;
    *sep = '\0';
    const char *pass = sep + 1;
    if (ssid[0] == '\0') return;

    if (buf[0] == 'S') {
        strncpy(staSsid, ssid, sizeof(staSsid) - 1);
        strncpy(staPass, pass, sizeof(staPass) - 1);
        staConfigured = true;
        saveWifiCredToNvs("sta_ssid", staSsid, "sta_pass", staPass);
        ESP_LOGI(TAG, "Ev WiFi ayari alindi: '%s' — baglaniliyor", staSsid);
        startWifiFromConfig();
        xSemaphoreGive(otaTriggerSem); // internete cikinca hemen guncelleme kontrolu
    } else if (buf[0] == 'A') {
        strncpy(apSsid, ssid, sizeof(apSsid) - 1);
        strncpy(apPass, pass, sizeof(apPass) - 1);
        apConfigured = true;
        saveWifiCredToNvs("ap_ssid", apSsid, "ap_pass", apPass);
        ESP_LOGI(TAG, "Cogaltici ayari alindi: '%s' — yayin aciliyor", apSsid);
        startWifiFromConfig();
    }
}

static void wifiStackInit(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    staNetif = esp_netif_create_default_wifi_sta();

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

// GitHub'daki surumu indirip calisan surumle karsilastirir; farkliysa
// (veya forced ise) flaslar ve yeniden baslar. forced=false periyodik
// kontroldur, ayni surumu bosuna indirip flaslamaz.
static void performOtaIfNewer(bool forced)
{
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

    esp_https_ota_handle_t handle = NULL;
    if (esp_https_ota_begin(&otaCfg, &handle) != ESP_OK) {
        ESP_LOGE(TAG, "OTA indirme baglantisi kurulamadi: %s", CONFIG_OTA_FIRMWARE_URL);
        return;
    }

    esp_app_desc_t newApp;
    if (esp_https_ota_get_img_desc(handle, &newApp) == ESP_OK) {
        const esp_app_desc_t *cur = esp_app_get_description();
        if (!forced && strcmp(newApp.version, cur->version) == 0) {
            ESP_LOGI(TAG, "Firmware zaten guncel (%s)", cur->version);
            esp_https_ota_abort(handle);
            return;
        }
        ESP_LOGI(TAG, "OTA indiriliyor: %s -> %s", cur->version, newApp.version);
    }

    esp_err_t err;
    while ((err = esp_https_ota_perform(handle)) == ESP_ERR_HTTPS_OTA_IN_PROGRESS) {
        vTaskDelay(1);
    }

    if (err == ESP_OK && esp_https_ota_is_complete_data_received(handle)) {
        if (esp_https_ota_finish(handle) == ESP_OK) {
            ESP_LOGI(TAG, "OTA basarili, yeniden baslatiliyor...");
            vTaskDelay(pdMS_TO_TICKS(500));
            esp_restart();
        } else {
            ESP_LOGE(TAG, "OTA dogrulama/bitirme basarisiz");
        }
    } else {
        ESP_LOGE(TAG, "OTA indirme basarisiz: %s", esp_err_to_name(err));
        esp_https_ota_abort(handle);
    }
}

static void otaTask(void *arg)
{
    for (;;) {
        // "UPDATE" komutu hemen tetikler; gelmezse 6 saatte bir kendiliginden
        // kontrol edilir (yalnizca kalici WiFi ayari varsa anlamli).
        bool forced = (xSemaphoreTake(otaTriggerSem, pdMS_TO_TICKS(6 * 60 * 60 * 1000)) == pdTRUE);
        if (otaInProgress) continue;
        otaInProgress = true;

        bool legacyWifi = false;

        if (staConfigured) {
            // Kalici baglanti modu: baglantinin gelmesini bekle
            for (int i = 0; i < 30 && !staConnected; i++) vTaskDelay(pdMS_TO_TICKS(1000));
            if (!staConnected) {
                ESP_LOGW(TAG, "OTA atlandi: WiFi baglantisi kurulamadi ('%s')", staSsid);
                otaInProgress = false;
                continue;
            }
        } else if (forced && strlen(CONFIG_OTA_WIFI_SSID) > 0) {
            // Eski yontem: derlemede gomulu ag ile gecici baglanti
            legacyWifi = true;
            ESP_LOGI(TAG, "OTA icin WiFi'ye baglaniliyor...");
            if (!wifiConnectBlocking()) {
                ESP_LOGE(TAG, "WiFi baglantisi kurulamadi, OTA iptal edildi");
                wifiDisconnectAndStop();
                otaInProgress = false;
                continue;
            }
        } else {
            if (forced) ESP_LOGE(TAG, "OTA icin WiFi ayari yok: uygulamadan 'internete cikar' (S|) gonderin");
            otaInProgress = false;
            continue;
        }

        // esp_https_ota GitHub'in TLS sertifika tarihini dogrular; saat
        // 1970'te kalmissa SNTP ile senkron sart.
        if (time(NULL) < 1000000000 && !syncTimeViaSntp()) {
            ESP_LOGE(TAG, "SNTP senkronizasyonu basarisiz, OTA atlandi");
        } else {
            performOtaIfNewer(forced);
        }

        if (legacyWifi) wifiDisconnectAndStop();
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

    ESP_LOGI(TAG, "BLE'den paket alindi: %s", msg.payload);

    // Kurulum komutlari cihazin kendisine yonelik, LoRa'ya gitmezler:
    // S| = ev WiFi'sina baglan (internete cikis), A| = cogaltici yayini ac
    if (strncmp(msg.payload, "S|", 2) == 0 || strncmp(msg.payload, "A|", 2) == 0) {
        handleProvisionCommand(msg.payload);
        return 0;
    }

    // Mikro pakette ("B|kisaID|hedef|...") kisa gonderen ID, telefonun
    // kimlik okumasindan bilinen tam UUID'nin onekiyse tam UUID ile
    // degistirilir; alici uygulama tam (tireli) UUID'yi dogru sohbete
    // esleyebiliyor, kisa ID'yi esleyemiyor.
    if (phoneUserId[0] != '\0' && strncmp(msg.payload, "B|", 2) == 0) {
        char *senderStart = msg.payload + 2;
        char *senderEnd = strchr(senderStart, '|');
        size_t shortLen = senderEnd ? (size_t)(senderEnd - senderStart) : 0;
        if (senderEnd && shortLen >= 4 && shortLen <= 8) {
            char cleanId[48];
            size_t ci = 0;
            for (const char *c = phoneUserId; *c && ci < sizeof(cleanId) - 1; c++) {
                if (*c != '-') cleanId[ci++] = (char)toupper((unsigned char)*c);
            }
            cleanId[ci] = '\0';

            bool prefixMatch = (ci >= shortLen);
            for (size_t i = 0; prefixMatch && i < shortLen; i++) {
                if ((char)toupper((unsigned char)senderStart[i]) != cleanId[i]) prefixMatch = false;
            }

            if (prefixMatch) {
                char rebuilt[MAX_PAYLOAD];
                int n = snprintf(rebuilt, sizeof(rebuilt), "B|%s%s", phoneUserId, senderEnd);
                if (n > 0 && n < MAX_PAYLOAD) {
                    memcpy(msg.payload, rebuilt, (size_t)n + 1);
                    msg.len = (size_t)n;
                    ESP_LOGI(TAG, "Gonderen ID tam UUID ile degistirildi: %s", msg.payload);
                }
            }
        }
    }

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

// ---- Telefonun kimlik karakteristigini okuma (GATT client zinciri) ----
// Telefonda FF03 = kimlik (read, tam UUID). Boosterdaki FF03 (OTA) ile
// sadece UUID numarasi ayni; burada karsi tarafin sunucusu okunuyor.
static int phone_identity_read_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                                   struct ble_gatt_attr *attr, void *arg)
{
    if (error->status == 0 && attr != NULL) {
        uint16_t len = OS_MBUF_PKTLEN(attr->om);
        if (len > sizeof(phoneUserId) - 1) len = sizeof(phoneUserId) - 1;
        ble_hs_mbuf_to_flat(attr->om, phoneUserId, sizeof(phoneUserId) - 1, &len);
        phoneUserId[len] = '\0';
        ESP_LOGI(TAG, "Telefon kimligi okundu: %s", phoneUserId);
    }
    return 0;
}

// 16-bit UUID'yi hem u16 formunda hem de standart Bluetooth tabanina
// gomulu 128-bit formunda (0000XXXX-0000-1000-8000-00805F9B34FB) esler;
// iOS ozel servisleri 128-bit olarak sunabildigi icin ikisi de gerekli.
static bool uuid_is_16(const ble_uuid_t *u, uint16_t val)
{
    if (u->type == BLE_UUID_TYPE_16) {
        return ((const ble_uuid16_t *)u)->value == val;
    }
    if (u->type == BLE_UUID_TYPE_128) {
        static const uint8_t base[12] = {0xFB,0x34,0x9B,0x5F,0x80,0x00,0x00,0x80,0x00,0x10,0x00,0x00};
        const uint8_t *v = ((const ble_uuid128_t *)u)->value; // little-endian
        return memcmp(v, base, 12) == 0 &&
               v[12] == (uint8_t)(val & 0xFF) && v[13] == (uint8_t)(val >> 8) &&
               v[14] == 0 && v[15] == 0;
    }
    return false;
}

static int phone_chr_disc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                              const struct ble_gatt_chr *chr, void *arg)
{
    if (error->status == 0 && chr != NULL) {
        char ubuf[BLE_UUID_STR_LEN];
        ESP_LOGI(TAG, "Telefon karakteristigi: %s (handle %d)", ble_uuid_to_str(&chr->uuid.u, ubuf), chr->val_handle);
        if (uuid_is_16(&chr->uuid.u, CHR_OTA_UUID)) { // telefonda FF03 = kimlik
            ble_gattc_read(conn_handle, chr->val_handle, phone_identity_read_cb, NULL);
        }
    }
    return 0;
}

static int phone_svc_disc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                              const struct ble_gatt_svc *svc, void *arg)
{
    if (error->status == 0 && svc != NULL) {
        char ubuf[BLE_UUID_STR_LEN];
        ESP_LOGI(TAG, "Telefon servisi: %s (handle %d-%d)", ble_uuid_to_str(&svc->uuid.u, ubuf), svc->start_handle, svc->end_handle);
        if (uuid_is_16(&svc->uuid.u, SVC_UUID)) {
            ble_gattc_disc_all_chrs(conn_handle, svc->start_handle, svc->end_handle,
                                     phone_chr_disc_cb, NULL);
        }
    } else {
        // EDONE (14) = kesif normal bitti.
        ESP_LOGW(TAG, "Telefon servis kesfi sonlandi: status=%d", error->status);
    }
    return 0;
}

static void readPhoneIdentity(uint16_t conn_handle)
{
    int rc = ble_gattc_disc_all_svcs(conn_handle, phone_svc_disc_cb, NULL);
    if (rc != 0) ESP_LOGW(TAG, "Telefon GATT kesfi baslatilamadi: %d", rc);
}

static uint8_t own_addr_type;
static int ble_gap_event_cb(struct ble_gap_event *event, void *arg);

static void ble_advertise(void)
{
    struct ble_gap_adv_params advp = {0};
    struct ble_hs_adv_fields fields = {0};
    // iOS uygulamasi scanForPeripherals'i 0xFFFF servis filtresiyle cagiriyor;
    // UUID reklam paketinde olmazsa iPhone cihazi hic kesfedemiyor.
    static const ble_uuid16_t adv_uuids[] = { BLE_UUID16_INIT(SVC_UUID) };

    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (uint8_t *)DEVICE_NAME;
    fields.name_len = strlen(DEVICE_NAME);
    fields.name_is_complete = 1;
    fields.uuids16 = adv_uuids;
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;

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
                readPhoneIdentity(event->connect.conn_handle);
            } else {
                ble_advertise();
            }
            return 0;
        case BLE_GAP_EVENT_DISCONNECT:
            bleConnected = false;
            phoneUserId[0] = '\0';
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
    loadWifiCredsFromNvs();
    startWifiFromConfig(); // kayitli ayar varsa aciliste internete baglan / yayini ac

    esp_err_t loraErr = sx126x_init(&lora, SPI2_HOST, PIN_SCK, PIN_MISO, PIN_MOSI, PIN_SS, PIN_RST, PIN_BUSY, LORA_FREQ_HZ);
    if (loraErr == ESP_OK) {
        sx126x_set_spreading_factor(&lora, 12);
        sx126x_set_signal_bandwidth(&lora, 250000);
        sx126x_set_coding_rate4(&lora, 5);
        sx126x_set_tx_power(&lora, 20);
        sx126x_set_preamble_length(&lora, 8);
        sx126x_set_sync_word(&lora, 0xAB);
        sx126x_enable_crc(&lora);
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
