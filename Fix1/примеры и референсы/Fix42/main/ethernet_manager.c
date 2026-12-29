#include "ethernet_manager.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_eth.h"
#include "esp_eth_driver.h"
#include "esp_eth_netif_glue.h"
#include "lwip/inet.h"   // Fix46: ipaddr_addr (резервный DNS)
#include "driver/spi_master.h"
#include "esp_eth_mac_w5500.h"
#include "esp_eth_phy_w5500.h"
#include <string.h>

static const char *TAG = "ETHERNET";

static esp_netif_t *eth_netif = NULL;
static esp_eth_handle_t eth_handle = NULL;
static bool ethernet_connected = false;
static char ethernet_ip[16] = {0};

// MAC-адрес (как в Arduino-демо)
static uint8_t eth_mac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED};

// Статический IP (как в Arduino-демо)
static esp_netif_ip_info_t eth_ip_info = {
    .ip      = { .addr = ESP_IP4TOADDR(192, 168, 1, 55) },
    .gw      = { .addr = ESP_IP4TOADDR(192, 168, 1, 1) },
    .netmask = { .addr = ESP_IP4TOADDR(255, 255, 255, 0) },
};

/* Fix39: DNS-серверы для статического IP.
   ПРИЧИНА «DNS недоступен»: при статическом IP (DHCP-клиент остановлен)
   esp_netif НЕ получает адрес DNS-сервера ниоткуда — раньше DNS не задавался вовсе,
   и lwIP не мог резолвить НИ ОДНОГО имени (ntp.msk-ix.ru, pool.ntp.org и т.д.), хотя
   сеть и интернет могли работать. Теперь: основной DNS — шлюз
   (роутер почти всегда крутит свой DNS-прокси), резервный — 8.8.8.8
   (на случай, если на роутере DNS отключен). */
static void ethernet_set_dns_servers(void)
{
    esp_netif_dns_info_t dns;
    memset(&dns, 0, sizeof(dns));

    dns.ip.type = ESP_IPADDR_TYPE_V4;
    dns.ip.u_addr.ip4.addr = eth_ip_info.gw.addr;   // DNS роутера/шлюза
    esp_err_t ret = esp_netif_set_dns_info(eth_netif, ESP_NETIF_DNS_MAIN, &dns);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Fix39: основной DNS = шлюз (192.168.1.1)");
    } else {
        ESP_LOGW(TAG, "Fix39: не удалось задать основной DNS: %s", esp_err_to_name(ret));
    }

    dns.ip.u_addr.ip4.addr = ESP_IP4TOADDR(8, 8, 8, 8);   // резервный Google DNS
    ret = esp_netif_set_dns_info(eth_netif, ESP_NETIF_DNS_BACKUP, &dns);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Fix39: резервный DNS = 8.8.8.8");
    }
}

static void ethernet_event_handler(void *arg, esp_event_base_t event_base,
                                   int32_t event_id, void *event_data)
{
    if (event_base == ETH_EVENT) {
        switch (event_id) {
            case ETHERNET_EVENT_START:
                ESP_LOGI(TAG, "Ethernet started");
                break;
            case ETHERNET_EVENT_STOP:
                ESP_LOGI(TAG, "Ethernet stopped");
                ethernet_connected = false;
                break;
            case ETHERNET_EVENT_CONNECTED:
                ESP_LOGI(TAG, "Ethernet connected");
                ethernet_connected = true;
                break;
            case ETHERNET_EVENT_DISCONNECTED:
                ESP_LOGI(TAG, "Ethernet disconnected");
                ethernet_connected = false;
                break;
            default:
                break;
        }
    }

    if (event_base == IP_EVENT && event_id == IP_EVENT_ETH_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        esp_netif_ip_info_t ip_info;
        esp_netif_get_ip_info(event->esp_netif, &ip_info);
        snprintf(ethernet_ip, sizeof(ethernet_ip), IPSTR, IP2STR(&ip_info.ip));
        ESP_LOGI(TAG, "Ethernet Got IP: %s", ethernet_ip);
        ethernet_connected = true;
        // Fix46: резервный DNS 8.8.8.8 (основной — от DHCP), см. wifi_manager.c
        esp_netif_dns_info_t fb;
        memset(&fb, 0, sizeof(fb));
        fb.ip.type = ESP_IPADDR_TYPE_V4;
        fb.ip.u_addr.ip4.addr = ipaddr_addr("8.8.8.8");
        esp_netif_set_dns_info(event->esp_netif, ESP_NETIF_DNS_FALLBACK, &fb);
    }
}

void ethernet_init(void)
{
    ESP_LOGI(TAG, "Initializing Ethernet (W5500)...");

    // 1. SPI2
    spi_bus_config_t buscfg = {
        .mosi_io_num = ETHERNET_MOSI_PIN,
        .miso_io_num = ETHERNET_MISO_PIN,
        .sclk_io_num = ETHERNET_SCLK_PIN,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };

    esp_err_t ret = spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI bus init failed: %s", esp_err_to_name(ret));
        return;
    }

    spi_device_interface_config_t devcfg = {
        .mode = 0,
        .clock_speed_hz = 10 * 1000 * 1000,
        .spics_io_num = ETHERNET_CS_PIN,
        .queue_size = 20,
        .flags = 0,
    };

    // 2. MAC
    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_w5500_config_t w5500_mac_config = ETH_W5500_DEFAULT_CONFIG(SPI2_HOST, &devcfg);
    w5500_mac_config.int_gpio_num = -1;
    w5500_mac_config.poll_period_ms = 100;

    esp_eth_mac_t *mac = esp_eth_mac_new_w5500(&w5500_mac_config, &mac_config);
    if (mac == NULL) {
        ESP_LOGE(TAG, "Failed to create W5500 MAC");
        return;
    }

    // 3. PHY
    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.phy_addr = 0;
    phy_config.reset_gpio_num = -1;

    esp_eth_phy_t *phy = esp_eth_phy_new_w5500(&phy_config);
    if (phy == NULL) {
        ESP_LOGE(TAG, "Failed to create W5500 PHY");
        return;
    }

    // 4. Драйвер
    esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(mac, phy);
    ret = esp_eth_driver_install(&eth_config, &eth_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_eth_driver_install failed: %s", esp_err_to_name(ret));
        return;
    }

    // 5. Задаём MAC-адрес (как в Arduino-демо)
    ret = esp_eth_ioctl(eth_handle, ETH_CMD_S_MAC_ADDR, eth_mac);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "MAC set to DE:AD:BE:EF:FE:ED");
    } else {
        ESP_LOGW(TAG, "Failed to set MAC: %s", esp_err_to_name(ret));
    }

    // 6. Сетевой интерфейс
    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    eth_netif = esp_netif_new(&netif_cfg);
    if (eth_netif == NULL) {
        ESP_LOGE(TAG, "Failed to create ETH netif");
        return;
    }

    esp_eth_netif_glue_handle_t glue = esp_eth_new_netif_glue(eth_handle);
    if (glue == NULL) {
        ESP_LOGE(TAG, "Failed to create netif glue");
        return;
    }
    esp_netif_attach(eth_netif, glue);

    // 7. Настраиваем статический IP (отключаем DHCP)
    esp_netif_dhcpc_stop(eth_netif);
    ret = esp_netif_set_ip_info(eth_netif, &eth_ip_info);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set static IP: %s", esp_err_to_name(ret));
        return;
    }

    // 7a. Fix39: DNS-серверы для статического IP — без них не
    // резолвится ни одно имя (в т.ч. NTP-серверы): «DNS недоступен».
    ethernet_set_dns_servers();

    // 8. Регистрируем обработчики событий
    ret = esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID,
                                     &ethernet_event_handler, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Register ETH event failed: %s", esp_err_to_name(ret));
        return;
    }

    ret = esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP,
                                     &ethernet_event_handler, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Register IP event failed: %s", esp_err_to_name(ret));
        return;
    }

    // 9. Запуск Ethernet
    ret = esp_eth_start(eth_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_eth_start failed: %s", esp_err_to_name(ret));
        return;
    }

    // 10. ИСПРАВЛЕНО: не блокируем старт на 3 секунды и НЕ ставим
    // ethernet_connected = true принудительно.
    // Раньше connected=true ставилось даже без подключённого кабеля, и
    // network_fallback_update() в main.c гасил Wi-Fi, а Ethernet при этом
    // не работал — устройство становилось недоступным.
    // Теперь connected ставится ТОЛЬКО событиями ETHERNET_EVENT_CONNECTED /
    // IP_EVENT_ETH_GOT_IP, а fallback-логика в main.c сама подхватит.
    ESP_LOGI(TAG, "Ethernet started successfully (waiting for link)");
}

bool ethernet_is_connected(void) {
    return ethernet_connected;
}

const char* ethernet_get_ip(void) {
    return ethernet_ip;
}

void ethernet_stop(void) {
    if (eth_handle != NULL) {
        esp_eth_stop(eth_handle);
        ethernet_connected = false;
        ESP_LOGI(TAG, "Ethernet stopped");
    }
}