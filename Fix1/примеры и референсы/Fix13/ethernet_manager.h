#ifndef ETHERNET_MANAGER_H
#define ETHERNET_MANAGER_H

#include "esp_err.h"
#include <stdbool.h>

// ==========================================
// Пины W5500 для KinCony DM4
// ==========================================
#define ETHERNET_SCLK_PIN    1
#define ETHERNET_MOSI_PIN    2
#define ETHERNET_MISO_PIN    41
#define ETHERNET_CS_PIN      42
#define ETHERNET_INT_PIN     43
#define ETHERNET_RST_PIN     44

void ethernet_init(void);
bool ethernet_is_connected(void);
const char* ethernet_get_ip(void);
void ethernet_stop(void);

#endif // ETHERNET_MANAGER_H