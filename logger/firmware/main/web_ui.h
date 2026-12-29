#pragma once

#include "esp_err.h"

/* Starts Wi-Fi SoftAP (GLI-Logger / 192.168.4.1) and embedded mobile HTTP UI. */
esp_err_t web_ui_start(void);
