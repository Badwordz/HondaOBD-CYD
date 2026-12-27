#pragma once
typedef int esp_spp_sec_t; typedef int esp_spp_cb_event_t;
#define ESP_SPP_SEC_AUTHENTICATE 1
#define ESP_SPP_SEC_ENCRYPT 2
#define ESP_SPP_SEC_NONE 0
#define ESP_SPP_ROLE_MASTER 0
enum { ESP_SPP_DISCOVERY_COMP_EVT, ESP_SPP_CL_INIT_EVT, ESP_SPP_OPEN_EVT, ESP_SPP_CLOSE_EVT };
struct esp_spp_cb_param_t { struct { int status, scn_num; } disc_comp, cl_init, open, close; };
