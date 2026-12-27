#pragma once
#include <cstdint>
#define ESP_OK 0
struct esp_task_wdt_config_t{uint32_t timeout_ms;uint32_t idle_core_mask;bool trigger_panic;};
extern uint64_t LASTFEED, MAXGAP, NOW; extern bool WDT;
inline int esp_task_wdt_reconfigure(const esp_task_wdt_config_t*){return 0;} inline int esp_task_wdt_init(const esp_task_wdt_config_t*){return 0;}
inline int esp_task_wdt_add(void*){WDT=true;LASTFEED=NOW;return 0;}
inline int esp_task_wdt_reset(){ if(WDT&&NOW-LASTFEED>MAXGAP)MAXGAP=NOW-LASTFEED; LASTFEED=NOW;return 0;}
