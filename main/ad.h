#ifndef AD_H
#define AD_H

#include "freertos/FreeRTOS.h"
BaseType_t ad_init();
BaseType_t ad_deinit();

BaseType_t ad_get_normalized(uint8_t chn,uint32_t *v, TickType_t wait);

#endif /*AS_H*/