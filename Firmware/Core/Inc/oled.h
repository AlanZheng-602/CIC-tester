#ifndef __OLED_H
#define __OLED_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

void OLED_Init(void);
void OLED_Clear(void);
void OLED_Refresh(void);
void OLED_ShowString(uint8_t x, uint8_t y, const char *s);
void OLED_DrawPixel(uint8_t x, uint8_t y, uint8_t on);
void OLED_DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1);

#ifdef __cplusplus
}
#endif

#endif
