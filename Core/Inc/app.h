#ifndef __APP_H
#define __APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

void App_LoadCalibration(void);
void App_Init(void);
void App_Loop(void);
void App_UartRxByte(uint8_t c);
void App_UartRxError(void);

#ifdef __cplusplus
}
#endif

#endif
