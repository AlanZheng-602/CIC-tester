#ifndef __BSP_H
#define __BSP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* Hardware constants */
#define CIC_VREF_CODE       2048U          /* reference-channel DAC code */
#define CIC_RSENSE_OHM      2000
#define CIC_DAC_RANGE_MV    3300
#define CIC_ADC_N           6144U          /* 6.144 ms @ 1 MSPS */
#define CIC_ADC_PRETRIG     1000U          /* 1 ms before t0 */
#define CIC_I_MAX_UA        719           /* (1639 mV - 200 mV) / 2 kOhm */

/* Static idle voltages, in mV, used to trim the zero-current point.
 *
 * Measure the real board with a DMM and fill in the two values:
 *   CIC_REF_STATIC_MV : reference-channel output at idle (CH2 = CIC_VREF_CODE)
 *   CIC_DAC_STATIC_MV : stimulus DAC output at code CIC_VREF_CODE
 *
 * Default 1650 mV = 1.6500 V. Example for this board:
 *   CIC_REF_STATIC_MV 1633
 *   CIC_DAC_STATIC_MV 1646
 *
 * The stimulus channel then uses CIC_DAC_MID_CODE instead of 2048, so at idle
 * it outputs the same voltage as the reference channel and the Howland sees
 * zero differential (zero current). */
#define CIC_REF_STATIC_MV   1639U
#define CIC_DAC_STATIC_MV   1649U

#define CIC_DEFAULT_MID_CODE \
    ((uint16_t)(((uint32_t)CIC_REF_STATIC_MV * CIC_VREF_CODE + (CIC_DAC_STATIC_MV / 2U)) / CIC_DAC_STATIC_MV))

extern volatile uint16_t cic_mid_code;
#define CIC_DAC_MID_CODE cic_mid_code

extern ADC_HandleTypeDef hadc1;
extern DAC_HandleTypeDef hdac1;
extern I2C_HandleTypeDef hi2c2;
extern SPI_HandleTypeDef hspi2;
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_adc1;

void BSP_Init(void);
void BSP_DacPreload(void);
void BSP_SetDacCode(uint16_t code);
void BSP_SetAnodalCode(uint16_t code);
void BSP_SetCathodalCode(uint16_t code);

void BSP_StartAdcDma(uint16_t *buf, uint32_t n);
void BSP_StopAdcDma(void);
bool BSP_AdcDone(void);
bool BSP_AdcError(void);
uint32_t BSP_AdcCount(void);

void BSP_Tim2Start(uint16_t tp_us, uint16_t td_us, uint16_t ta_us);
void BSP_Tim2Stop(void);
void BSP_Tim2IRQHandler(void);
bool BSP_Tim2Done(void);

void BSP_DelayMs(uint32_t ms);
void BSP_DelayUs(uint32_t us);
uint32_t BSP_Millis(void);

void BSP_PulseSequence(uint16_t tp_us, uint16_t td_us, uint16_t ta_us);

void BSP_Led(uint8_t n, bool on);
bool BSP_Button(uint8_t n);

void BSP_SdSpiSpeed(bool fast);

void BSP_UartStartRx(void);
void BSP_UartSend(const char *s);
bool BSP_UartWrite(const void *data, uint16_t length);
void BSP_UartIRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif
