#include "bsp.h"
#include "app.h"
#include <string.h>

DMA_HandleTypeDef hdma_adc1;

static volatile uint8_t  s_adc_done;
static volatile uint8_t  s_adc_error;
static volatile uint8_t  s_tim2_done;
volatile uint16_t cic_mid_code = CIC_DEFAULT_MID_CODE;
static uint16_t          s_anod_code = CIC_DEFAULT_MID_CODE;
static uint16_t          s_cath_code = CIC_DEFAULT_MID_CODE;

static void bsp_gpio_buttons(void)
{
    GPIO_InitTypeDef g = {0};

    g.Pin  = GPIO_PIN_11 | GPIO_PIN_12;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &g);

    g.Pin  = GPIO_PIN_10 | GPIO_PIN_11;
    HAL_GPIO_Init(GPIOB, &g);
}

/* Preload the midpoint code and only then enable the channels.
 *
 * HAL_DAC_Start() enables the channel with whatever is in DHR, which is 0 after
 * reset. The original order therefore produced this power-up sequence on PA4/PA5:
 *
 *     high-Z -> 0 V -> 0 V/1.65 V (CH1 updated first) -> 1.65 V/1.65 V
 *
 * The 0 V step and the temporary 1.65 V differential kick the Howland current
 * source out of its linear range; with a floating/mirrored front end it can stay
 * saturated, leaving a large DC voltage across the load even though the DACs
 * eventually settle at the midpoint. Writing DHR before setting EN makes the
 * outputs come up directly at 1.65 V, with no 0 V step at all. */
void BSP_DacPreload(void)
{
    (void)HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, CIC_DAC_MID_CODE);
    (void)HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_2, DAC_ALIGN_12B_R, CIC_VREF_CODE);
    (void)HAL_DAC_Start(&hdac1, DAC_CHANNEL_1);
    (void)HAL_DAC_Start(&hdac1, DAC_CHANNEL_2);
}

void BSP_Init(void)
{
    bsp_gpio_buttons();

    /* DWT cycle counter: 1 us time base for the software pulse sequencer.
     * This does not depend on TIM2 or its compare interrupts. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* DAC: channel 2 is the fixed 1.65 V reference, channel 1 is the stimulus. */
    BSP_DacPreload();

    /* ADC calibration and DMA setup. */
    (void)HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);

    __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_DMAMUX1_CLK_ENABLE();

    hdma_adc1.Instance                 = DMA1_Channel1;
    hdma_adc1.Init.Request             = DMA_REQUEST_ADC1;
    hdma_adc1.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode                = DMA_NORMAL;
    hdma_adc1.Init.Priority            = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(&hdma_adc1) != HAL_OK) {
        Error_Handler();
    }
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);

    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

    /* TIM2: 1 us phase timer, one-pulse mode. */
    __HAL_RCC_TIM2_CLK_ENABLE();
    TIM2->CR1  = 0;
    TIM2->PSC  = 47;                 /* 48 MHz / 48 = 1 MHz */
    TIM2->ARR  = 0xFFFFFFFFU;
    TIM2->DIER = 0;
    TIM2->SR   = 0;
    HAL_NVIC_SetPriority(TIM2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);

    /* TIM3: 1 MHz ADC trigger (TRGO update). */
    __HAL_RCC_TIM3_CLK_ENABLE();
    TIM3->CR1  = 0;
    TIM3->PSC  = 0;
    TIM3->ARR  = 47;                 /* 48 MHz / 48 = 1 MHz */
    TIM3->CR2  = TIM_CR2_MMS_1;      /* update event -> TRGO */
    TIM3->EGR  = TIM_EGR_UG;
    TIM3->SR   = 0;

    BSP_SetDacCode(CIC_DAC_MID_CODE);
}

void BSP_SetDacCode(uint16_t code)
{
    if (code > 4095U) code = 4095U;
    (void)HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, code);
}

void BSP_SetAnodalCode(uint16_t code)
{
    if (code > 4095U) code = 4095U;
    s_anod_code = code;
}

void BSP_SetCathodalCode(uint16_t code)
{
    if (code > 4095U) code = 4095U;
    s_cath_code = code;
}

void BSP_StartAdcDma(uint16_t *buf, uint32_t n)
{
    s_adc_done  = 0;
    s_adc_error = 0;

    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)buf, n) != HAL_OK) {
        s_adc_error = 1;
        return;
    }
    TIM3->CNT = 0;
    TIM3->CR1 |= TIM_CR1_CEN;
}

void BSP_StopAdcDma(void)
{
    TIM3->CR1 &= ~TIM_CR1_CEN;
    (void)HAL_ADC_Stop_DMA(&hadc1);
}

bool BSP_AdcDone(void)  { return s_adc_done != 0U; }
bool BSP_AdcError(void) { return s_adc_error != 0U; }

uint32_t BSP_AdcCount(void)
{
    uint32_t left = hdma_adc1.Instance->CNDTR;
    return (left <= CIC_ADC_N) ? (CIC_ADC_N - left) : 0U;
}

void BSP_Tim2Start(uint16_t tp_us, uint16_t td_us, uint16_t ta_us)
{
    uint32_t total = (uint32_t)tp_us + td_us + ta_us;

    s_tim2_done = 0;
    TIM2->CR1  = 0;
    TIM2->DIER = 0;
    TIM2->PSC  = 47;
    TIM2->ARR  = total + 20U;
    TIM2->CCR1 = tp_us;
    TIM2->CCR2 = (uint32_t)tp_us + td_us;
    TIM2->CCR3 = total;
    TIM2->CCMR1 = 0;
    TIM2->CCMR2 = 0;
    /* Enable the compare channels. Without CC1E/CC2E/CC3E the compare-match
     * flags (CC1IF/CC2IF/CC3IF) are never generated, so the CC1/CC2/CC3
     * interrupts that produce the mid -> anode -> mid transitions never run
     * and the DAC stays at the phase-1 code (no negative phase). */
    TIM2->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;
    TIM2->CNT  = 0;
    TIM2->EGR  = TIM_EGR_UG;
    TIM2->SR   = 0;
    TIM2->DIER = TIM_DIER_CC1IE | TIM_DIER_CC2IE | TIM_DIER_CC3IE | TIM_DIER_UIE;
    TIM2->CR1  = TIM_CR1_OPM;
    BSP_SetDacCode(s_cath_code);
    TIM2->CR1 |= TIM_CR1_CEN;
}

void BSP_Tim2Stop(void)
{
    TIM2->CR1  &= ~TIM_CR1_CEN;
    TIM2->DIER  = 0;
    BSP_SetDacCode(CIC_DAC_MID_CODE);
}

bool BSP_Tim2Done(void) { return s_tim2_done != 0U; }

void BSP_Tim2IRQHandler(void)
{
    uint32_t sr = TIM2->SR;

    if ((sr & TIM_SR_CC1IF) != 0U) {
        TIM2->SR = ~TIM_SR_CC1IF;
        BSP_SetDacCode(CIC_DAC_MID_CODE);
    }
    if ((sr & TIM_SR_CC2IF) != 0U) {
        TIM2->SR = ~TIM_SR_CC2IF;
        BSP_SetDacCode(s_anod_code);
    }
    if ((sr & TIM_SR_CC3IF) != 0U) {
        TIM2->SR = ~TIM_SR_CC3IF;
        BSP_SetDacCode(CIC_DAC_MID_CODE);
    }
    if ((sr & TIM_SR_UIF) != 0U) {
        TIM2->SR = ~TIM_SR_UIF;
        TIM2->CR1 &= ~TIM_CR1_CEN;
        TIM2->DIER = 0;
        s_tim2_done = 1;
    }
}

void BSP_DelayMs(uint32_t ms)
{
    HAL_Delay(ms);
}

void BSP_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);
    while ((DWT->CYCCNT - start) < ticks) { }
}

void BSP_PulseSequence(uint16_t tp_us, uint16_t td_us, uint16_t ta_us)
{
    /* Blocking software pulse: cathode -> mid -> anode -> mid.
     * The ADC/DMA keep running in the background, so the waveform is still
     * sampled at 1 MSPS; only the DAC update times are CPU-timed. This does
     * not use TIM2 or its compare interrupts. */
    BSP_SetDacCode(s_cath_code);
    BSP_DelayUs(tp_us);
    BSP_SetDacCode(CIC_DAC_MID_CODE);
    BSP_DelayUs(td_us);
    BSP_SetDacCode(s_anod_code);
    BSP_DelayUs(ta_us);
    BSP_SetDacCode(CIC_DAC_MID_CODE);
}

uint32_t BSP_Millis(void)
{
    return HAL_GetTick();
}

void BSP_Led(uint8_t n, bool on)
{
    GPIO_TypeDef *port;
    uint16_t pin;

    switch (n) {
    case 1: port = GPIOA; pin = GPIO_PIN_15; break;
    case 2: port = GPIOB; pin = GPIO_PIN_3;  break;
    case 3: port = GPIOB; pin = GPIO_PIN_4;  break;
    case 4: port = GPIOB; pin = GPIO_PIN_5;  break;
    default: return;
    }
    HAL_GPIO_WritePin(port, pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool BSP_Button(uint8_t n)
{
    GPIO_TypeDef *port;
    uint16_t pin;

    switch (n) {
    case 0: port = GPIOA; pin = GPIO_PIN_12; break; /* BTN1 */
    case 1: port = GPIOA; pin = GPIO_PIN_11; break; /* BTN2 */
    case 2: port = GPIOB; pin = GPIO_PIN_10; break; /* BTN3 */
    default: return false;
    }
    return HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET;
}

void BSP_SdSpiSpeed(bool fast)
{
    __HAL_SPI_DISABLE(&hspi2);
    hspi2.Init.BaudRatePrescaler = fast ? SPI_BAUDRATEPRESCALER_2
                                        : SPI_BAUDRATEPRESCALER_256;
    (void)HAL_SPI_Init(&hspi2);
}

void BSP_UartStartRx(void)
{
    USART1->CR1 |= USART_CR1_RXNEIE;
    HAL_NVIC_SetPriority(USART1_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

void BSP_UartSend(const char *s)
{
    (void)BSP_UartWrite(s, (uint16_t)strlen(s));
}

bool BSP_UartWrite(const void *data, uint16_t length)
{
    return HAL_UART_Transmit(&huart1, (const uint8_t *)data, length, 1000) == HAL_OK;
}

void BSP_UartIRQHandler(void)
{
    uint32_t isr = USART1->ISR;

    if ((isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) != 0U) {
        if ((isr & USART_ISR_RXNE) != 0U) {
            (void)USART1->RDR;
        }
        App_UartRxError();
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    } else if ((isr & USART_ISR_RXNE) != 0U) {
        App_UartRxByte((uint8_t)USART1->RDR);
    }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
        TIM3->CR1 &= ~TIM_CR1_CEN;
        s_adc_done = 1;
    }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
        TIM3->CR1 &= ~TIM_CR1_CEN;
        s_adc_error = 1;
    }
}
