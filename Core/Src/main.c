/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "fir.h"
#include <string.h>
#include <limits.h>
#include <stdint.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

DAC_HandleTypeDef hdac1;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_tx;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_DAC1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */
#define MODE_SWITCH  0U
#define MODE_TRACK   1U
#define MODE_SAR     2U
#define MODE_RAW     3U
#define MODE_SD      4U
#define MODE_ADC_AUTO 5U
#define UART_TX_RING_SIZE 4096U
#define UART_TX_RING_MASK (UART_TX_RING_SIZE - 1U)
#define UART_TX_BURST_MIN 96U

/* TRACK ADC: internal TIM4 1/10/50 kHz. SAR/RAW/SD: external PB3/SD_CLK.
 * ADC_AUTO: ADC1 triggered directly by TIM4 TRGO at 20/350 Sa/s.
 * TIM2: short DAC latch delays; TIM3: status LEDs. */
static volatile uint8_t appMode = MODE_TRACK;
static volatile uint8_t trackingStreamEnabled = 1U; // Tracking UART stream active immediately after reset
static volatile uint16_t decRatio = 32U;
static uint8_t rxData = 0;
static volatile uint8_t pendingCommand = 0;

/* 1-bit sigma-delta moving average (exact integer accumulator). */
typedef struct {
    uint32_t bits[32];
    int32_t sum;
    uint16_t index;
    uint16_t count;
} MA1_t;
static MA1_t ma1;

typedef struct {
    uint32_t i1, i2, i3;
    uint32_t d1, d2, d3;
    uint16_t phase;
} SINC3_t;
static SINC3_t sinc3;

static volatile uint8_t samplePending = 0;
static volatile uint8_t adcReady = 0;
static volatile uint16_t sampleRatio = 32U;
static volatile int32_t sampleSincRaw = 0;
static volatile int32_t sampleMaSum = 0;
static volatile uint16_t sampleMaCount = 0;
static volatile uint16_t sampleAdc = 0;
static volatile uint32_t sampleStartMs = 0;
volatile uint32_t appDroppedSamples = 0;
volatile uint32_t appDroppedUartLines = 0;
volatile uint32_t appAdcErrors = 0;

/* The active mode is the only producer: TRACK in TIM4, RAW in EXTI,
 * SAR/SD in foreground, ADC_AUTO in ADC completion IRQ.
 * DMA reads only txTail..txTail+txActive. */
static uint8_t txRing[UART_TX_RING_SIZE];
static volatile uint16_t txHead = 0;
static volatile uint16_t txTail = 0;
static volatile uint16_t txActive = 0;
static volatile uint8_t txBusy = 0;
static uint32_t txLastStartMs = 0;

static int32_t adcTrackingCount = 0;
static volatile uint16_t uartRxLed = 0;
static volatile uint16_t uartTxLed = 0;

static void writeDACcode(uint8_t code);
static void appChangeMode(uint8_t cmd);
static void appProcessOutput(void);
static void appUartService(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void appResetFilters(uint16_t R){
    memset(&sinc3, 0, sizeof(sinc3));
    memset(&ma1, 0, sizeof(ma1));
    decRatio = R;
    FIR_SetDecimation(R);
}

/* CIC/SINC3: modulo 2^32 arithmetic, three integrators and combs. */
static inline uint8_t sinc3PushBit(int32_t v, uint16_t R, int32_t *out){
    sinc3.i1 += (uint32_t)v;
    sinc3.i2 += sinc3.i1;
    sinc3.i3 += sinc3.i2;
    if(++sinc3.phase < R) return 0U;
    sinc3.phase = 0;
    uint32_t c1 = sinc3.i3 - sinc3.d1; sinc3.d1 = sinc3.i3;
    uint32_t c2 = c1 - sinc3.d2;      sinc3.d2 = c1;
    uint32_t c3 = c2 - sinc3.d3;      sinc3.d3 = c2;
    *out = (c3 <= INT32_MAX) ? (int32_t)c3 : (int32_t)((int64_t)c3 - 4294967296LL);
    return 1U;
}

static inline void ma1PushBit(uint8_t bit, uint16_t R){
    uint16_t idx = ma1.index;
    uint32_t mask = 1UL << (idx & 31U);
    uint32_t *word = &ma1.bits[idx >> 5];
    if(ma1.count == R) ma1.sum -= ((*word & mask) != 0U) ? 1 : -1;
    else ma1.count++;
    if(bit){ *word |= mask; ma1.sum++; }
    else { *word &= ~mask; ma1.sum--; }
    ma1.index = (uint16_t)((idx + 1U) & (R - 1U));
}

static uint8_t txQueueBytes(const uint8_t *data, uint16_t len){
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint16_t occupied = (uint16_t)(txHead - txTail);
    if(len > (uint16_t)(UART_TX_RING_SIZE - occupied)){
        appDroppedUartLines++;
        __set_PRIMASK(primask);
        return 0U;
    }
    for(uint16_t i = 0; i < len; i++) txRing[(uint16_t)(txHead + i) & UART_TX_RING_MASK] = data[i];
    txHead = (uint16_t)(txHead + len);
    __set_PRIMASK(primask);
    return 1U;
}

/* Coalesce short records so RAW mode does not cause one DMA IRQ per bit. */
static void appUartService(void){
    if(txBusy) return;
    uint16_t count = (uint16_t)(txHead - txTail);
    if(count == 0U) return;
    uint32_t now = HAL_GetTick();
    if(count < UART_TX_BURST_MIN && (uint32_t)(now - txLastStartMs) < 2U) return;
    uint16_t len = (uint16_t)(UART_TX_RING_SIZE - (txTail & UART_TX_RING_MASK));
    if(len > count) len = count;
    if(len > 1024U) len = 1024U;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if(txBusy){ __set_PRIMASK(primask); return; }
    txActive = len;
    txBusy = 1;
    __set_PRIMASK(primask);
    if(HAL_UART_Transmit_DMA(&huart1, &txRing[txTail & UART_TX_RING_MASK], len) != HAL_OK){
        primask = __get_PRIMASK(); __disable_irq(); txBusy = 0; __set_PRIMASK(primask);
    }else txLastStartMs = now;
}

/* Compact signed ASCII; output buffer must have >=12 bytes free. */
static uint16_t lineAppendInt(uint8_t *dst, uint16_t pos, int32_t value){
    char digits[10];
    uint8_t n = 0;
    uint32_t v;
    if(value < 0){ dst[pos++] = '-'; v = (uint32_t)(-(int64_t)value); }
    else { dst[pos++] = '+'; v = (uint32_t)value; }
    do { digits[n++] = (char)('0' + v % 10U); v /= 10U; } while(v);
    while(n) dst[pos++] = (uint8_t)digits[--n];
    return pos;
}

static void appProcessOutput(void){
    if(!samplePending) return;
    if(!adcReady){
        if((uint32_t)(HAL_GetTick() - sampleStartMs) > 10U){
            HAL_ADC_Stop_IT(&hadc1);
            uint32_t primask = __get_PRIMASK(); __disable_irq();
            samplePending = 0; adcReady = 0; appAdcErrors++;
            __set_PRIMASK(primask);
        }
        return;
    }
    uint8_t mode = appMode;
    uint8_t line[64];
    uint16_t pos = 0;
    int32_t adc = (int32_t)sampleAdc;
    pos = lineAppendInt(line, pos, adc);
    line[pos++] = ' ';
    if(mode == MODE_SAR){
        line[pos++] = '0'; line[pos++] = ' '; line[pos++] = '0';
    }else if(mode == MODE_SD){
        uint16_t R = sampleRatio;
        int32_t fir = FIR_GetOutput();
        int32_t sinc = (int32_t)(((int64_t)sampleSincRaw * 10000LL) / ((int64_t)R * R * R));
        int32_t ma = ((int32_t)sampleMaSum * 10000) / (int32_t)sampleMaCount;
        pos = lineAppendInt(line, pos, sinc); line[pos++] = ' ';
        pos = lineAppendInt(line, pos, ma);   line[pos++] = ' ';
        pos = lineAppendInt(line, pos, fir);
    }
    line[pos++] = '\r'; line[pos++] = '\n';
    if(mode == MODE_SAR || mode == MODE_SD) (void)txQueueBytes(line, pos);
    uint32_t primask = __get_PRIMASK(); __disable_irq();
    samplePending = 0;
    adcReady = 0;
    __set_PRIMASK(primask);
}

/* TIM4 must be stopped before changing its time base. UG loads the buffered
 * prescaler immediately. Do this before arming the ADC to avoid a false sample. */
static void appConfigureTIM4(uint16_t psc, uint16_t arr, uint32_t trgo){
    TIM_MasterConfigTypeDef master = {0};
    htim4.Init.Prescaler = psc;
    htim4.Init.Period = arr;
    __HAL_TIM_SET_PRESCALER(&htim4, psc);
    __HAL_TIM_SET_AUTORELOAD(&htim4, arr);
    htim4.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_SET_COUNTER(&htim4, 0U);
    __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
    HAL_NVIC_ClearPendingIRQ(TIM4_IRQn);
    master.MasterOutputTrigger = trgo;
    master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if(HAL_TIMEx_MasterConfigSynchronization(&htim4, &master) != HAL_OK) Error_Handler();
}

static void appChangeMode(uint8_t cmd){
    uint8_t newMode;
    uint16_t newRatio = 32U;
    uint16_t timerPsc = 167U;
    uint16_t timerArr = 999U;
    switch(cmd){
        case 'h': newMode = MODE_SAR; break; // PB3 external clock, max 5 kHz
        case 'i': newMode = MODE_RAW; break; // PB3 external clock, max 50 kHz
        case 'j': newMode = MODE_SD; newRatio = 32U; break;
        case 'k': newMode = MODE_SD; newRatio = 64U; break;
        case 'l': newMode = MODE_SD; newRatio = 128U; break;
        case 'm': newMode = MODE_SD; newRatio = 256U; break;
        case 'n': newMode = MODE_SD; newRatio = 512U; break;
        case 'o': newMode = MODE_SD; newRatio = 1024U; break;
        case 'r': newMode = MODE_TRACK; timerArr = 999U; break; // TIM4: 1 kHz
        case 's': newMode = MODE_TRACK; timerArr = 99U;  break; // TIM4: 10 kHz
        case 't': newMode = MODE_TRACK; timerArr = 19U;  break; // TIM4: 50 kHz
        case 'u': newMode = MODE_ADC_AUTO; timerPsc = 2399U; timerArr = 3499U; break; // 20 Sa/s
        case 'v': newMode = MODE_ADC_AUTO; timerPsc = 2399U; timerArr = 199U;  break; // 350 Sa/s
        default: return;
    }
    if(newMode != MODE_TRACK && newMode != MODE_ADC_AUTO && appMode == newMode &&
       (newMode != MODE_SD || decRatio == newRatio)) return;
    uint8_t oldMode = appMode;

    /* Suppress both acquisition ISRs while changing clocks and resetting filters. */
    uint32_t primask = __get_PRIMASK(); __disable_irq();
    appMode = MODE_SWITCH;
    trackingStreamEnabled = 0U;
    __set_PRIMASK(primask);
    HAL_NVIC_DisableIRQ(EXTI3_IRQn); // Neither internal timer mode needs external clock
    (void)HAL_TIM_Base_Stop_IT(&htim4);
    if(HAL_ADC_Stop_IT(&hadc1) != HAL_OK) Error_Handler();
    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_EOC | ADC_FLAG_EOS | ADC_FLAG_OVR);
    HAL_NVIC_ClearPendingIRQ(ADC1_2_IRQn);

    primask = __get_PRIMASK(); __disable_irq();
    samplePending = 0U; adcReady = 0U;
    /* Let an active DMA finish; remove any older records from the queue. */
    txHead = (uint16_t)(txTail + (txBusy ? txActive : 0U));
    __set_PRIMASK(primask);

    /* Restore software triggering before returning to SAR/SD. No change to
     * channel, resolution, sampling time, or any of the ADC filter settings. */
    if((oldMode == MODE_ADC_AUTO) != (newMode == MODE_ADC_AUTO)){
        hadc1.Init.ExternalTrigConv = (newMode == MODE_ADC_AUTO) ? ADC_EXTERNALTRIG_T4_TRGO : ADC_SOFTWARE_START;
        hadc1.Init.ExternalTrigConvEdge = (newMode == MODE_ADC_AUTO) ? ADC_EXTERNALTRIGCONVEDGE_RISING : ADC_EXTERNALTRIGCONVEDGE_NONE;
        if(HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();
    }

    if(newMode == MODE_SD) appResetFilters(newRatio);
    __HAL_GPIO_EXTI_CLEAR_IT(SD_CLK_Pin);
    HAL_NVIC_ClearPendingIRQ(EXTI3_IRQn);
    if(newMode == MODE_TRACK){
        appConfigureTIM4(timerPsc, timerArr, TIM_TRGO_RESET);
        appMode = MODE_TRACK;
        trackingStreamEnabled = 1U;
        if(HAL_TIM_Base_Start_IT(&htim4) != HAL_OK) Error_Handler();
    }else if(newMode == MODE_ADC_AUTO){
        appConfigureTIM4(timerPsc, timerArr, TIM_TRGO_UPDATE);
        appMode = MODE_ADC_AUTO;
        /* Arm ADC once; each TIM4 update triggers exactly one conversion.
         * Timer IRQ is not enabled. ADC completion IRQ queues the sample. */
        if(HAL_ADC_Start_IT(&hadc1) != HAL_OK) Error_Handler();
        if(HAL_TIM_Base_Start(&htim4) != HAL_OK) Error_Handler();
    }else{
        appMode = newMode; // EXTI3 handles SAR, RAW and SD
        HAL_NVIC_EnableIRQ(EXTI3_IRQn);
    }
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart){
    if(huart != &huart1) return;
    pendingCommand = rxData;
    uartRxLed = 30U;
    (void)HAL_UART_Receive_IT(&huart1, &rxData, 1U);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart){
    if(huart != &huart1) return;
    txTail = (uint16_t)(txTail + txActive);
    txActive = 0U;
    txBusy = 0U;
    uartTxLed = 30U;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc){
    if(hadc != &hadc1) return;
    uint16_t value = (uint16_t)HAL_ADC_GetValue(hadc);
    uint8_t mode = appMode;
    if(mode == MODE_ADC_AUTO){
        /* One ASCII ADC code per sample, CRLF terminated (no filter columns). */
        uint8_t line[14];
        uint16_t pos = lineAppendInt(line, 0U, (int32_t)value);
        line[pos++] = '\r';
        line[pos++] = '\n';
        (void)txQueueBytes(line, pos);
    }else if(mode == MODE_SAR || mode == MODE_SD){
        sampleAdc = value;
        adcReady = 1U;
    }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc){
    if(hadc == &hadc1 && appMode == MODE_ADC_AUTO) appAdcErrors++;
}

static void myDelayUs(uint32_t time){
    htim2.Instance->CNT = 0;
    while(htim2.Instance->CNT < time) { }
}

static void writeGPIO(uint8_t pinNum, uint8_t state){
    GPIO_TypeDef *port;
    uint16_t pin;
    switch(pinNum){
        case 0: port=GPIO0_GPIO_Port; pin=GPIO0_Pin; break;
        case 1: port=GPIO1_GPIO_Port; pin=GPIO1_Pin; break;
        case 2: port=GPIO2_GPIO_Port; pin=GPIO2_Pin; break;
        case 3: port=GPIO3_GPIO_Port; pin=GPIO3_Pin; break;
        case 4: port=GPIO4_GPIO_Port; pin=GPIO4_Pin; break;
        case 5: port=GPIO5_GPIO_Port; pin=GPIO5_Pin; break;
        case 6: port=GPIO6_GPIO_Port; pin=GPIO6_Pin; break;
        case 7: port=GPIO7_GPIO_Port; pin=GPIO7_Pin; break;
        case 8: port=GPIO8_GPIO_Port; pin=GPIO8_Pin; break;
        case 9: port=GPIO9_GPIO_Port; pin=GPIO9_Pin; break;
        default: return;
    }
    HAL_GPIO_WritePin(port, pin, state ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void writeDACcode(uint8_t code){
    writeGPIO(4U, 0U);
    writeGPIO(3U, (uint8_t)((code & 1U) != 0U));
    writeGPIO(2U, (uint8_t)((code & 2U) != 0U));
    writeGPIO(1U, (uint8_t)((code & 4U) != 0U));
    writeGPIO(0U, (uint8_t)((code & 8U) != 0U));
    myDelayUs(1U);
    writeGPIO(4U, 1U);
    myDelayUs(1U);
}

static void adcTracking(void){
    if((SD_CNT_GPIO_Port->IDR & SD_CNT_Pin) != 0U) adcTrackingCount--;
    else adcTrackingCount++;
    if(adcTrackingCount < 0) adcTrackingCount = 0;
    if(adcTrackingCount > 15) adcTrackingCount = 15;
    writeDACcode((uint8_t)adcTrackingCount);
}

/* Only SAR, RAW and SD are clocked by falling edges on PB3/SD_CLK. */
void EXTI3_IRQHandler(void){
    if(__HAL_GPIO_EXTI_GET_IT(SD_CLK_Pin) == 0U) return;
    __HAL_GPIO_EXTI_CLEAR_IT(SD_CLK_Pin);
    uint8_t mode = appMode;
    if(mode != MODE_SAR && mode != MODE_RAW && mode != MODE_SD) return;

    uint8_t bit = ((SD_DOUT_GPIO_Port->IDR & SD_DOUT_Pin) != 0U) ? 1U : 0U;
    if(mode == MODE_RAW){
        uint8_t txt[2] = {bit ? '1' : '0', '\n'};
        (void)txQueueBytes(txt, 2U);
        return;
    }
    if(mode == MODE_SAR){
        if(samplePending){ appDroppedSamples++; return; }
        samplePending = 1U;
        adcReady = 0U;
        sampleStartMs = HAL_GetTick();
        if(HAL_ADC_Start_IT(&hadc1) != HAL_OK){ samplePending = 0U; appAdcErrors++; }
        return;
    }
    if(mode == MODE_SD){
        uint16_t R = decRatio;
        int32_t value = bit ? -1 : 1; // Original polarity: PB6=0 -> +1
        ma1PushBit((uint8_t)(value > 0), R);
        FIR_PushBit((uint8_t)(value > 0));
        int32_t sincValue = 0;
        if(!sinc3PushBit(value, R, &sincValue)) return;
        if(samplePending){ appDroppedSamples++; return; }
        sampleSincRaw = sincValue;
        sampleMaSum = ma1.sum;
        sampleMaCount = ma1.count;
        sampleRatio = R;
        FIR_CaptureOutput();
        samplePending = 1U;
        adcReady = 0U;
        sampleStartMs = HAL_GetTick();
        if(HAL_ADC_Start_IT(&hadc1) != HAL_OK){ samplePending = 0U; appAdcErrors++; }
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
    if(htim == &htim4){
        if(appMode == MODE_TRACK){
            adcTracking();
            if(trackingStreamEnabled){
                uint8_t code = (uint8_t)adcTrackingCount; // Original binary 0..15 protocol
                (void)txQueueBytes(&code, 1U);
            }
        }
        return;
    }
    if(htim != &htim3) return;
    if(uartRxLed){ uartRxLed--; HAL_GPIO_WritePin(LED_B_GPIO_Port, LED_B_Pin, GPIO_PIN_SET); }
    else HAL_GPIO_WritePin(LED_B_GPIO_Port, LED_B_Pin, GPIO_PIN_RESET);
    if(uartTxLed){ uartTxLed--; HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, GPIO_PIN_SET); }
    else HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, GPIO_PIN_RESET);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* No extra startup delay: start tracking stream immediately after peripheral init. */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_DAC1_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
  FIR_Init();
  FIR_SelectHighAttenuation(1U);  // FIR100 is always the fourth SD column
  appResetFilters(32U);
  HAL_TIM_Base_Start(&htim2);     // Short DAC latch timing
  HAL_TIM_Base_Start_IT(&htim3);  // Activity LEDs
  (void)HAL_UART_Receive_IT(&huart1, &rxData, 1U);
  appMode = MODE_TRACK;           // Startup: TIM4 tracking at 10 kHz, UART stream on
  trackingStreamEnabled = 1U;
  HAL_NVIC_DisableIRQ(EXTI3_IRQn); // No spurious external IRQ during tracking
  __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE);
  HAL_TIM_Base_Start_IT(&htim4);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint8_t cmd = pendingCommand;
    if(cmd){ pendingCommand = 0; appChangeMode(cmd); }
    appProcessOutput();
    appUartService();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 42;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV8;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_24CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief DAC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC1_Init(void)
{

  /* USER CODE BEGIN DAC1_Init 0 */

  /* USER CODE END DAC1_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC1_Init 1 */

  /* USER CODE END DAC1_Init 1 */

  /** DAC Initialization
  */
  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_Trigger2 = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC1_Init 2 */

  /* USER CODE END DAC1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 167;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4.294967295E9;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 167;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 99;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 9;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 16799;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 1500000;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO1_Pin|GPIO2_Pin|GPIO3_Pin|GPIO5_Pin
                          |GPIO6_Pin|GPIO7_Pin|GPIO8_Pin|GPIO9_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO0_Pin|GPIO4_Pin|LED_B_Pin|LED_G_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : GPIO1_Pin GPIO2_Pin GPIO3_Pin GPIO5_Pin
                           GPIO6_Pin GPIO7_Pin GPIO8_Pin GPIO9_Pin */
  GPIO_InitStruct.Pin = GPIO1_Pin|GPIO2_Pin|GPIO3_Pin|GPIO5_Pin
                          |GPIO6_Pin|GPIO7_Pin|GPIO8_Pin|GPIO9_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : GPIO0_Pin GPIO4_Pin LED_B_Pin LED_G_Pin */
  GPIO_InitStruct.Pin = GPIO0_Pin|GPIO4_Pin|LED_B_Pin|LED_G_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : SD_CLK_Pin */
  GPIO_InitStruct.Pin = SD_CLK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(SD_CLK_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : SD_CNT_Pin SD_DOUT_Pin */
  GPIO_InitStruct.Pin = SD_CNT_Pin|SD_DOUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);

}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
