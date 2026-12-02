/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "fdcan.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdio.h>
#include <string.h>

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

/* USER CODE BEGIN PV */

static volatile uint32_t fdcan_error_irq_count = 0;

/* ===================== Start Button ===================== */
static volatile uint8_t tx_started = 0;

static volatile uint8_t key_count = 0;
static volatile uint8_t key_latched = 0;

/* ===================== FDCAN TX Header ===================== */
static FDCAN_TxHeaderTypeDef TxHeader;


/* ===================== CAN TX Data ===================== */

/* ID = 0x0CFF2011 */
static uint8_t TxData_2011[8] =
{
    0x11, 0x11, 0x11, 0x11,
    0x11, 0x11, 0x11, 0x11
};

/* ID = 0x0CFF2022 */
static uint8_t TxData_2022[8] =
{
    0x22, 0x22, 0x22, 0x22,
    0x22, 0x22, 0x22, 0x22
};

/* ID = 0x0CFF2033 */
static uint8_t TxData_2033[8] =
{
    0x33, 0x33, 0x33, 0x33,
    0x33, 0x33, 0x33, 0x33
};

/* Sync Marker
 * 每次 START 時只送一次
 * ID = 0x0CFF20AA
 */
static uint8_t TxData_SYNC[8] =
{
    0xAA, 0xAA, 0xAA, 0xAA,
    0xAA, 0xAA, 0xAA, 0xAA
};


/* ===================== Timer Request Flags ===================== */

static volatile uint8_t tx_2011_req = 0;
static volatile uint8_t tx_2022_req = 0;
static volatile uint8_t tx_2033_req = 0;

/* START 時送一次 Sync Marker */
static volatile uint8_t tx_sync_req = 0;

/* Bus-Off flag */
static volatile uint8_t can_busoff = 0;

/* ===================== CAN Protocol Error Log ===================== */

#define CAN_ERROR_LOG_SIZE 64

typedef struct
{
    uint32_t time_ms;
    uint32_t tec;
    uint32_t rec;
    uint32_t lec;
} CAN_ProtocolErrorLog_t;

static volatile CAN_ProtocolErrorLog_t can_error_log[CAN_ERROR_LOG_SIZE];

static volatile uint16_t can_error_write = 0;
static volatile uint16_t can_error_read  = 0;

/* ===================== CAN Error Event ===================== */

typedef struct
{
    volatile uint8_t pending;

    volatile uint32_t time_ms;
    volatile uint32_t tec;
    volatile uint32_t rec;
    volatile uint32_t lec;

} CAN_ErrorEvent_t;

static CAN_ErrorEvent_t event_warning = {0};
static CAN_ErrorEvent_t event_passive = {0};
static CAN_ErrorEvent_t event_busoff  = {0};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

static void CAN_TxHeader_Init(void);

static HAL_StatusTypeDef CAN_Send(
    uint32_t id,
    uint8_t *data
);

static void CAN_UART_PrintEvent(
    const char *name,
    CAN_ErrorEvent_t *event
);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


/* ============================================================
 * FDCAN TX Header Initialization
 * ============================================================ */
static void CAN_TxHeader_Init(void)
{
    TxHeader.Identifier          = 0x0CFF2011;

    /* 0x0CFF20xx 是 29-bit Extended ID */
    TxHeader.IdType              = FDCAN_EXTENDED_ID;

    TxHeader.TxFrameType         = FDCAN_DATA_FRAME;

    /* DLC = 8 bytes */
    TxHeader.DataLength          = FDCAN_DLC_BYTES_8;

    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;

    /* Classic CAN，不使用 BRS */
    TxHeader.BitRateSwitch       = FDCAN_BRS_OFF;
    TxHeader.FDFormat            = FDCAN_CLASSIC_CAN;

    TxHeader.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker       = 0;
}


/* ============================================================
 * CAN Send
 * ============================================================ */
static HAL_StatusTypeDef CAN_Send(uint32_t id, uint8_t *data)
{
    /* Bus-Off 時不要繼續加入新的 TX Message */
    if (can_busoff)
    {
        return HAL_BUSY;
    }

    /* TX FIFO 沒有空間 */
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0)
    {
        return HAL_BUSY;
    }

    /* 更換本次傳送 ID */
    TxHeader.Identifier = id;

    return HAL_FDCAN_AddMessageToTxFifoQ(
        &hfdcan1,
        &TxHeader,
        data
    );
}

/* ============================================================
 * UART Error Event
 * ============================================================ */
static void CAN_UART_PrintEvent(
    const char *name,
    CAN_ErrorEvent_t *event)
{
    char buffer[128];
    int len;


    len = snprintf(
        buffer,
        sizeof(buffer),

        "[STATE] %s,T=%lu,TEC=%lu,REC=%lu,LEC=0x%lX\r\n",

        name,

        event->time_ms,
        event->tec,
        event->rec,
        event->lec
    );


    HAL_UART_Transmit(
        &huart1,
        (uint8_t *)buffer,
        len,
        20
    );


    event->pending = 0;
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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_FDCAN1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */


/* 初始化 CAN TX Header */
CAN_TxHeader_Init();


/* ============================================================
 * 不把 PCAN 傳來的封包存入 RX FIFO
 *
 * FDCAN 仍然是正常 CAN Node
 * 仍然會 ACK
 * ============================================================ */
if (HAL_FDCAN_ConfigGlobalFilter(
        &hfdcan1,
        FDCAN_REJECT,
        FDCAN_REJECT,
        FDCAN_REJECT_REMOTE,
        FDCAN_REJECT_REMOTE) != HAL_OK)
{
    Error_Handler();
}


/* 啟動 FDCAN */
if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
{
    Error_Handler();
}

/* ============================================================
 * Enable FDCAN Error Interrupt
 *
 * Error Status:
 * - Error Warning
 * - Error Passive
 * - Bus-Off
 *
 * Protocol Error:
 * - Arbitration Protocol Error
 * - Data Protocol Error
 *
 * Error Status:
 * HAL_FDCAN_ErrorStatusCallback()
 *
 * Protocol Error:
 * HAL_FDCAN_ErrorCallback()
 *
 * 讀取 STM32 FDCAN1 的 TEC / REC / LEC。
 * ============================================================ */
if (HAL_FDCAN_ActivateNotification(
        &hfdcan1,

        FDCAN_IT_ERROR_WARNING |
        FDCAN_IT_ERROR_PASSIVE |
        FDCAN_IT_BUS_OFF |
        FDCAN_IT_ARB_PROTOCOL_ERROR |
        FDCAN_IT_DATA_PROTOCOL_ERROR,
        0) != HAL_OK)
{
    Error_Handler();
}


/* ============================================================
 * 啟動 TIM3 Interrupt
 *
 * TIM3 開機就開始跑：
 * 尚未按 KEY_1 時只負責掃描按鍵
 * 按下 KEY_1 後才開始產生 CAN TX Request
 * ============================================================ */
if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
{
    Error_Handler();
}
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
{
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

   /* ==========================================================
    * Sync Marker
    *
    * 每次 START 時只送一次
    *
    * ID   = 0x0CFF20AA
    * DATA = AA AA AA AA AA AA AA AA
    * ========================================================== */
    if (tx_sync_req)
    {
        if (CAN_Send(
                0x0CFF20AA,
                TxData_SYNC) == HAL_OK)
        {
            tx_sync_req = 0;

            /* 同時在 UART 記錄 STM32 的時間 */
            {
                char buffer[64];
                int len;

                len = snprintf(
                    buffer,
                    sizeof(buffer),
                    "[SYNC] T=%lu\r\n",
                    HAL_GetTick()
                );

                HAL_UART_Transmit(
                    &huart1,
                    (uint8_t *)buffer,
                    len,
                    20
                );
            }
        }
    }
  /* ==========================================================
   * ID = 0x0CFF2011
   * DATA = 11 11 11 11 11 11 11 11
   * ========================================================== */
  if (tx_2011_req)
  {
      tx_2011_req = 0;

      CAN_Send(
          0x0CFF2011,
          TxData_2011
      );
  }


  /* ==========================================================
   * ID = 0x0CFF2022
   * DATA = 22 22 22 22 22 22 22 22
   * ========================================================== */
  if (tx_2022_req)
  {
      tx_2022_req = 0;

      CAN_Send(
          0x0CFF2022,
          TxData_2022
      );
  }


  /* ==========================================================
   * ID = 0x0CFF2033
   * DATA = 33 33 33 33 33 33 33 33
   * ========================================================== */
  if (tx_2033_req)
  {
      tx_2033_req = 0;

      CAN_Send(
          0x0CFF2033,
          TxData_2033
      );
  }

  /* ==========================================================
   * CAN Error Events
   * ========================================================== */

  if (event_warning.pending)
  {
      CAN_UART_PrintEvent(
          "ERROR_WARNING",
          &event_warning
      );
  }


  if (event_passive.pending)
  {
      CAN_UART_PrintEvent(
          "ERROR_PASSIVE",
          &event_passive
      );
  }


  if (event_busoff.pending)
  {
      CAN_UART_PrintEvent(
          "BUS_OFF",
          &event_busoff
      );
  }

   /* ==========================================================
    * CAN Protocol Error UART Output
    *
    * FDCAN Error 中斷發生時，Error Callback 會先將：
    *
    * TIME = 錯誤發生時間
    * TEC  = STM32 FDCAN1 Transmit Error Counter
    * REC  = STM32 FDCAN1 Receive Error Counter
    * LEC  = Last Error Code
    *
    * 存入 can_error_log[] Buffer。
    *
    * main loop 再從 Buffer 取出資料，
    * 經 USART1 → RS232 傳送至 PC。
    *
    * UART 不在中斷內執行，避免阻塞 FDCAN Error Interrupt。
    * ========================================================== */
    if (can_error_read != can_error_write)
    {
        CAN_ProtocolErrorLog_t log;
        char buffer[128];
        int len;


        /* ======================================================
        * Read One Error Log From Buffer
        * ====================================================== */
        log.time_ms =
            can_error_log[can_error_read].time_ms;

        log.tec =
            can_error_log[can_error_read].tec;

        log.rec =
            can_error_log[can_error_read].rec;

        log.lec =
            can_error_log[can_error_read].lec;


        /* ======================================================
        * Move To Next Error Log
        * ====================================================== */
        can_error_read =
            (can_error_read + 1) %
            CAN_ERROR_LOG_SIZE;


        /* ======================================================
        * Format UART Message
        *
        * Example:
        * [ERROR] T=1530,TEC=8,REC=0,LEC=0x3
        * ====================================================== */
        len = snprintf(
            buffer,
            sizeof(buffer),

            "[ERROR] T=%lu,TEC=%lu,REC=%lu,LEC=0x%lX\r\n",

            log.time_ms,
            log.tec,
            log.rec,
            log.lec
        );


        /* ======================================================
        * USART1 -> RS232 -> PC
        * ====================================================== */
        HAL_UART_Transmit(
            &huart1,
            (uint8_t *)buffer,
            len,
            20
        );
    }
}
  /* USER CODE END 3 */
}
/work
/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 96;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 10;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* ============================================================
 * TIM3 Period Elapsed Callback
 *
 * TIM3 period = 10 ms
 *
 * KEY_1 = PE10
 * 按下 = LOW
 *
 * 未按 KEY_1：
 *   只掃描按鍵，不傳 CAN
 *
 * 按下 KEY_1 約 30 ms 後：
 *   開始 CAN 傳送
 *
 * 0x0CFF2011 = 10 ms
 * 0x0CFF2022 = 50 ms
 * 0x0CFF2033 = 100 ms
 * ============================================================ */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    static uint8_t count_50ms  = 0;
    static uint8_t count_100ms = 0;

    uint8_t just_started = 0;


    if (htim->Instance == TIM3)
    {
        /* =====================================================
         * KEY_1 Debounce
         *
         * PE10
         * 按下 = LOW
         *
         * TIM3 每 10 ms 執行一次
         * 連續 3 次 LOW = 約 30 ms
         * ===================================================== */
        if (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_10) == GPIO_PIN_RESET)
        {
            if (key_count < 3)
            {
                key_count++;
            }

            if ((key_count >= 3) && (key_latched == 0))
            {
                key_latched = 1;

                /* 每按一次切換 START / STOP */
                tx_started ^= 1;

                /* 所有週期重新從 0 開始 */
                count_50ms  = 0;
                count_100ms = 0;

                /* 清除尚未處理的週期傳送 Request */
                tx_2011_req = 0;
                tx_2022_req = 0;
                tx_2033_req = 0;


                /* =====================================================
                * START
                * ===================================================== */
                if (tx_started)
                {
                    /*
                    * 每次 STOP → START
                    * 先要求送一個 Sync Marker
                    */
                    tx_sync_req = 1;

                    just_started = 1;
                }


                /* =====================================================
                * STOP
                * ===================================================== */
                else
                {
                    /*
                    * STOP 時不要送 Sync Marker
                    */
                    tx_sync_req = 0;
                }
                            }
                        }
                        else
                        {
                            /* KEY_1 放開 */
                            key_count = 0;
                            key_latched = 0;
                        }


        /* =====================================================
         * 尚未按下 KEY_1
         *
         * Timer 繼續執行，用來掃描按鍵
         * 但不產生 CAN TX Request
         * ===================================================== */
        if (!tx_started)
        {
            return;
        }


        /* 剛啟動的這一次先不計算傳送週期 */
        if (just_started)
        {
            return;
        }


        /* =====================================================
         * 0x0CFF2011
         * 10 ms
         * ===================================================== */
        tx_2011_req = 1;


        /* =====================================================
         * 0x0CFF2022
         * 50 ms
         * ===================================================== */
        count_50ms++;

        if (count_50ms >= 5)
        {
            count_50ms = 0;

            tx_2022_req = 1;
        }


        /* =====================================================
         * 0x0CFF2033
         * 100 ms
         * ===================================================== */
        count_100ms++;

        if (count_100ms >= 10)
        {
            count_100ms = 0;

            tx_2033_req = 1;
        }
    }
}


/* ============================================================
 * FDCAN Error Status Callback
 *
 * 只記錄「進入」錯誤狀態：
 * Error Warning
 * Error Passive
 * Bus-Off
 *
 * 離開狀態時不輸出，讓 UART 顯示更直觀。
 * ============================================================ */
void HAL_FDCAN_ErrorStatusCallback(
    FDCAN_HandleTypeDef *hfdcan,
    uint32_t ErrorStatusITs)
{
    FDCAN_ErrorCountersTypeDef error_counter;
    FDCAN_ProtocolStatusTypeDef protocol;


    /* 只處理 FDCAN1 */
    if (hfdcan->Instance != FDCAN1)
    {
        return;
    }


    /* 取得 TEC / REC */
    HAL_FDCAN_GetErrorCounters(
        hfdcan,
        &error_counter
    );


    /* 取得目前 FDCAN Error State / LEC */
    HAL_FDCAN_GetProtocolStatus(
        hfdcan,
        &protocol
    );


    /* ========================================================
     * Error Warning
     * 只記錄進入 Warning
     * ======================================================== */
    if (ErrorStatusITs & FDCAN_IT_ERROR_WARNING)
    {
        if (protocol.Warning)
        {
            event_warning.time_ms =
                HAL_GetTick();

            event_warning.tec =
                error_counter.TxErrorCnt;

            event_warning.rec =
                error_counter.RxErrorCnt;

            event_warning.lec =
                protocol.LastErrorCode;

            event_warning.pending = 1;
        }
    }


    /* ========================================================
     * Error Passive
     * 只記錄進入 Error Passive
     * ======================================================== */
    if (ErrorStatusITs & FDCAN_IT_ERROR_PASSIVE)
    {
        if (protocol.ErrorPassive)
        {
            event_passive.time_ms =
                HAL_GetTick();

            event_passive.tec =
                error_counter.TxErrorCnt;

            event_passive.rec =
                error_counter.RxErrorCnt;

            event_passive.lec =
                protocol.LastErrorCode;

            event_passive.pending = 1;
        }
    }


    /* ========================================================
     * Bus-Off
     * ======================================================== */
    if (ErrorStatusITs & FDCAN_IT_BUS_OFF)
    {
        if (protocol.BusOff)
        {
            can_busoff = 1;

            event_busoff.time_ms =
                HAL_GetTick();

            event_busoff.tec =
                error_counter.TxErrorCnt;

            event_busoff.rec =
                error_counter.RxErrorCnt;

            event_busoff.lec =
                protocol.LastErrorCode;

            event_busoff.pending = 1;
        }
    }
}


/* ============================================================
 * FDCAN Protocol Error Callback
 * ============================================================ */
void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *hfdcan)
{
    FDCAN_ErrorCountersTypeDef error_counter;
    FDCAN_ProtocolStatusTypeDef protocol;

    uint16_t next;


    /* ========================================================
     * Only Handle FDCAN1
     * ======================================================== */
    if (hfdcan->Instance != FDCAN1)
    {
        return;
    }

    fdcan_error_irq_count++;


    /* ========================================================
     * Get TEC / REC
     * ======================================================== */
    HAL_FDCAN_GetErrorCounters(
        hfdcan,
        &error_counter
    );


    /* ========================================================
     * Get Protocol Status / LEC
     * ======================================================== */
    HAL_FDCAN_GetProtocolStatus(
        hfdcan,
        &protocol
    );


    /* ========================================================
     * Calculate Next Buffer Position
     * ======================================================== */
    next =
        (can_error_write + 1) %
        CAN_ERROR_LOG_SIZE;


    /* ========================================================
     * Save Protocol Error
     * ======================================================== */
    if (next != can_error_read)
    {
        can_error_log[can_error_write].time_ms =
            HAL_GetTick();

        can_error_log[can_error_write].tec =
            error_counter.TxErrorCnt;

        can_error_log[can_error_write].rec =
            error_counter.RxErrorCnt;

        can_error_log[can_error_write].lec =
            protocol.LastErrorCode;

        can_error_write = next;
    }
}


/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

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
#ifdef USE_FULL_ASSERT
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
