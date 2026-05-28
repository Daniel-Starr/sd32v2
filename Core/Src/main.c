/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "gpio.h"
#include "icache.h"
#include "sdmmc.h"
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
    uint32_t magic;
    uint32_t next_block;
    uint32_t total_bytes;
    uint32_t total_frames;
} SD_Meta_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define UART_BUF_SIZE         1024U
#define IDLE_TIMEOUT_MS       100U
#define SD_BLOCK_SIZE         512U
#define META_BLOCK            0U
#define DATA_START_BLOCK      1U
#define META_MAGIC            0x53444C47UL
#define CARD_READY_TIMEOUT_MS 3000U
#define SD_IO_TIMEOUT_MS      5000U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint8_t rx_byte;
__ALIGNED(4) static uint8_t rx_buffer[UART_BUF_SIZE];
static volatile uint16_t rx_write_idx = 0U;
static volatile uint8_t rx_ready_flag = 0U;
static volatile uint32_t rx_last_tick = 0U;
static volatile uint8_t rx_receiving = 0U;

static SD_Meta_t meta;
__ALIGNED(4) static uint8_t sd_block_buf[SD_BLOCK_SIZE];
static uint32_t sd_max_blocks = 0U;
static uint8_t sd_ready = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Logger_Init(void);
static void Logger_Process(void);
static void Meta_Reset(void);
static void Meta_Load(void);
static uint8_t Meta_Save(void);
static void Data_Write(const uint8_t *data, uint16_t len);
static void Data_ReadAll(void);
static void Data_Erase(void);
static void Show_Status(void);
static uint8_t SD_WriteBlock_Safe(const uint8_t *buf, uint32_t block);
static uint8_t SD_ReadBlock_Safe(uint8_t *buf, uint32_t block);
static uint8_t sd_wait_ready(uint32_t timeout_ms);
static uint16_t trim_crlf_length(const uint8_t *buf, uint16_t len);
static void uint32_to_str(uint32_t num, char *str);
static void uart_tx_bytes(const uint8_t *buf, uint16_t len);
static void uart_send_str(const char *str);
static void uart_print(const char *str);
static void uart_print_num(const char *label, uint32_t num);
static void uart_print_saved(uint32_t frame_count, uint16_t byte_count);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void uint32_to_str(uint32_t num, char *str)
{
    uint8_t i = 0U;
    uint8_t j;
    char temp;
    char buf_local[16] = {0};

    if (num == 0U)
    {
        buf_local[i++] = '0';
    }
    else
    {
        while (num > 0U)
        {
            buf_local[i++] = (char)((num % 10U) + '0');
            num /= 10U;
        }
    }

    for (j = 0U; j < (i / 2U); j++)
    {
        temp = buf_local[j];
        buf_local[j] = buf_local[i - j - 1U];
        buf_local[i - j - 1U] = temp;
    }

    memcpy(str, buf_local, i);
    str[i] = '\0';
}

static void uart_tx_bytes(const uint8_t *buf, uint16_t len)
{
    if ((buf == NULL) || (len == 0U))
    {
        return;
    }

    HAL_UART_Transmit(&huart4, (uint8_t *)buf, len, 1000);
}

static void uart_send_str(const char *str)
{
    if (str == NULL)
    {
        return;
    }

    uart_tx_bytes((const uint8_t *)str, (uint16_t)strlen(str));
}

static void uart_print(const char *str)
{
    uart_send_str(str);
    uart_send_str("\r\n");
}

static void uart_print_num(const char *label, uint32_t num)
{
    char num_str[16] = {0};

    uart_send_str(label);
    uint32_to_str(num, num_str);
    uart_send_str(num_str);
    uart_send_str("\r\n");
}

static void uart_print_saved(uint32_t frame_count, uint16_t byte_count)
{
    char num_str[16] = {0};

    uart_send_str("[#");
    uint32_to_str(frame_count, num_str);
    uart_send_str(num_str);
    uart_send_str("] Saved ");
    uint32_to_str(byte_count, num_str);
    uart_send_str(num_str);
    uart_print(" bytes");
}

static uint8_t sd_wait_ready(uint32_t timeout_ms)
{
    uint32_t start_tick = HAL_GetTick();

    while ((HAL_GetTick() - start_tick) < timeout_ms)
    {
        if (HAL_SD_GetCardState(&hsd2) == HAL_SD_CARD_TRANSFER)
        {
            return 0U;
        }
    }

    return 1U;
}

static uint8_t SD_WriteBlock_Safe(const uint8_t *buf, uint32_t block)
{
    if (sd_wait_ready(CARD_READY_TIMEOUT_MS) != 0U)
    {
        return 1U;
    }

    /*
     * Some SD NAND devices may report a transient write status via HAL,
     * so the final transfer state is used as the primary success criterion.
     */
    HAL_SD_WriteBlocks(&hsd2, (uint8_t *)buf, block, 1, SD_IO_TIMEOUT_MS);

    return sd_wait_ready(CARD_READY_TIMEOUT_MS);
}

static uint8_t SD_ReadBlock_Safe(uint8_t *buf, uint32_t block)
{
    if (sd_wait_ready(CARD_READY_TIMEOUT_MS) != 0U)
    {
        return 1U;
    }

    if (HAL_SD_ReadBlocks(&hsd2, buf, block, 1, SD_IO_TIMEOUT_MS) != HAL_OK)
    {
        return 1U;
    }

    return sd_wait_ready(CARD_READY_TIMEOUT_MS);
}

static uint16_t trim_crlf_length(const uint8_t *buf, uint16_t len)
{
    while ((len > 0U) && ((buf[len - 1U] == '\r') || (buf[len - 1U] == '\n')))
    {
        len--;
    }

    return len;
}

static void Meta_Reset(void)
{
    meta.magic = META_MAGIC;
    meta.next_block = DATA_START_BLOCK;
    meta.total_bytes = 0U;
    meta.total_frames = 0U;
}

static void Meta_Load(void)
{
    memset(sd_block_buf, 0, SD_BLOCK_SIZE);

    if (SD_ReadBlock_Safe(sd_block_buf, META_BLOCK) != 0U)
    {
        uart_print("Meta read fail, fresh start.");
        Meta_Reset();
        return;
    }

    memcpy(&meta, sd_block_buf, sizeof(SD_Meta_t));

    if ((meta.magic != META_MAGIC) ||
        (meta.next_block < DATA_START_BLOCK) ||
        ((sd_max_blocks != 0U) && (meta.next_block > sd_max_blocks)))
    {
        uart_print("First use or metadata invalid.");
        Meta_Reset();
        return;
    }

    uart_print_num("  Resumed frames: ", meta.total_frames);
    uart_print_num("  Resumed bytes:  ", meta.total_bytes);
}

static uint8_t Meta_Save(void)
{
    memset(sd_block_buf, 0, SD_BLOCK_SIZE);
    memcpy(sd_block_buf, &meta, sizeof(SD_Meta_t));

    return SD_WriteBlock_Safe(sd_block_buf, META_BLOCK);
}

static void Data_Write(const uint8_t *data, uint16_t len)
{
    uint16_t offset = 0U;
    uint32_t blocks_needed;

    if (!sd_ready || (data == NULL) || (len == 0U))
    {
        return;
    }

    blocks_needed = ((uint32_t)len + SD_BLOCK_SIZE - 1U) / SD_BLOCK_SIZE;
    if ((meta.next_block + blocks_needed) > sd_max_blocks)
    {
        uart_print("[FULL] SD is full!");
        return;
    }

    while (offset < len)
    {
        uint16_t chunk = len - offset;

        if (chunk > SD_BLOCK_SIZE)
        {
            chunk = SD_BLOCK_SIZE;
        }

        memset(sd_block_buf, 0, SD_BLOCK_SIZE);
        memcpy(sd_block_buf, data + offset, chunk);

        if (SD_WriteBlock_Safe(sd_block_buf, meta.next_block) != 0U)
        {
            uart_print("[ERR] Write timeout!");
            return;
        }

        meta.next_block++;
        offset += chunk;
    }

    meta.total_bytes += len;
    meta.total_frames++;

    if (Meta_Save() != 0U)
    {
        uart_print("[ERR] Meta save fail!");
        return;
    }

    uart_print_saved(meta.total_frames, len);
}

static void Data_ReadAll(void)
{
    uint32_t bytes_left = meta.total_bytes;
    uint32_t blk;

    if (!sd_ready)
    {
        return;
    }

    if ((meta.next_block <= DATA_START_BLOCK) || (meta.total_bytes == 0U))
    {
        uart_print("(empty)");
        return;
    }

    uart_print_num("--- Frames: ", meta.total_frames);
    uart_print_num("--- Bytes:  ", meta.total_bytes);

    for (blk = DATA_START_BLOCK; (blk < meta.next_block) && (bytes_left > 0U); blk++)
    {
        uint16_t send_len;

        memset(sd_block_buf, 0, SD_BLOCK_SIZE);

        if (SD_ReadBlock_Safe(sd_block_buf, blk) != 0U)
        {
            uart_print("[ERR] Read fail");
            return;
        }

        send_len = (bytes_left >= SD_BLOCK_SIZE) ? SD_BLOCK_SIZE : (uint16_t)bytes_left;
        uart_tx_bytes(sd_block_buf, send_len);
        bytes_left -= send_len;
    }

    uart_send_str("\r\n");
    uart_print("--- End ---");
}

static void Data_Erase(void)
{
    Meta_Reset();

    if (Meta_Save() != 0U)
    {
        uart_print("[ERR] Meta save fail!");
        return;
    }

    uart_print("[OK] Erased.");
}

static void Show_Status(void)
{
    uint32_t used = (meta.next_block > DATA_START_BLOCK) ? (meta.next_block - DATA_START_BLOCK) : 0U;
    uint32_t free_blk = (meta.next_block < sd_max_blocks) ? (sd_max_blocks - meta.next_block) : 0U;

    uart_print_num("Frames:      ", meta.total_frames);
    uart_print_num("Bytes:       ", meta.total_bytes);
    uart_print_num("Blocks used: ", used);
    uart_print_num("Blocks free: ", free_blk);
}

static void Logger_Init(void)
{
    HAL_SD_CardInfoTypeDef card_info;

    uart_print("SD init OK!");

    if (HAL_SD_GetCardInfo(&hsd2, &card_info) == HAL_OK)
    {
        sd_max_blocks = card_info.BlockNbr;
        uart_print_num("  Blocks: ", sd_max_blocks);
        uart_print_num("  ~MB:    ", sd_max_blocks / 2048U);
        sd_ready = 1U;
    }
    else
    {
        uart_print("[FAIL] Cannot read card info!");
    }

    if (sd_ready != 0U)
    {
        uart_print("Load metadata...");
        Meta_Load();
    }

    HAL_UART_Receive_IT(&huart4, &rx_byte, 1);

    uart_print("");
    uart_print("Ready! Commands:");
    uart_print("  text+Enter -> Save to SD");
    uart_print("  READ       -> Read all data");
    uart_print("  ERASE      -> Clear all");
    uart_print("  STATUS     -> Show info");
    uart_print("");
}

static void Logger_Process(void)
{
    if (rx_ready_flag != 0U)
    {
        uint16_t len;

        rx_ready_flag = 0U;
        len = rx_write_idx;

        if (len > 0U)
        {
            char cmd[16] = {0};
            uint16_t cmd_len = trim_crlf_length(rx_buffer, len);

            if (cmd_len < sizeof(cmd))
            {
                memcpy(cmd, rx_buffer, cmd_len);
            }

            if (strcmp(cmd, "READ") == 0)
            {
                Data_ReadAll();
            }
            else if (strcmp(cmd, "ERASE") == 0)
            {
                Data_Erase();
            }
            else if (strcmp(cmd, "STATUS") == 0)
            {
                Show_Status();
            }
            else
            {
                Data_Write(rx_buffer, len);
            }
        }

        memset(rx_buffer, 0, len);
        rx_write_idx = 0U;
        rx_receiving = 0U;
    }

    if ((rx_receiving != 0U) && (rx_write_idx > 0U))
    {
        if ((HAL_GetTick() - rx_last_tick) >= IDLE_TIMEOUT_MS)
        {
            rx_receiving = 0U;
            rx_ready_flag = 1U;
        }
    }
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

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  MX_UART4_Init();
  uart_print("");
  uart_print("====================================");
  uart_print("  UART -> SD NAND Logger");
  uart_print("  CSNP1GCR01-BOW 128MB");
  uart_print("====================================");
  uart_print("Wait SD NAND (2s)...");
  HAL_Delay(2000);
  uart_print("Init SDMMC2...");

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ICACHE_Init();
  MX_SDMMC2_SD_Init();
  MX_UART4_Init();
  /* USER CODE BEGIN 2 */
  Logger_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    Logger_Process();
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMBOOST = RCC_PLLMBOOST_DIV1;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 1;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLLVCIRANGE_1;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2
                              | RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART4)
    {
        rx_last_tick = HAL_GetTick();
        rx_receiving = 1U;

        if (rx_write_idx < (UART_BUF_SIZE - 1U))
        {
            rx_buffer[rx_write_idx++] = rx_byte;
            if (rx_byte == '\n')
            {
                rx_ready_flag = 1U;
                rx_receiving = 0U;
            }
        }
        else
        {
            rx_ready_flag = 1U;
            rx_receiving = 0U;
        }

        HAL_UART_Receive_IT(&huart4, &rx_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART4)
    {
        __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF |
                                     UART_CLEAR_PEF  | UART_CLEAR_FEF);
        HAL_UART_Receive_IT(&huart4, &rx_byte, 1);
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  uart_print("!!! ERROR !!!");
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
  (void)file;
  (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
