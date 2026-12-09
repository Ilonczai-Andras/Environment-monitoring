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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */





#include <time.h>
#include <stdio.h>
#include <string.h>
#include "ssd1306.h"
#include "ssd1306_fonts.h"





/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */





/* External flash (AT45DB021B) log record: one measurement, 12 bytes */
typedef struct
{
  uint32_t t_ms;          // nominal sample time since START [ms]
  int16_t  temp_x100;     // average temperature [0.01 degC]
  int16_t  hum_x100;      // relative humidity   [0.01 %rH]
  int32_t  press_x100;    // pressure            [0.01 hPa]
} Log_Record_t;

/* External flash log page: exactly one AT45DB021B page (264 bytes), little-endian */
typedef struct
{
  uint16_t     magic;        // 0xA55A = page with log data
  uint8_t      count;        // number of valid records (1..20)
  uint8_t      flags;        // measured quantities (MASK_TEMP | MASK_HUM | MASK_PRESS)
  uint32_t     page_seq;     // increasing page number (chronological order)
  uint32_t     start_epoch;  // RTC time of the START command (local time, s since 1970)
  Log_Record_t rec[20];      // records, 20 x 12 = 240 bytes (LOG_RECORDS_PER_PAGE)
  uint8_t      reserved[8];  // 0x00
  uint32_t     crc32;        // IEEE 802.3 CRC-32 of bytes 0..259 (= zlib.crc32 in Python)
} Log_Page_t;

_Static_assert(sizeof(Log_Page_t) == 264, "Log_Page_t must be one AT45DB021B page");






/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */





#define WHO_AM_I_REG   0x0F

/* HTS221 - humidity and temperature sensor definitions (I2C address: BEh) */
#define HTS221_ADDR             0xBE
#define CTRL_REG1_HTS221        0x20
#define CTRL_REG2_HTS221        0x21
#define STATUS_REG_HTS221       0x27
#define HUMIDITY_OUT_L_HTS221   0x28
#define HUMIDITY_OUT_H_HTS221   0x29
#define TEMP_OUT_L_HTS221       0x2A
#define TEMP_OUT_H_HTS221       0x2B
#define H0_RH_X2_HTS221         0x30
#define H1_RH_X2_HTS221         0x31
#define T0_DEGC_X8_HTS221       0x32
#define T1_DEGC_X8_HTS221       0x33
#define T1_T0_MSB_HTS221        0x35
#define H0_T0_OUT_L_HTS221      0x36
#define H0_T0_OUT_H_HTS221      0x37
#define H1_T0_OUT_L_HTS221      0x3A
#define H1_T0_OUT_H_HTS221      0x3B
#define T0_OUT_L_HTS221         0x3C
#define T0_OUT_H_HTS221         0x3D
#define T1_OUT_L_HTS221         0x3E
#define T1_OUT_H_HTS221         0x3F

/* LPS22HH - pressure and temperature  sensor definitions (I2C address: BAh) */
#define LPS22HH_ADDR                0xBA
#define CTRL_REG1_LPS22HH           0x10
#define CTRL_REG2_LPS22HH           0x11
#define STATUS_REG_LPS22HH          0x27
#define PRESS_OUT_XL_REG_LPS22HH    0x28
#define PRESS_OUT_L_REG_LPS22HH     0x29
#define PRESS_OUT_H_REG_LPS22HH     0x2A
#define TEMP_OUT_L_REG_LPS22HH      0x2B
#define TEMP_OUT_H_REG_LPS22HH      0x2C

/* STTS751 - temperature  sensor definitions (I2C address: 94h) */
#define STTS751_ADDR            0x94
#define TEMP_H_STTS751          0x00
#define STATUS_STTS751          0x01
#define TEMP_L_STTS751          0x02
#define CONFIG_STTS751          0x03
#define ONE_SHOT_STTS751        0x0F
#define MANUF_ID_STTS751        0xFE

/* Quantity bits of the START command mask */
#define MASK_TEMP               0x01
#define MASK_HUM                0x02
#define MASK_PRESS              0x04

/* RTC: marker in backup register DR0.
   If it is set the clock has already been set by the PC */
#define RTC_SET_PC_TIME         0x32F2

/* Sampling timer (TIM2): 80 MHz / (7999 + 1) = 10 kHz -> 10 ticks/ms */
#define SAMPLING_TIMER_TICKS_PER_MS   10U
#define MEAS_MIN_INTERVAL_MS          200U   // shortest accepted sampling interval

/* AT45DB021B external DataFlash (SPI1, /CS = PB6 with the "FLASH_CS" user label) */
#define AT45_PAGE_SIZE          264U     // bytes / page
#define AT45_PAGE_COUNT         1024U    // pages
#define AT45_BLOCK_COUNT        128U     // blocks (8 pages each)
#define AT45_CMD_STATUS         0xD7     // Status Register Read
#define AT45_CMD_PAGE_READ      0xD2     // Main Memory Page Read (+ 3 address + 4 dummy bytes)
#define AT45_CMD_PROG_BUF1      0x82     // Main Memory Page Program through Buffer 1 (erase + program)
#define AT45_CMD_PROG_BUF2      0x85     // Main Memory Page Program through Buffer 2 (erase + program)
#define AT45_CMD_COMPARE_BUF1   0x60     // Main Memory Page to Buffer 1 Compare
#define AT45_CMD_COMPARE_BUF2   0x61     // Main Memory Page to Buffer 2 Compare
#define AT45_CMD_BLOCK_ERASE    0x50     // Block Erase (8 pages)
#define AT45_STATUS_READY       0x80     // status bit 7: 1 = ready, 0 = busy
#define AT45_STATUS_COMP        0x40     // status bit 6: 1 = page and buffer are different
#define AT45_STATUS_DENSITY     0x3C     // status bits 5..2: density code
#define AT45_DENSITY_021B       0x14     // 0101b = AT45DB021B
#define AT45_SPI_TIMEOUT        100U     // HAL SPI timeout [ms]
#define AT45_BUSY_TIMEOUT_MS    50U      // tEP (erase + program) max. 20 ms, tBE max. 12 ms

/* Measurement log in the external flash */
#define LOG_PAGE_MAGIC          0xA55A
#define LOG_RECORDS_PER_PAGE    20U      // must match Log_Page_t.rec[]
#define LOG_CRC_LENGTH          260U     // the CRC-32 covers bytes 0..259 of the page
#define LOG_MODE_STOP           0U       // memory full -> the measurement stops
#define LOG_MODE_OVERWRITE      1U       // memory full -> the oldest pages are overwritten
#define LOG_PAGE_EMPTY          0x00     // page state: erased / no log page
#define LOG_PAGE_CORRUPT        0xFF     // page state: wrong magic, count or CRC-32
#define LOG_BUF_FREE            0U       // RAM buffer states
#define LOG_BUF_FILLING         1U       // the measurement writes into it
#define LOG_BUF_READY           2U       // full (or closed), waiting for the flash
#define LOG_BUF_WRITING         3U       // being written into the flash
#define LOG_WR_IDLE             0U       // flash write states (Flash_Task)
#define LOG_WR_PROGRAM          1U       // page erase + program running
#define LOG_WR_COMPARE          2U       // verification running (page <-> buffer compare)
#define LOG_WRITE_RETRIES       3U       // write attempts on one page
#define LOG_MAX_BAD_PAGES       8U       // this many failing pages in a row -> flash disabled
#define LOG_STORE_OK            0U       // Flash_Store_Sample() return values
#define LOG_STORE_LAST          1U       // stored, the memory is full now
#define LOG_STORE_FULL          2U       // not stored, the memory is full



/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */





/* 1 = the page state means a valid log page (1..20 records) */
#define LOG_STATE_VALID(s)      ((s) >= 1U && (s) <= LOG_RECORDS_PER_PAGE)





/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CRC_HandleTypeDef hcrc;

I2C_HandleTypeDef hi2c1;

RTC_HandleTypeDef hrtc;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */




/* Variables for the UART command reception (from PC to MCU) */
uint8_t uart_rx_byte = 0;
char uart_rx_buf[64];
uint8_t uart_rx_idx = 0;
char cmd_line[64];
volatile uint8_t cmd_ready = 0;

/* Measurement control variables(set by the GUI with the START command) */
uint8_t  meas_running = 0;			 // Measurement state indicator (1 means running state)
uint8_t  meas_mask = 0;              // Calculation: MASK_TEMP | MASK_HUM | MASK_PRESS
uint32_t meas_interval_ms = 1000;    // time between two measurements
uint32_t meas_samples_total = 0;     // number of samples to take (0 means running until STOP command)
uint32_t meas_sample_idx = 0;        // index of the next sample
volatile uint8_t  meas_trigger = 0;  // set by the TIM2 interrupt: a sample is due
volatile uint32_t meas_overrun = 0;  // missed samples (measurement slower than the interval)
char tx_buf[80];

/* Sensor IDs */
uint8_t hts221_id   = 0;      // should be 0xBC
uint8_t lps22hh_id  = 0;      // should be 0xB3
uint8_t stts751_id  = 0;      // should be 0x53 (manufacturer ID)

/* Register configuration values */
uint8_t hts221_pd_bdu          = 0b10000100; // Set register bits: PD=1, BDU=1, ODR=00 (one-shot)
uint8_t hts221_oneshot_start   = 0b00000001; // Start measurement in one shot mode (ONE_SHOT=1)
uint8_t lps22hh_bdu            = 0b00000010; // Set register bits: ODR=000 (one-shot), BDU=1
uint8_t lps22hh_oneshot_start  = 0b00010001; // Set register bits and start measurement (IF_ADD_INC=1, ONE_SHOT=1)
uint8_t stts751_standby        = 0b01000000; // RUN/STOP=1 (standby), 10 bit
uint8_t stts751_oneshot_start  = 0x00;       // Start measurement in one shot mode (any value starts a conversion)

/* Variables to store or set the register values of HTS221 */
uint8_t hts221_status = 0;
uint8_t hts221_hum_out_l = 0;
uint8_t hts221_hum_out_h = 0;
uint8_t hts221_temp_out_l = 0;
uint8_t hts221_temp_out_h = 0;
int16_t hts221_raw_humidity = 0;
int16_t hts221_raw_temperature = 0;
float hts221_humidity = 0;    // [%rH]
float hts221_temp = 0;        // [degC]

/* Variables to store the values of HTS221 factory calibration registers */
uint8_t hts221_cal[16];       // raw bytes of 0x30..0x3F
float hts221_H0_rH = 0;
float hts221_H1_rH = 0;
float hts221_T0_degC = 0;
float hts221_T1_degC = 0;
int16_t hts221_H0_T0_OUT = 0;
int16_t hts221_H1_T0_OUT = 0;
int16_t hts221_T0_OUT = 0;
int16_t hts221_T1_OUT = 0;

/* Variables to store or set the register values of LPS22HH */
uint8_t lps22hh_status = 0;
uint8_t lps22hh_press_out_xl = 0;
uint8_t lps22hh_press_out_l = 0;
uint8_t lps22hh_press_out_h = 0;
int32_t lps22hh_raw_pressure = 0;
float lps22hh_pressure = 0;   // [hPa]
uint8_t lps22hh_temp_out_l = 0;
uint8_t lps22hh_temp_out_h = 0;
int16_t lps22hh_raw_temperature = 0;
float lps22hh_temp = 0;       // [degC]

/* Variables to store or set the register values of STTS751 */
uint8_t stts751_status = 0;
uint8_t stts751_temp_h = 0;
uint8_t stts751_temp_l = 0;
int16_t stts751_raw_temperature = 0;
float stts751_temp = 0;       // [degC]

/* Average temperature of the three sensors */
float avg_temp = 0;           // [degC]

/* OLED display */
char oled_buf[24];            // one line of text for the display

/* External flash (AT45DB021B) measurement log */
uint8_t  at45_status = 0;              // last status register value (0x94 = ready AT45DB021B)
uint8_t  log_ok = 0;                   // 1 = flash found and scanned
uint8_t  log_mode = LOG_MODE_STOP;     // set by the START command
uint8_t  log_full = 0;                 // 1 = memory full (STOP mode)
uint32_t log_session_epoch = 0;        // RTC time of the last START
uint8_t  log_page_state[AT45_PAGE_COUNT]; // per page: 0 = empty, 1..20 = records, 0xFF = corrupt
uint16_t log_valid_pages = 0;          // pages with valid log data
uint16_t log_corrupt_pages = 0;        // pages with wrong magic, count or CRC-32
uint32_t log_total_records = 0;        // stored samples
uint16_t log_oldest_page = 0;          // physical page of the oldest valid page
uint16_t log_write_page = 0;           // physical page of the next write
uint32_t log_next_seq = 0;             // page_seq of the next written page
uint32_t log_write_errors = 0;         // failed write attempts
uint32_t log_dropped = 0;              // samples that could not be stored
uint8_t  log_bad_pages = 0;            // failing pages in a row

/* RAM double buffer: the measurement fills one buffer while the other
   one is written into the flash (in the background, by Flash_Task) */
Log_Page_t log_buf[2];
uint8_t  log_buf_state[2] = {LOG_BUF_FREE, LOG_BUF_FREE};
uint8_t  log_fill_buf = 0;             // buffer that receives the next sample
uint8_t  log_wr_buf = 0;               // buffer that is written next (same order as filling)
uint8_t  log_wr_state = LOG_WR_IDLE;
uint8_t  log_wr_retry = 0;
uint32_t log_wr_tick = 0;

/* Flash read-out */
Log_Page_t log_rd_page;                // page read from the flash
char flash_tx_buf[16 + 2 * AT45_PAGE_SIZE];   // "P,<idx>,<528 hex characters>\r\n"




/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_RTC_Init(void);
static void MX_TIM2_Init(void);
static void MX_CRC_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */





/* Communication and control functions */
void Process_Command(char *cmd);
void Measure_And_Send(void);
void Sampling_Timer_Start(uint32_t interval_ms);
void Sampling_Timer_Stop(void);

/* OLED display */
void OLED_Update(void);

/* RTC functions */
int RTC_Set_Epoch(uint32_t epoch);
uint32_t RTC_Get_Epoch(void);

/* Measurement functions */
void HTS221_Read_Calibration(void);
void HTS221_Measure_Humidity(void);
void HTS221_Measure_Temperature(void);
void LPS22HH_Measure_Pressure(void);
void LPS22HH_Measure_Temperature(void);
void STTS751_Measure_Temperature(void);
void Measure_Temperature(void);

/* External flash (AT45DB021B) low level functions */
void AT45_Select(void);
void AT45_Deselect(void);
void AT45_Command(uint8_t opcode, uint16_t page, uint16_t offset);
uint8_t AT45_Read_Status(void);
uint8_t AT45_Wait_Ready(uint32_t timeout_ms);
void AT45_Read_Page(uint16_t page, uint16_t offset, uint8_t *data, uint16_t len);
void AT45_Program_Start(uint16_t page, uint8_t *data, uint8_t buf2);
void AT45_Compare_Start(uint16_t page, uint8_t buf2);
void AT45_Block_Erase(uint16_t block);

/* Measurement log in the external flash */
void Flash_Init(void);
void Flash_Scan(void);
uint32_t Flash_Page_CRC(Log_Page_t *page);
uint8_t Flash_Page_Valid(Log_Page_t *page);
uint8_t Flash_Read_Valid_Page(uint16_t page);
void Flash_Set_Page_State(uint16_t page, uint8_t state);
void Flash_Find_Oldest(void);
uint16_t Flash_Free_Pages(void);
uint32_t Flash_Free_Records(void);
uint8_t Flash_Store_Sample(uint32_t t_ms, int32_t t_x100, int32_t h_x100, int32_t p_x100);
void Flash_Close_Page(void);
void Flash_Task(void);
void Flash_Write_Done(void);
void Flash_Write_Failed(void);
void Flash_Wait_Idle(void);
void Flash_Send_Info(void);
void Flash_Send_Page(uint16_t idx, uint16_t page);
uint16_t Flash_Logical_To_Physical(uint16_t idx);
void Flash_Dump(void);
void Flash_Erase_All(void);





/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  MX_RTC_Init();
  MX_TIM2_Init();
  MX_CRC_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */





  /* Read the sensor WHOAMI registers or IDs */
  HAL_I2C_Mem_Read(&hi2c1, HTS221_ADDR,  WHO_AM_I_REG,     1, &hts221_id,  1, 100);
  HAL_I2C_Mem_Read(&hi2c1, LPS22HH_ADDR, WHO_AM_I_REG,     1, &lps22hh_id, 1, 100);
  HAL_I2C_Mem_Read(&hi2c1, STTS751_ADDR, MANUF_ID_STTS751, 1, &stts751_id, 1, 100);

  /* Set all sensors to one-shot mode */
  HAL_I2C_Mem_Write(&hi2c1, HTS221_ADDR,  CTRL_REG1_HTS221,  1, &hts221_pd_bdu,   1, 100);
  HAL_I2C_Mem_Write(&hi2c1, LPS22HH_ADDR, CTRL_REG1_LPS22HH, 1, &lps22hh_bdu,     1, 100);
  HAL_I2C_Mem_Write(&hi2c1, STTS751_ADDR, CONFIG_STTS751,    1, &stts751_standby, 1, 100);

  /* Read the HTS221 factory calibration */
  HTS221_Read_Calibration();

  /* Start the OLED display (shares I2C1 with the sensors) and show the idle screen */
  ssd1306_Init();
  OLED_Update();

  /* Start the external flash (AT45DB021B) and find the stored measurements */
  Flash_Init();

  /* Start UART message reception in interrupt mode (commands from the GUI) */
  HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1);





  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */





	    /* Writing the filled RAM buffers into the external flash (non-blocking) */
	    Flash_Task();

	    /* Processing a received command */
	    if (cmd_ready)
	    {
	      cmd_ready = 0;
	      Process_Command(cmd_line);
	      OLED_Update();   // show the new state (RUN/STOP, clock)
	    }

	    /* Timer-triggered measurement (the TIM2 interrupt only sets the flag,
	       the I2C measurement itself runs here, outside of the interrupt) */
	    if (meas_running && meas_trigger)
	    {
	      meas_trigger = 0;
	      Measure_And_Send();
	      meas_sample_idx++;

	      if (meas_samples_total != 0 && meas_sample_idx >= meas_samples_total)
	      {
	        Sampling_Timer_Stop();   // all samples of the set duration are done
	        meas_running = 0;
	        HAL_UART_Transmit(&huart2, (uint8_t *)"END\r\n", 5, 100);
	      }

	      OLED_Update();   // show the new sample on the display
	    }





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

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = 64;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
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
  * @brief CRC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CRC_Init(void)
{

  /* USER CODE BEGIN CRC_Init 0 */

  /* USER CODE END CRC_Init 0 */

  /* USER CODE BEGIN CRC_Init 1 */

  /* USER CODE END CRC_Init 1 */
  hcrc.Instance = CRC;
  hcrc.Init.DefaultPolynomialUse = DEFAULT_POLYNOMIAL_ENABLE;
  hcrc.Init.DefaultInitValueUse = DEFAULT_INIT_VALUE_ENABLE;
  hcrc.Init.InputDataInversionMode = CRC_INPUTDATA_INVERSION_BYTE;
  hcrc.Init.OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_ENABLE;
  hcrc.InputDataFormat = CRC_INPUTDATA_FORMAT_BYTES;
  if (HAL_CRC_Init(&hcrc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CRC_Init 2 */

  /* USER CODE END CRC_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00702991;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief RTC Initialization Function
  * @param None
  * @retval None
  */
static void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = 127;
  hrtc.Init.SynchPrediv = 255;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutRemap = RTC_OUTPUT_REMAP_NONE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */

  /* USER CODE END RTC_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  htim2.Init.Prescaler = 7999;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 9999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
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
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : FLASH_CS_Pin */
  GPIO_InitStruct.Pin = FLASH_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(FLASH_CS_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */





/* ---------------------------------- HTS221 -------------------------------- */

/*
 Reads the HTS221 factory calibration data (0x30..0x3F).
 Must be called once, before the first HTS221 measurement.
*/
void HTS221_Read_Calibration(void)
{
  for (uint8_t i = 0; i < 16; i++)
  {
    HAL_I2C_Mem_Read(&hi2c1, HTS221_ADDR, H0_RH_X2_HTS221 + i, 1, &hts221_cal[i], 1, 100);
  }

  hts221_H0_rH   = hts221_cal[0] / 2.0f;                                     // 0x30
  hts221_H1_rH   = hts221_cal[1] / 2.0f;                                     // 0x31
  hts221_T0_degC = (((hts221_cal[5] & 0x03) << 8) | hts221_cal[2]) / 8.0f;   // 0x35, 0x32
  hts221_T1_degC = (((hts221_cal[5] & 0x0C) << 6) | hts221_cal[3]) / 8.0f;   // 0x35, 0x33
  hts221_H0_T0_OUT = (int16_t)((hts221_cal[7]  << 8) | hts221_cal[6]);       // 0x37, 0x36
  hts221_H1_T0_OUT = (int16_t)((hts221_cal[11] << 8) | hts221_cal[10]);      // 0x3B, 0x3A
  hts221_T0_OUT    = (int16_t)((hts221_cal[13] << 8) | hts221_cal[12]);      // 0x3D, 0x3C
  hts221_T1_OUT    = (int16_t)((hts221_cal[15] << 8) | hts221_cal[14]);      // 0x3F, 0x3E
}

/*
One-shot relative humidity measurement with the HTS221.
Result: hts221_humidity [%rH]
*/
void HTS221_Measure_Humidity(void)
{
  /* Starting measurement */
  HAL_I2C_Mem_Write(&hi2c1, HTS221_ADDR, CTRL_REG2_HTS221, 1, &hts221_oneshot_start, 1, 100);

  /* Waiting to complete the measurement (H_DA (bit1)) */
  do {
    HAL_I2C_Mem_Read(&hi2c1, HTS221_ADDR, STATUS_REG_HTS221, 1, &hts221_status, 1, 100);
  } while ((hts221_status & 0b00000010) == 0x00);

  /* Reading the measured value from the registers */
  HAL_I2C_Mem_Read(&hi2c1, HTS221_ADDR, HUMIDITY_OUT_L_HTS221, 1, &hts221_hum_out_l, 1, 100);
  HAL_I2C_Mem_Read(&hi2c1, HTS221_ADDR, HUMIDITY_OUT_H_HTS221, 1, &hts221_hum_out_h, 1, 100);

  /* Linear interpolation between the two calibration points */
  hts221_raw_humidity = (int16_t)((hts221_hum_out_h << 8) | hts221_hum_out_l);
  hts221_humidity = hts221_H0_rH + (hts221_H1_rH - hts221_H0_rH) *
                    (float)(hts221_raw_humidity - hts221_H0_T0_OUT) /
                    (float)(hts221_H1_T0_OUT - hts221_H0_T0_OUT);
}

/*
One-shot temperature measurement with the HTS221.
Result: hts221_temp [degC]
*/
void HTS221_Measure_Temperature(void)
{
  /* Starting measurement */
  HAL_I2C_Mem_Write(&hi2c1, HTS221_ADDR, CTRL_REG2_HTS221, 1, &hts221_oneshot_start, 1, 100);

  /* Waiting to complete the measurement (T_DA (bit0)) */
  do {
    HAL_I2C_Mem_Read(&hi2c1, HTS221_ADDR, STATUS_REG_HTS221, 1, &hts221_status, 1, 100);
  } while ((hts221_status & 0b00000001) == 0x00);

  /* Reading the measured value from the registers */
  HAL_I2C_Mem_Read(&hi2c1, HTS221_ADDR, TEMP_OUT_L_HTS221, 1, &hts221_temp_out_l, 1, 100);
  HAL_I2C_Mem_Read(&hi2c1, HTS221_ADDR, TEMP_OUT_H_HTS221, 1, &hts221_temp_out_h, 1, 100);

  /* Linear interpolation between the two calibration points */
  hts221_raw_temperature = (int16_t)((hts221_temp_out_h << 8) | hts221_temp_out_l);
  hts221_temp = hts221_T0_degC + (hts221_T1_degC - hts221_T0_degC) *
                (float)(hts221_raw_temperature - hts221_T0_OUT) /
                (float)(hts221_T1_OUT - hts221_T0_OUT);
}

/* ---------------------------------- LPS22HH ------------------------------- */

/*
One-shot pressure measurement with the LPS22HH.
Result: lps22hh_pressure [hPa]
*/
void LPS22HH_Measure_Pressure(void)
{
  /* Starting measurement */
  HAL_I2C_Mem_Write(&hi2c1, LPS22HH_ADDR, CTRL_REG2_LPS22HH, 1, &lps22hh_oneshot_start, 1, 100);

  /* Waiting to complete the measurement (P_DA (bit0)) */
  do {
    HAL_I2C_Mem_Read(&hi2c1, LPS22HH_ADDR, STATUS_REG_LPS22HH, 1, &lps22hh_status, 1, 100);
  } while ((lps22hh_status & 0b00000001) == 0x00);

  /* Reading the measured value from the registers */
  HAL_I2C_Mem_Read(&hi2c1, LPS22HH_ADDR, PRESS_OUT_XL_REG_LPS22HH, 1, &lps22hh_press_out_xl, 1, 100);
  HAL_I2C_Mem_Read(&hi2c1, LPS22HH_ADDR, PRESS_OUT_L_REG_LPS22HH,  1, &lps22hh_press_out_l,  1, 100);
  HAL_I2C_Mem_Read(&hi2c1, LPS22HH_ADDR, PRESS_OUT_H_REG_LPS22HH,  1, &lps22hh_press_out_h,  1, 100);

  /* Calculating final calibrated result (24-bit two's complement value, 4096 LSB/hPa) */
  lps22hh_raw_pressure = ((int32_t)lps22hh_press_out_h << 16) | ((int32_t)lps22hh_press_out_l << 8) | lps22hh_press_out_xl;
  if (lps22hh_raw_pressure & 0x00800000)
  {
    lps22hh_raw_pressure |= 0xFF000000;
  }
  lps22hh_pressure = (float)lps22hh_raw_pressure / 4096.0f;
}

/*
One-shot temperature measurement with the LPS22HH.
Result: lps22hh_temp [degC]
*/
void LPS22HH_Measure_Temperature(void)
{
  /* Starting measurement */
  HAL_I2C_Mem_Write(&hi2c1, LPS22HH_ADDR, CTRL_REG2_LPS22HH, 1, &lps22hh_oneshot_start, 1, 100);

  /* Waiting to complete the measurement  (T_DA (bit1)) */
  do {
    HAL_I2C_Mem_Read(&hi2c1, LPS22HH_ADDR, STATUS_REG_LPS22HH, 1, &lps22hh_status, 1, 100);
  } while ((lps22hh_status & 0b00000010) == 0x00);

  /* Reading the measured value from the registers */
  HAL_I2C_Mem_Read(&hi2c1, LPS22HH_ADDR, TEMP_OUT_L_REG_LPS22HH, 1, &lps22hh_temp_out_l, 1, 100);
  HAL_I2C_Mem_Read(&hi2c1, LPS22HH_ADDR, TEMP_OUT_H_REG_LPS22HH, 1, &lps22hh_temp_out_h, 1, 100);

  /* Calculating final calibrated result (16-bit two's complement value, 100 LSB/degC) */
  lps22hh_raw_temperature = (int16_t)((lps22hh_temp_out_h << 8) | lps22hh_temp_out_l);
  lps22hh_temp = (float)lps22hh_raw_temperature / 100.0f;
}

/* ---------------------------------- STTS751 ------------------------------- */


/*
One-shot temperature measurement with the STTS751.
Result: stts751_temp [degC]
*/
void STTS751_Measure_Temperature(void)
{
  /* Starting measurement */
  HAL_I2C_Mem_Write(&hi2c1, STTS751_ADDR, ONE_SHOT_STTS751, 1, &stts751_oneshot_start, 1, 100);
  HAL_Delay(25);   // conversion time: ~21 ms (10 bit)

  /* Waiting to complete the measurement (Device is BUSY until (bit7) = 0 */
  do {
    HAL_I2C_Mem_Read(&hi2c1, STTS751_ADDR, STATUS_STTS751, 1, &stts751_status, 1, 100);
  } while ((stts751_status & 0b10000000) != 0x00);

  /* Reading the measured value from the registers */
  HAL_I2C_Mem_Read(&hi2c1, STTS751_ADDR, TEMP_H_STTS751, 1, &stts751_temp_h, 1, 100);
  HAL_I2C_Mem_Read(&hi2c1, STTS751_ADDR, TEMP_L_STTS751, 1, &stts751_temp_l, 1, 100);

  /* Calculating final calibrated result (High byte: signed integer part,
     low byte: fractional part (1/256 degC)) */
  stts751_raw_temperature = (int16_t)((stts751_temp_h << 8) | stts751_temp_l);
  stts751_temp = (float)stts751_raw_temperature / 256.0f;
}

/* ------------------------------ All sensors ------------------------------- */

/*
Measures the temperature with all three sensors and calculates the average value.
Result: avg_temp [degC]
*/
void Measure_Temperature(void)
{
  /* Starting temperature measurements */
  HTS221_Measure_Temperature();
  LPS22HH_Measure_Temperature();
  STTS751_Measure_Temperature();

  /* Averaging temperature values */
  avg_temp = (hts221_temp + lps22hh_temp + stts751_temp) / 3.0f;
}

/* ----------------------------------- RTC ---------------------------------- */

/*
Sets the RTC from seconds since 1970 (local time, sent by the GUI).
Returns 0 on success, -1 on error.
*/
int RTC_Set_Epoch(uint32_t epoch)
{
  RTC_TimeTypeDef t = {0};
  RTC_DateTypeDef d = {0};
  time_t now = (time_t)epoch;
  struct tm tm;

  /* Seconds since 1970 -> calendar fields (no time zone conversion) */
  gmtime_r(&now, &tm);
  if (tm.tm_year < 100 || tm.tm_year > 199) return -1;   // RTC year range: 2000..2099

  t.Hours          = tm.tm_hour;
  t.Minutes        = tm.tm_min;
  t.Seconds        = tm.tm_sec;
  t.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  t.StoreOperation = RTC_STOREOPERATION_RESET;

  d.Year    = tm.tm_year - 100;                        // tm_year: years since 1900
  d.Month   = tm.tm_mon + 1;                           // tm_mon: 0..11
  d.Date    = tm.tm_mday;
  d.WeekDay = (tm.tm_wday == 0) ? 7 : tm.tm_wday;      // tm: 0 = Sunday; RTC: 1 = Monday .. 7 = Sunday

  if (HAL_RTC_SetTime(&hrtc, &t, RTC_FORMAT_BIN) != HAL_OK) return -1;
  if (HAL_RTC_SetDate(&hrtc, &d, RTC_FORMAT_BIN) != HAL_OK) return -1;
  HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR0, RTC_SET_PC_TIME);   // mark the clock as set
  return 0;
}

/*
Returns the current RTC time in seconds since 1970 (local time),
or 0 if the clock was never set.
*/
uint32_t RTC_Get_Epoch(void)
{
  if (HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR0) != RTC_SET_PC_TIME) return 0;

  RTC_TimeTypeDef t;
  RTC_DateTypeDef d;
  struct tm tm = {0};

  HAL_RTC_GetTime(&hrtc, &t, RTC_FORMAT_BIN);
  HAL_RTC_GetDate(&hrtc, &d, RTC_FORMAT_BIN);   // must follow GetTime (unlocks the shadow registers)

  /* Calendar fields -> seconds since 1970 */
  tm.tm_year  = d.Year + 100;    // years since 1900
  tm.tm_mon   = d.Month - 1;     // 0..11
  tm.tm_mday  = d.Date;
  tm.tm_hour  = t.Hours;
  tm.tm_min   = t.Minutes;
  tm.tm_sec   = t.Seconds;
  tm.tm_isdst = 0;               // no daylight saving correction

  return (uint32_t)mktime(&tm);
}



/* ------------------------------ OLED display ------------------------------ */

/* Redraws the OLED display (128x64, SSD1306) with the last measured values.
   Layout:
    * y =  0: clock from the RTC and measurement state (Font_7x10)
    * y = 10: temperature                              (Font_11x18)
    * y = 28: relative humidity                        (Font_11x18)
    * y = 46: pressure                                 (Font_11x18)
    *         Quantities that are not selected are shown as "---".
    *         The whole screen is sent over I2C (~25 ms at 400 kHz).
*/
void OLED_Update(void)
{
  uint32_t epoch = RTC_Get_Epoch();
  uint32_t tod   = epoch % 86400UL;   // seconds since midnight
  const char *state = meas_running ? "RUN" : "STOP";

  ssd1306_Fill(Black);   // clear the screen buffer in RAM

  /* Header: clock and state */
  if (epoch != 0)
  {
    snprintf(oled_buf, sizeof(oled_buf), "%02lu:%02lu:%02lu  %s",
             (unsigned long)(tod / 3600UL), (unsigned long)((tod / 60UL) % 60UL),
             (unsigned long)(tod % 60UL), state);
  }
  else
  {
    snprintf(oled_buf, sizeof(oled_buf), "--:--:--  %s", state);   // RTC not set yet
  }
  ssd1306_SetCursor(0, 0);
  ssd1306_WriteString(oled_buf, Font_7x10, White);

  /* Temperature (average of the three sensors) */
  if (meas_mask & MASK_TEMP)
  {
    snprintf(oled_buf, sizeof(oled_buf), "T %6.2f C", (double)avg_temp);
  }
  else
  {
    snprintf(oled_buf, sizeof(oled_buf), "T    ---");
  }
  ssd1306_SetCursor(0, 10);
  ssd1306_WriteString(oled_buf, Font_11x18, White);

  /* Relative humidity */
  if (meas_mask & MASK_HUM)
  {
    snprintf(oled_buf, sizeof(oled_buf), "H %6.2f %%", (double)hts221_humidity);
  }
  else
  {
    snprintf(oled_buf, sizeof(oled_buf), "H    ---");
  }
  ssd1306_SetCursor(0, 28);
  ssd1306_WriteString(oled_buf, Font_11x18, White);

  /* Pressure */
  if (meas_mask & MASK_PRESS)
  {
    snprintf(oled_buf, sizeof(oled_buf), "P %6.1fhPa", (double)lps22hh_pressure);
  }
  else
  {
    snprintf(oled_buf, sizeof(oled_buf), "P    ---");
  }
  ssd1306_SetCursor(0, 46);
  ssd1306_WriteString(oled_buf, Font_11x18, White);

  ssd1306_UpdateScreen();   // send the buffer to the display over I2C
}

/* ----------------------------- Sampling timer ----------------------------- */

/*
Starts TIM2 with the given sampling interval.
The sampling interval is set according to the interval_ms parameter (in ms).
 */
void Sampling_Timer_Start(uint32_t interval_ms)
{
  HAL_TIM_Base_Stop_IT(&htim2);
  __HAL_TIM_SET_AUTORELOAD(&htim2, interval_ms * SAMPLING_TIMER_TICKS_PER_MS - 1U);
  htim2.Instance->EGR = TIM_EGR_UG;          // load the new period, reset the counter
  __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);   // UG sets the flag: clear it
  HAL_TIM_Base_Start_IT(&htim2);
}

/*
Stopping TIM2 (and thus the sampling interrupts).
  */
void Sampling_Timer_Stop(void)
{
  HAL_TIM_Base_Stop_IT(&htim2);
}

/*
Period elapsed callback: TIM2 signals that the next sample is due.
Only a flag is set here, the measurement runs in the main loop.
*/
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM2)
  {
    if (meas_trigger)
    {
      meas_overrun++;   // the previous sample has not been processed yet
    }
    meas_trigger = 1;
  }
}

/* ------------------------ AT45DB021B external flash ----------------------- */

/*
Short wait for the /CS timing of the AT45DB021B (tCSS, tCSH, tCS >= 250 ns).
About 0.5 us at 80 MHz.
*/
static void AT45_CS_Delay(void)
{
  for (volatile uint8_t i = 0; i < 8; i++)
  {
  }
}

/* /CS low: start of a command */
void AT45_Select(void)
{
  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_RESET);
  AT45_CS_Delay();
}

/* /CS high: end of a command (a write, compare or erase starts on this edge) */
void AT45_Deselect(void)
{
  AT45_CS_Delay();
  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_SET);
  AT45_CS_Delay();
}

/*
Sends the opcode and the 24-bit address:
5 reserved bits, PA9..PA0 (page 0..1023), BA8..BA0 (byte 0..263).
*/
void AT45_Command(uint8_t opcode, uint16_t page, uint16_t offset)
{
  uint32_t addr = ((uint32_t)page << 9) | offset;
  uint8_t cmd[4] = {opcode, (uint8_t)(addr >> 16), (uint8_t)(addr >> 8), (uint8_t)addr};

  HAL_SPI_Transmit(&hspi1, cmd, 4, AT45_SPI_TIMEOUT);
}

/* Reads the status register (bit7: RDY, bit6: COMP, bits5..2: density). */
uint8_t AT45_Read_Status(void)
{
  uint8_t cmd = AT45_CMD_STATUS;

  AT45_Select();
  HAL_SPI_Transmit(&hspi1, &cmd, 1, AT45_SPI_TIMEOUT);
  HAL_SPI_Receive(&hspi1, &at45_status, 1, AT45_SPI_TIMEOUT);
  AT45_Deselect();
  return at45_status;
}

/* Waits until the flash is ready. Returns 1 if ready, 0 on timeout. */
uint8_t AT45_Wait_Ready(uint32_t timeout_ms)
{
  uint32_t start = HAL_GetTick();

  while ((AT45_Read_Status() & AT45_STATUS_READY) == 0)
  {
    if (HAL_GetTick() - start > timeout_ms)
    {
      return 0;
    }
  }
  return 1;
}

/* Reads len bytes of a page directly from the main memory (buffers are not used). */
void AT45_Read_Page(uint16_t page, uint16_t offset, uint8_t *data, uint16_t len)
{
  uint8_t dummy[4] = {0, 0, 0, 0};

  AT45_Wait_Ready(AT45_BUSY_TIMEOUT_MS);
  AT45_Select();
  AT45_Command(AT45_CMD_PAGE_READ, page, offset);
  HAL_SPI_Transmit(&hspi1, dummy, 4, AT45_SPI_TIMEOUT);   // 32 don't care bits
  HAL_SPI_Receive(&hspi1, data, len, AT45_SPI_TIMEOUT);
  AT45_Deselect();
}

/*
Starts writing one page through buffer 1 or 2: the 264 bytes go into the
buffer, then the flash erases and programs the page by itself (tEP <= 20 ms).
It does not wait: the end is detected by Flash_Task.
*/
void AT45_Program_Start(uint16_t page, uint8_t *data, uint8_t buf2)
{
  AT45_Wait_Ready(AT45_BUSY_TIMEOUT_MS);
  AT45_Select();
  AT45_Command(buf2 ? AT45_CMD_PROG_BUF2 : AT45_CMD_PROG_BUF1, page, 0);
  HAL_SPI_Transmit(&hspi1, data, AT45_PAGE_SIZE, AT45_SPI_TIMEOUT);
  AT45_Deselect();   // the rising /CS edge starts the erase + program
}

/* Starts comparing a page with buffer 1 or 2 (result: COMP bit, 0 = equal). */
void AT45_Compare_Start(uint16_t page, uint8_t buf2)
{
  AT45_Select();
  AT45_Command(buf2 ? AT45_CMD_COMPARE_BUF2 : AT45_CMD_COMPARE_BUF1, page, 0);
  AT45_Deselect();
}

/* Erases one block (8 pages, block 0..127) and waits for the end. */
void AT45_Block_Erase(uint16_t block)
{
  AT45_Wait_Ready(AT45_BUSY_TIMEOUT_MS);
  AT45_Select();
  AT45_Command(AT45_CMD_BLOCK_ERASE, block << 3, 0);   // PA9..PA3 = block address
  AT45_Deselect();
  AT45_Wait_Ready(AT45_BUSY_TIMEOUT_MS);
}

/* ------------------------ Measurement log (flash) ------------------------- */

/*
Starts the flash: checks the AT45DB021B (status register density code)
and scans all pages to find the measurements stored before power-off.
*/
void Flash_Init(void)
{
  /* Hardware CRC unit: IEEE 802.3 CRC-32 (the same as set in the .ioc,
     repeated here so that a wrong .ioc setting cannot break the CRC) */
  hcrc.Init.DefaultPolynomialUse    = DEFAULT_POLYNOMIAL_ENABLE;
  hcrc.Init.DefaultInitValueUse     = DEFAULT_INIT_VALUE_ENABLE;
  hcrc.Init.InputDataInversionMode  = CRC_INPUTDATA_INVERSION_BYTE;
  hcrc.Init.OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_ENABLE;
  hcrc.InputDataFormat              = CRC_INPUTDATA_FORMAT_BYTES;
  HAL_CRC_Init(&hcrc);

  HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, GPIO_PIN_SET);
  HAL_Delay(25);   // the flash needs 20 ms after power-up

  /* Status register: ready (bit7 = 1) and density code 0101b -> 0x94 */
  AT45_Wait_Ready(AT45_BUSY_TIMEOUT_MS);
  log_ok = ((at45_status & AT45_STATUS_READY) != 0) &&
           ((at45_status & AT45_STATUS_DENSITY) == AT45_DENSITY_021B);

  if (log_ok)
  {
    Flash_Scan();
  }
}

/*
Reads all 1024 pages and rebuilds the log state (valid pages, number of
records, oldest page, next write position, next page_seq).
Only the first 4 bytes are read from empty pages, so it is fast.
*/
void Flash_Scan(void)
{
  uint32_t max_seq = 0;
  uint16_t newest = 0;
  uint8_t  found = 0;

  log_valid_pages = 0;
  log_corrupt_pages = 0;
  log_total_records = 0;
  log_write_page = 0;
  log_next_seq = 0;

  for (uint16_t p = 0; p < AT45_PAGE_COUNT; p++)
  {
    log_page_state[p] = LOG_PAGE_EMPTY;

    /* magic, count, flags: an erased page (0xFF..) is skipped here */
    AT45_Read_Page(p, 0, (uint8_t *)&log_rd_page, 4);
    if (log_rd_page.magic != LOG_PAGE_MAGIC)
    {
      continue;
    }

    /* Whole page: count and CRC-32 check */
    if (!Flash_Read_Valid_Page(p))
    {
      log_page_state[p] = LOG_PAGE_CORRUPT;
      log_corrupt_pages++;
      continue;
    }

    log_page_state[p] = log_rd_page.count;
    log_valid_pages++;
    log_total_records += log_rd_page.count;

    /* The newest page has the largest page_seq */
    if (!found || log_rd_page.page_seq > max_seq)
    {
      max_seq = log_rd_page.page_seq;
      newest = p;
    }
    found = 1;
  }

  if (found)
  {
    log_write_page = (newest + 1) % AT45_PAGE_COUNT;   // continue after the newest page
    log_next_seq = max_seq + 1;
  }
  Flash_Find_Oldest();
}

/*
IEEE 802.3 CRC-32 of a log page (bytes 0..259) with the hardware CRC unit.
The result is the same as zlib.crc32() in Python.
*/
uint32_t Flash_Page_CRC(Log_Page_t *page)
{
  return HAL_CRC_Calculate(&hcrc, (uint32_t *)page, LOG_CRC_LENGTH) ^ 0xFFFFFFFFU;
}

/*
Reads a whole page into log_rd_page. On a CRC error the page is read again
(an SPI read error is not a flash error), max. 3 times.
Returns 1 if the page is a valid log page.
*/
uint8_t Flash_Read_Valid_Page(uint16_t page)
{
  for (uint8_t i = 0; i < 3; i++)
  {
    AT45_Read_Page(page, 0, (uint8_t *)&log_rd_page, AT45_PAGE_SIZE);
    if (Flash_Page_Valid(&log_rd_page))
    {
      return 1;
    }
  }
  return 0;
}

/* Returns 1 if the page is a valid log page (magic, count and CRC-32 are correct). */
uint8_t Flash_Page_Valid(Log_Page_t *page)
{
  return (page->magic == LOG_PAGE_MAGIC) &&
         LOG_STATE_VALID(page->count) &&
         (Flash_Page_CRC(page) == page->crc32);
}

/* Sets the state of a page and updates the page and record counters. */
void Flash_Set_Page_State(uint16_t page, uint8_t state)
{
  uint8_t old = log_page_state[page];

  if (old == LOG_PAGE_CORRUPT)
  {
    log_corrupt_pages--;
  }
  else if (LOG_STATE_VALID(old))
  {
    log_valid_pages--;              // an old page is overwritten (OVERWRITE mode)
    log_total_records -= old;
  }

  log_page_state[page] = state;

  if (state == LOG_PAGE_CORRUPT)
  {
    log_corrupt_pages++;
  }
  else if (LOG_STATE_VALID(state))
  {
    log_valid_pages++;
    log_total_records += state;
  }
}

/*
The pages are written one after the other in a ring, so the oldest page
is the first valid page after the write position.
*/
void Flash_Find_Oldest(void)
{
  log_oldest_page = log_write_page;
  for (uint16_t i = 0; i < AT45_PAGE_COUNT; i++)
  {
    uint16_t p = (log_write_page + i) % AT45_PAGE_COUNT;
    if (LOG_STATE_VALID(log_page_state[p]))
    {
      log_oldest_page = p;
      return;
    }
  }
}

/* Number of free pages from the write position up to the oldest stored page. */
uint16_t Flash_Free_Pages(void)
{
  uint16_t n = 0;

  while (n < AT45_PAGE_COUNT &&
         !LOG_STATE_VALID(log_page_state[(log_write_page + n) % AT45_PAGE_COUNT]))
  {
    n++;
  }
  return n;
}

/*
Number of samples that can still be stored without overwriting
(free pages minus the pages waiting in the RAM buffers).
*/
uint32_t Flash_Free_Records(void)
{
  int32_t  pages = Flash_Free_Pages();
  uint32_t partial = 0;

  for (uint8_t b = 0; b < 2; b++)
  {
    if (log_buf_state[b] != LOG_BUF_FREE)
    {
      pages--;   // this buffer will occupy one page
    }
    if (log_buf_state[b] == LOG_BUF_FILLING)
    {
      partial = LOG_RECORDS_PER_PAGE - log_buf[b].count;
    }
  }
  if (pages < 0)
  {
    return 0;
  }
  return (uint32_t)pages * LOG_RECORDS_PER_PAGE + partial;
}

/*
Puts one sample into the RAM buffer. A full buffer (20 samples) is
written into the flash by Flash_Task while the other buffer is filled.
Returns: LOG_STORE_OK, LOG_STORE_LAST (stored, memory is full now) or
LOG_STORE_FULL (not stored). The last two can only happen in STOP mode.
*/
uint8_t Flash_Store_Sample(uint32_t t_ms, int32_t t_x100, int32_t h_x100, int32_t p_x100)
{
  Log_Page_t *page = &log_buf[log_fill_buf];

  if (!log_ok)
  {
    return LOG_STORE_OK;   // no flash: only the live measurement works
  }

  if (log_mode == LOG_MODE_STOP && Flash_Free_Records() == 0)
  {
    log_full = 1;
    return LOG_STORE_FULL;
  }

  if (log_buf_state[log_fill_buf] == LOG_BUF_FREE)
  {
    /* New page: header of the current measurement */
    memset(page, 0, sizeof(Log_Page_t));
    page->flags = meas_mask;
    page->start_epoch = log_session_epoch;
    log_buf_state[log_fill_buf] = LOG_BUF_FILLING;
  }
  else if (log_buf_state[log_fill_buf] != LOG_BUF_FILLING)
  {
    log_dropped++;   // both buffers are waiting for the flash
    return LOG_STORE_OK;
  }

  page->rec[page->count].t_ms       = t_ms;
  page->rec[page->count].temp_x100  = (int16_t)t_x100;
  page->rec[page->count].hum_x100   = (int16_t)h_x100;
  page->rec[page->count].press_x100 = p_x100;
  page->count++;

  if (page->count >= LOG_RECORDS_PER_PAGE)
  {
    Flash_Close_Page();   // full page: goes to the flash
  }

  if (log_mode == LOG_MODE_STOP && Flash_Free_Records() == 0)
  {
    log_full = 1;
    return LOG_STORE_LAST;
  }
  return LOG_STORE_OK;
}

/* Closes the buffer being filled (also a partial page): it is queued for writing. */
void Flash_Close_Page(void)
{
  if (log_buf_state[log_fill_buf] == LOG_BUF_FILLING)
  {
    log_buf_state[log_fill_buf] = LOG_BUF_READY;
    log_fill_buf ^= 1;
  }
}

/*
Writes the ready RAM buffers into the flash. Called in every main loop cycle,
it never waits: it only checks the flash status and goes to the next step:
  IDLE    -> CRC-32, start erase + program of the page
  PROGRAM -> (ready) start the hardware compare of the page and the buffer
  COMPARE -> (ready) equal: done; different: write again (max. 3 times)
*/
void Flash_Task(void)
{
  Log_Page_t *page = &log_buf[log_wr_buf];

  if (!log_ok)
  {
    return;
  }

  /* Measurement ended or stopped: the partial page is written too */
  if (!meas_running)
  {
    Flash_Close_Page();
  }

  switch (log_wr_state)
  {
    case LOG_WR_IDLE:
      if (log_buf_state[log_wr_buf] != LOG_BUF_READY)
      {
        break;
      }
      if (log_mode == LOG_MODE_STOP && Flash_Free_Pages() == 0)
      {
        /* STOP mode never overwrites stored data */
        log_full = 1;
        log_dropped += page->count;
        log_buf_state[log_wr_buf] = LOG_BUF_FREE;
        log_wr_buf ^= 1;
        break;
      }
      page->magic    = LOG_PAGE_MAGIC;
      page->page_seq = log_next_seq;
      page->crc32    = Flash_Page_CRC(page);
      log_buf_state[log_wr_buf] = LOG_BUF_WRITING;
      log_wr_retry = 0;
      AT45_Program_Start(log_write_page, (uint8_t *)page, log_wr_buf);
      log_wr_tick  = HAL_GetTick();
      log_wr_state = LOG_WR_PROGRAM;
      break;

    case LOG_WR_PROGRAM:
      if (AT45_Read_Status() & AT45_STATUS_READY)
      {
        /* The page buffer of the flash still holds the data: compare it with the page */
        AT45_Compare_Start(log_write_page, log_wr_buf);
        log_wr_tick  = HAL_GetTick();
        log_wr_state = LOG_WR_COMPARE;
      }
      else if (HAL_GetTick() - log_wr_tick > AT45_BUSY_TIMEOUT_MS)
      {
        Flash_Write_Failed();
      }
      break;

    case LOG_WR_COMPARE:
      if (AT45_Read_Status() & AT45_STATUS_READY)
      {
        if ((at45_status & AT45_STATUS_COMP) == 0)
        {
          Flash_Write_Done();     // the page is identical to the buffer
        }
        else
        {
          Flash_Write_Failed();
        }
      }
      else if (HAL_GetTick() - log_wr_tick > AT45_BUSY_TIMEOUT_MS)
      {
        Flash_Write_Failed();
      }
      break;
  }
}

/* Successful (verified) page write: the RAM buffer is free again. */
void Flash_Write_Done(void)
{
  Flash_Set_Page_State(log_write_page, log_buf[log_wr_buf].count);
  log_write_page = (log_write_page + 1) % AT45_PAGE_COUNT;
  log_next_seq++;
  Flash_Find_Oldest();   // OVERWRITE mode: the oldest page may have been overwritten
  log_bad_pages = 0;

  log_buf_state[log_wr_buf] = LOG_BUF_FREE;
  log_wr_buf ^= 1;
  log_wr_state = LOG_WR_IDLE;
}

/*
Failed write or verification: the same page is written again (max. 3 times),
then the page is marked as bad and the data goes to the next page.
*/
void Flash_Write_Failed(void)
{
  log_write_errors++;
  log_wr_retry++;

  if (log_wr_retry < LOG_WRITE_RETRIES)
  {
    AT45_Program_Start(log_write_page, (uint8_t *)&log_buf[log_wr_buf], log_wr_buf);
    log_wr_tick  = HAL_GetTick();
    log_wr_state = LOG_WR_PROGRAM;
    return;
  }

  Flash_Set_Page_State(log_write_page, LOG_PAGE_CORRUPT);
  log_write_page = (log_write_page + 1) % AT45_PAGE_COUNT;
  Flash_Find_Oldest();
  log_buf_state[log_wr_buf] = LOG_BUF_READY;   // written again to the next page
  log_wr_state = LOG_WR_IDLE;

  log_bad_pages++;
  if (log_bad_pages >= LOG_MAX_BAD_PAGES)
  {
    log_ok = 0;   // the flash does not work: logging is switched off
  }
}

/* Writes everything from the RAM buffers into the flash (blocking, max. 1 s). */
void Flash_Wait_Idle(void)
{
  uint32_t start = HAL_GetTick();

  Flash_Close_Page();
  while (log_ok &&
         (log_wr_state != LOG_WR_IDLE ||
          log_buf_state[0] != LOG_BUF_FREE || log_buf_state[1] != LOG_BUF_FREE) &&
         HAL_GetTick() - start < 1000)
  {
    Flash_Task();
  }
}

/*
Sends the state of the flash to the GUI:
"FINFO,<ok>,<valid pages>,<all pages>,<records>,<corrupt pages>,<status>,<write errors>"
*/
void Flash_Send_Info(void)
{
  int len = snprintf(flash_tx_buf, sizeof(flash_tx_buf), "FINFO,%u,%u,%u,%lu,%u,%u,%lu\r\n",
                     log_ok, log_valid_pages, AT45_PAGE_COUNT,
                     (unsigned long)log_total_records, log_corrupt_pages, at45_status,
                     (unsigned long)log_write_errors);
  HAL_UART_Transmit(&huart2, (uint8_t *)flash_tx_buf, (uint16_t)len, 100);
}

/*
Sends one stored page to the GUI: "P,<idx>,<264 bytes in hex>".
The page goes exactly as it is in the flash, so the GUI checks the CRC-32
written at the measurement: this covers the flash, SPI and UART together.
*/
void Flash_Send_Page(uint16_t idx, uint16_t page)
{
  static const char hex[] = "0123456789ABCDEF";
  uint8_t *data = (uint8_t *)&log_rd_page;
  int len;

  Flash_Read_Valid_Page(page);

  len = snprintf(flash_tx_buf, sizeof(flash_tx_buf), "P,%u,", idx);
  for (uint16_t i = 0; i < AT45_PAGE_SIZE; i++)
  {
    flash_tx_buf[len++] = hex[data[i] >> 4];
    flash_tx_buf[len++] = hex[data[i] & 0x0F];
  }
  flash_tx_buf[len++] = '\r';
  flash_tx_buf[len++] = '\n';
  HAL_UART_Transmit(&huart2, (uint8_t *)flash_tx_buf, (uint16_t)len, 1000);
}

/* Physical page of the idx-th stored page (0 = oldest), 0xFFFF if there is none. */
uint16_t Flash_Logical_To_Physical(uint16_t idx)
{
  for (uint16_t i = 0; i < AT45_PAGE_COUNT; i++)
  {
    uint16_t p = (log_oldest_page + i) % AT45_PAGE_COUNT;
    if (LOG_STATE_VALID(log_page_state[p]))
    {
      if (idx == 0)
      {
        return p;
      }
      idx--;
    }
  }
  return 0xFFFF;
}

/*
Sends all stored pages in chronological order:
"FBEGIN,<pages>,<records>", "P,0,..." ... "P,<pages-1>,...", "FEND,<pages>"
*/
void Flash_Dump(void)
{
  uint16_t n = 0;
  int len;

  Flash_Wait_Idle();   // the last samples are also in the flash

  len = snprintf(flash_tx_buf, sizeof(flash_tx_buf), "FBEGIN,%u,%lu\r\n",
                 log_valid_pages, (unsigned long)log_total_records);
  HAL_UART_Transmit(&huart2, (uint8_t *)flash_tx_buf, (uint16_t)len, 100);

  for (uint16_t i = 0; i < AT45_PAGE_COUNT; i++)
  {
    uint16_t p = (log_oldest_page + i) % AT45_PAGE_COUNT;
    if (LOG_STATE_VALID(log_page_state[p]))
    {
      Flash_Send_Page(n, p);
      n++;
    }
  }

  len = snprintf(flash_tx_buf, sizeof(flash_tx_buf), "FEND,%u\r\n", n);
  HAL_UART_Transmit(&huart2, (uint8_t *)flash_tx_buf, (uint16_t)len, 100);
}

/*
Erases the whole flash (128 x Block Erase, max. ~1.5 s) and reports the
progress: "EPROG,<blocks done>,128" ... "ERASED".
*/
void Flash_Erase_All(void)
{
  int len;

  Flash_Wait_Idle();

  for (uint16_t b = 0; b < AT45_BLOCK_COUNT; b++)
  {
    AT45_Block_Erase(b);
    if ((b + 1) % 8 == 0)
    {
      len = snprintf(flash_tx_buf, sizeof(flash_tx_buf), "EPROG,%u,%u\r\n",
                     b + 1, AT45_BLOCK_COUNT);
      HAL_UART_Transmit(&huart2, (uint8_t *)flash_tx_buf, (uint16_t)len, 100);
    }
  }

  Flash_Scan();   // checks the erase and resets the log state
  log_full = 0;
  HAL_UART_Transmit(&huart2, (uint8_t *)"ERASED\r\n", 8, 100);
}

/* ------------------------- UART communication with the GUI ---------------- */

/*
Rx Transfer completed callback: collects the received bytes into a
line buffer. A '\n' or '\r' character closes the command.
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    if (uart_rx_byte == '\n' || uart_rx_byte == '\r')
    {
      if (uart_rx_idx > 0)
      {
        uart_rx_buf[uart_rx_idx] = '\0';
        strcpy(cmd_line, uart_rx_buf);
        cmd_ready = 1;
        uart_rx_idx = 0;
      }
    }
    else if (uart_rx_idx < sizeof(uart_rx_buf) - 1)
    {
      uart_rx_buf[uart_rx_idx++] = (char)uart_rx_byte;
    }
    HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1);   // receive the next byte
  }
}

/* UART error callback (e.g. overrun): restarts the reception. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    uart_rx_idx = 0;   // the partially received (damaged) command line is dropped
    HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1);
  }
}

/*
Processes a command received from the GUI.
  * Commands:
      "START <mask> <interval_ms> <duration_s> [<full_mode>]"   e.g. "START 7 1000 60 1"
                  full_mode: 0 = stop when the flash is full (default), 1 = overwrite the oldest
      "STOP"
      "TIME <seconds since 1970, local time>"     sets the RTC
      "INFO"                                      state of the external flash
      "DUMP"                                      sends all stored pages
      "PAGE <idx>"                                sends one stored page again
      "ERASE"                                     erases the external flash
  * Parameter:  cmd Null-terminated command string
*/
void Process_Command(char *cmd)
{
  unsigned int mask, interval, duration, full_mode = 0;
  int n;

  if (strncmp(cmd, "START", 5) == 0)
  {
    n = sscanf(cmd + 5, "%u %u %u %u", &mask, &interval, &duration, &full_mode);
    if (n >= 3)
    {
      if (interval < MEAS_MIN_INTERVAL_MS)
      {
        interval = MEAS_MIN_INTERVAL_MS;
      }

      /* External flash: the previous measurement is completely written,
         the new one starts on a new page */
      Flash_Wait_Idle();
      log_mode = (n == 4 && full_mode == 1) ? LOG_MODE_OVERWRITE : LOG_MODE_STOP;
      log_full = 0;
      log_session_epoch = RTC_Get_Epoch();
      if (log_ok && log_mode == LOG_MODE_STOP && Flash_Free_Records() == 0)
      {
        log_full = 1;   // STOP mode and the memory is already full: no measurement
        HAL_UART_Transmit(&huart2, (uint8_t *)"FULL\r\nEND\r\n", 11, 100);
        return;
      }

      meas_mask          = (uint8_t)mask;
      meas_interval_ms   = interval;
      /* Samples at t = 0, T, 2T, ... while t < duration -> ceil(duration / T) */
      meas_samples_total = (duration * 1000U + interval - 1U) / interval;
      meas_sample_idx    = 0;
      meas_overrun       = 0;
      meas_running       = 1;
      meas_trigger       = 1;   // first sample immediately
      Sampling_Timer_Start(meas_interval_ms);
      HAL_UART_Transmit(&huart2, (uint8_t *)"OK\r\n", 4, 100);
    }
  }
  else if (strncmp(cmd, "STOP", 4) == 0)
  {
    Sampling_Timer_Stop();
    meas_running = 0;
    meas_trigger = 0;
    HAL_UART_Transmit(&huart2, (uint8_t *)"END\r\n", 5, 100);
  }
  else if (strncmp(cmd, "TIME", 4) == 0)
  {
    unsigned long epoch;
    if (sscanf(cmd + 4, "%lu", &epoch) == 1 && RTC_Set_Epoch((uint32_t)epoch) == 0)
    {
      HAL_UART_Transmit(&huart2, (uint8_t *)"OK\r\n", 4, 100);
    }
  }
  else if (strncmp(cmd, "INFO", 4) == 0)
  {
    Flash_Send_Info();
  }
  else if (strncmp(cmd, "DUMP", 4) == 0)
  {
    if (meas_running || !log_ok)
    {
      HAL_UART_Transmit(&huart2, (uint8_t *)"FERR\r\n", 6, 100);   // only without measurement
    }
    else
    {
      Flash_Dump();
    }
  }
  else if (strncmp(cmd, "PAGE", 4) == 0)
  {
    unsigned int idx;
    uint16_t page = 0xFFFF;
    if (!meas_running && log_ok && sscanf(cmd + 4, "%u", &idx) == 1)
    {
      page = Flash_Logical_To_Physical((uint16_t)idx);
    }
    if (page == 0xFFFF)
    {
      HAL_UART_Transmit(&huart2, (uint8_t *)"FERR\r\n", 6, 100);
    }
    else
    {
      Flash_Send_Page((uint16_t)idx, page);
    }
  }
  else if (strncmp(cmd, "ERASE", 5) == 0)
  {
    if (meas_running || !log_ok)
    {
      HAL_UART_Transmit(&huart2, (uint8_t *)"FERR\r\n", 6, 100);
    }
    else
    {
      Flash_Erase_All();
    }
  }
}

/*
One measurement cycle: measures only the selected quantities and
sends them to the GUI: "D,<time_ms>,<T*100>,<H*100>,<P*100>,<rtc_epoch>"
Values are sent as integers, so printf float support is not
needed. time_ms is the nominal (timer based) sample time,
rtc_epoch is 0 if the RTC was not set.
The sample is also stored in the external flash (through the RAM buffer).
If the flash is full in STOP mode, "FULL" is sent and the measurement stops.
 */
void Measure_And_Send(void)
{
  int32_t t_x100 = 0, h_x100 = 0, p_x100 = 0;
  uint32_t t_ms = meas_sample_idx * meas_interval_ms;   // nominal sample time
  int len;

  if (meas_mask & MASK_TEMP)
  {
    Measure_Temperature();
    t_x100 = (int32_t)(avg_temp * 100.0f);
  }
  if (meas_mask & MASK_HUM)
  {
    HTS221_Measure_Humidity();
    h_x100 = (int32_t)(hts221_humidity * 100.0f);
  }
  if (meas_mask & MASK_PRESS)
  {
    LPS22HH_Measure_Pressure();
    p_x100 = (int32_t)(lps22hh_pressure * 100.0f);
  }

  len = snprintf(tx_buf, sizeof(tx_buf), "D,%lu,%ld,%ld,%ld,%lu\r\n",
                 (unsigned long)t_ms, (long)t_x100, (long)h_x100, (long)p_x100,
                 (unsigned long)RTC_Get_Epoch());
  HAL_UART_Transmit(&huart2, (uint8_t *)tx_buf, (uint16_t)len, 100);

  /* Storing the sample in the external flash */
  if (Flash_Store_Sample(t_ms, t_x100, h_x100, p_x100) != LOG_STORE_OK)
  {
    /* STOP mode, the memory is full: this is the last sample, the main loop
       stops the measurement and sends "END" */
    HAL_UART_Transmit(&huart2, (uint8_t *)"FULL\r\n", 6, 100);
    meas_samples_total = meas_sample_idx + 1;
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
