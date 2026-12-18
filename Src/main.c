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
#include "i2c.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef int32_t  BMP280_S32_t;
typedef uint32_t BMP280_U32_t;

typedef struct
{
  uint16_t dig_T1;
  int16_t  dig_T2;
  int16_t  dig_T3;
  uint16_t dig_P1;
  int16_t  dig_P2;
  int16_t  dig_P3;
  int16_t  dig_P4;
  int16_t  dig_P5;
  int16_t  dig_P6;
  int16_t  dig_P7;
  int16_t  dig_P8;
  int16_t  dig_P9;
} BMP280_CalibData_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define I2C_TIMEOUT_MS         100U

/* BMP280 (adresses sur 8 bits pour HAL : 7 bits << 1) */
#define BMP280_ADDR_LOW        (0x76U << 1)
#define BMP280_ADDR_HIGH       (0x77U << 1)
#define BMP280_REG_ID          0xD0U
#define BMP280_CHIP_ID         0x58U
#define BMP280_REG_CTRL_MEAS   0xF4U
#define BMP280_CTRL_MEAS_VAL   0x57U  /* Normal, P x16, T x2 */
#define BMP280_REG_CALIB_START 0x88U
#define BMP280_CALIB_LEN       24U
#define BMP280_REG_PRESS_MSB   0xF7U
#define BMP280_RAW_DATA_LEN    6U

/* ADXL345 (+/-2g par defaut -> 256 LSB/g) */
#define ADXL345_ADDR_LOW       (0x53U << 1)
#define ADXL345_ADDR_HIGH      (0x1DU << 1)
#define ADXL345_REG_DEVID      0x00U
#define ADXL345_DEVID_VAL      0xE5U
#define ADXL345_REG_POWER_CTL  0x2DU
#define ADXL345_MEASURE_BIT    0x08U
#define ADXL345_REG_DATAX0     0x32U
#define ADXL345_LSB_PER_G      256

/* MPU-9250 (+/-2g -> 16384 LSB/g, +/-250 deg/s -> 131 LSB/(deg/s)) */
#define MPU9250_ADDR_LOW         (0x68U << 1)
#define MPU9250_ADDR_HIGH        (0x69U << 1)
#define MPU9250_REG_PWR_MGMT_1   0x6BU
#define MPU9250_REG_PWR_MGMT_2   0x6CU
#define MPU9250_REG_ACCEL_XOUT_H 0x3BU
#define MPU9250_REG_GYRO_XOUT_H  0x43U
#define MPU9250_LSB_PER_G        16384
#define MPU9250_GYRO_LSB_PER_DPS 131
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint16_t bmp280_addr   = BMP280_ADDR_LOW;
uint8_t  reg_id        = BMP280_REG_ID;
uint8_t  chip_id       = 0U;
uint8_t  reg_ctrl_meas = BMP280_REG_CTRL_MEAS;
uint8_t  ctrl_readback = 0U;
BMP280_CalibData_t bmp280_calib = {0};
static BMP280_S32_t t_fine = 0;

uint16_t adxl345_addr = 0U;
uint16_t mpu9250_addr = 0U;
uint8_t  bmp280_found = 0U;

/* Variables TP2 : reception UART1 (Raspberry Pi) */
uint8_t rx_byte = 0;
char rx_buf[32];
uint8_t rx_idx = 0;
volatile uint8_t cmd_ready = 0;

int32_t last_temp_c100 = 0;
uint32_t last_press_pa = 0;
int32_t coeff_k = 100; /* K en centiemes (100 = 1.00) */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static HAL_StatusTypeDef I2C_ReadReg(uint16_t devAddr, uint8_t regAddr, uint8_t *pBuf, uint16_t len);
static HAL_StatusTypeDef I2C_WriteReg(uint16_t devAddr, uint8_t regAddr, uint8_t val);
static uint16_t U16_LE(const uint8_t *buf, uint8_t offset);
static int16_t  S16_LE(const uint8_t *buf, uint8_t offset);
static int16_t  S16_BE(const uint8_t *buf, uint8_t offset);
void print_val2(int32_t val_x100);
void print_xyz_unit(const char *label, const char *unit, int16_t x, int16_t y, int16_t z, int32_t scale);
static BMP280_S32_t bmp280_compensate_T_int32(BMP280_S32_t adc_T);
static BMP280_U32_t bmp280_compensate_P_int32(BMP280_S32_t adc_P);
static HAL_StatusTypeDef ADXL345_Init(void);
HAL_StatusTypeDef ADXL345_ReadXYZ(int16_t *ax, int16_t *ay, int16_t *az);
static HAL_StatusTypeDef MPU9250_Init(void);
HAL_StatusTypeDef MPU9250_ReadAccelGyro(int16_t *ax, int16_t *ay, int16_t *az,
                                        int16_t *gx, int16_t *gy, int16_t *gz);
static uint8_t BMP280_ReadMeasure(int32_t *temp_c100, uint32_t *press_pa);
static void Handle_RPi_Command(char *cmd);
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
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  printf("\r\n--- TP1/TP2 Bus I2C + UART ---\r\n");

  const uint16_t candidates[2] = {BMP280_ADDR_LOW, BMP280_ADDR_HIGH};
  bmp280_found = 0U;
  for (uint8_t i = 0U; i < 2U; i++)
  {
    uint8_t id_probe = 0U;
    if ((I2C_ReadReg(candidates[i], BMP280_REG_ID, &id_probe, 1U) == HAL_OK) &&
        (id_probe == BMP280_CHIP_ID))
    {
      bmp280_addr = candidates[i];
      bmp280_found = 1U;
      break;
    }
  }

  if (bmp280_found != 0U)
  {
    printf("BMP280 OK (addr=0x%02X, ID=0x%02X)\r\n", bmp280_addr, BMP280_CHIP_ID);

    /* Config ctrl_meas : mode normal, P x16, T x2 */
    uint8_t cfg[2] = {BMP280_REG_CTRL_MEAS, BMP280_CTRL_MEAS_VAL};
    if ((HAL_I2C_Master_Transmit(&hi2c1, bmp280_addr, cfg, 2U, I2C_TIMEOUT_MS) == HAL_OK) &&
        (I2C_ReadReg(bmp280_addr, BMP280_REG_CTRL_MEAS, &ctrl_readback, 1U) == HAL_OK) &&
        (ctrl_readback == BMP280_CTRL_MEAS_VAL))
    {
      printf("ctrl_meas = 0x%02X\r\n", ctrl_readback);
    }
    else
    {
      printf("Erreur config ctrl_meas (0x%02X)\r\n", ctrl_readback);
    }

    /* Lecture des 24 octets d'etalonnage (0x88..0x9F) */
    uint8_t cal[BMP280_CALIB_LEN] = {0};
    if (I2C_ReadReg(bmp280_addr, BMP280_REG_CALIB_START, cal, BMP280_CALIB_LEN) == HAL_OK)
    {
      bmp280_calib.dig_T1 = U16_LE(cal, 0U);
      bmp280_calib.dig_T2 = S16_LE(cal, 2U);
      bmp280_calib.dig_T3 = S16_LE(cal, 4U);
      bmp280_calib.dig_P1 = U16_LE(cal, 6U);
      bmp280_calib.dig_P2 = S16_LE(cal, 8U);
      bmp280_calib.dig_P3 = S16_LE(cal, 10U);
      bmp280_calib.dig_P4 = S16_LE(cal, 12U);
      bmp280_calib.dig_P5 = S16_LE(cal, 14U);
      bmp280_calib.dig_P6 = S16_LE(cal, 16U);
      bmp280_calib.dig_P7 = S16_LE(cal, 18U);
      bmp280_calib.dig_P8 = S16_LE(cal, 20U);
      bmp280_calib.dig_P9 = S16_LE(cal, 22U);
    }
    else
    {
      printf("Erreur lecture etalonnage BMP280\r\n");
    }
  }
  else
  {
    printf("BMP280 non detecte\r\n");
  }

  /* Recherche de l'accelerometre sur le meme bus I2C1 */
  if (ADXL345_Init() != HAL_OK)
  {
    MPU9250_Init();
  }

  /* Lancement de la reception sur USART1 (Raspberry Pi) */
  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  printf("UART1 pret (115200 bauds)\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    if (cmd_ready)
    {
      Handle_RPi_Command(rx_buf);
      rx_idx = 0;
      cmd_ready = 0;
    }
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
static HAL_StatusTypeDef I2C_ReadReg(uint16_t devAddr, uint8_t regAddr, uint8_t *pBuf, uint16_t len)
{
  if (HAL_I2C_Master_Transmit(&hi2c1, devAddr, &regAddr, 1U, I2C_TIMEOUT_MS) != HAL_OK)
  {
    return HAL_ERROR;
  }
  return HAL_I2C_Master_Receive(&hi2c1, devAddr, pBuf, len, I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef I2C_WriteReg(uint16_t devAddr, uint8_t regAddr, uint8_t val)
{
  uint8_t frame[2] = {regAddr, val};
  return HAL_I2C_Master_Transmit(&hi2c1, devAddr, frame, 2U, I2C_TIMEOUT_MS);
}

static uint16_t U16_LE(const uint8_t *buf, uint8_t offset)
{
  return (uint16_t)(((uint16_t)buf[offset + 1U] << 8) | buf[offset]);
}

static int16_t S16_LE(const uint8_t *buf, uint8_t offset)
{
  return (int16_t)U16_LE(buf, offset);
}

static int16_t S16_BE(const uint8_t *buf, uint8_t offset)
{
  return (int16_t)(((uint16_t)buf[offset] << 8) | buf[offset + 1U]);
}

void print_val2(int32_t val_x100)
{
  if (val_x100 < 0)
  {
    printf("-");
    val_x100 = -val_x100;
  }
  printf("%ld.%02ld", (long)(val_x100 / 100), (long)(val_x100 % 100));
}

void print_xyz_unit(const char *label, const char *unit, int16_t x, int16_t y, int16_t z, int32_t scale)
{
  int32_t vx = ((int32_t)x * 100) / scale;
  int32_t vy = ((int32_t)y * 100) / scale;
  int32_t vz = ((int32_t)z * 100) / scale;

  printf("%s : X = ", label);
  print_val2(vx);
  printf(" %s | Y = ", unit);
  print_val2(vy);
  printf(" %s | Z = ", unit);
  print_val2(vz);
  printf(" %s\r\n", unit);
}

/* Formules de compensation 32 bits (datasheet BMP280, annexe 8.2) */
static BMP280_S32_t bmp280_compensate_T_int32(BMP280_S32_t adc_T)
{
  BMP280_S32_t var1, var2, T;
  var1 = ((((adc_T >> 3) - ((BMP280_S32_t)bmp280_calib.dig_T1 << 1))) *
          ((BMP280_S32_t)bmp280_calib.dig_T2)) >> 11;
  var2 = (((((adc_T >> 4) - ((BMP280_S32_t)bmp280_calib.dig_T1)) *
            ((adc_T >> 4) - ((BMP280_S32_t)bmp280_calib.dig_T1))) >> 12) *
          ((BMP280_S32_t)bmp280_calib.dig_T3)) >> 14;
  t_fine = var1 + var2;
  T = (t_fine * 5 + 128) >> 8;
  return T;
}

/* Formule de compensation pression en Pa (entier 32 bits) */
static BMP280_U32_t bmp280_compensate_P_int32(BMP280_S32_t adc_P)
{
  BMP280_S32_t var1, var2;
  BMP280_U32_t p;
  var1 = (((BMP280_S32_t)t_fine) >> 1) - (BMP280_S32_t)64000;
  var2 = (((var1 >> 2) * (var1 >> 2)) >> 11) * ((BMP280_S32_t)bmp280_calib.dig_P6);
  var2 = var2 + ((var1 * ((BMP280_S32_t)bmp280_calib.dig_P5)) << 1);
  var2 = (var2 >> 2) + (((BMP280_S32_t)bmp280_calib.dig_P4) << 16);
  var1 = (((bmp280_calib.dig_P3 * (((var1 >> 2) * (var1 >> 2)) >> 13)) >> 3) +
          ((((BMP280_S32_t)bmp280_calib.dig_P2) * var1) >> 1)) >> 18;
  var1 = ((((32768 + var1)) * ((BMP280_S32_t)bmp280_calib.dig_P1)) >> 15);
  if (var1 == 0)
  {
    return 0;
  }
  p = (((BMP280_U32_t)(((BMP280_S32_t)1048576) - adc_P) - (var2 >> 12))) * 3125U;
  if (p < 0x80000000UL)
  {
    p = (p << 1) / ((BMP280_U32_t)var1);
  }
  else
  {
    p = (p / (BMP280_U32_t)var1) * 2U;
  }
  var1 = (((BMP280_S32_t)bmp280_calib.dig_P9) * ((BMP280_S32_t)(((p >> 3) * (p >> 3)) >> 13))) >> 12;
  var2 = (((BMP280_S32_t)(p >> 2)) * ((BMP280_S32_t)bmp280_calib.dig_P8)) >> 13;
  p = (BMP280_U32_t)((BMP280_S32_t)p + ((var1 + var2 + bmp280_calib.dig_P7) >> 4));
  return p;
}

static HAL_StatusTypeDef ADXL345_Init(void)
{
  const uint16_t candidates[2] = {ADXL345_ADDR_LOW, ADXL345_ADDR_HIGH};
  uint8_t devid = 0U;

  adxl345_addr = 0U;
  for (uint8_t i = 0U; i < 2U; i++)
  {
    if ((I2C_ReadReg(candidates[i], ADXL345_REG_DEVID, &devid, 1U) == HAL_OK) &&
        (devid == ADXL345_DEVID_VAL))
    {
      adxl345_addr = candidates[i];
      break;
    }
  }
  if (adxl345_addr == 0U)
  {
    return HAL_ERROR;
  }

  printf("ADXL345 OK (addr=0x%02X, DEVID=0x%02X)\r\n", adxl345_addr, devid);

  /* Passage en mode mesure (bit Measure D3 = 1) */
  return I2C_WriteReg(adxl345_addr, ADXL345_REG_POWER_CTL, ADXL345_MEASURE_BIT);
}

HAL_StatusTypeDef ADXL345_ReadXYZ(int16_t *ax, int16_t *ay, int16_t *az)
{
  uint8_t raw[6] = {0};
  if (I2C_ReadReg(adxl345_addr, ADXL345_REG_DATAX0, raw, 6U) != HAL_OK)
  {
    return HAL_ERROR;
  }

  *ax = S16_LE(raw, 0U);
  *ay = S16_LE(raw, 2U);
  *az = S16_LE(raw, 4U);
  return HAL_OK;
}

static HAL_StatusTypeDef MPU9250_Init(void)
{
  const uint16_t candidates[2] = {MPU9250_ADDR_LOW, MPU9250_ADDR_HIGH};
  uint8_t pwr = 0U;

  mpu9250_addr = 0U;
  for (uint8_t i = 0U; i < 2U; i++)
  {
    if (I2C_ReadReg(candidates[i], MPU9250_REG_PWR_MGMT_1, &pwr, 1U) == HAL_OK)
    {
      mpu9250_addr = candidates[i];
      break;
    }
  }
  if (mpu9250_addr == 0U)
  {
    return HAL_ERROR;
  }

  printf("MPU9250 OK (addr=0x%02X)\r\n", mpu9250_addr);

  /* Reveil du capteur et activation des 6 axes (accel + gyro) */
  if (I2C_WriteReg(mpu9250_addr, MPU9250_REG_PWR_MGMT_1, 0x00U) != HAL_OK)
  {
    return HAL_ERROR;
  }
  return I2C_WriteReg(mpu9250_addr, MPU9250_REG_PWR_MGMT_2, 0x00U);
}

/* Lecture en rafale des 14 octets depuis 0x3B : Accel (0..5), Temp (6..7), Gyro (8..13) */
HAL_StatusTypeDef MPU9250_ReadAccelGyro(int16_t *ax, int16_t *ay, int16_t *az,
                                        int16_t *gx, int16_t *gy, int16_t *gz)
{
  uint8_t raw[14] = {0};
  if (I2C_ReadReg(mpu9250_addr, MPU9250_REG_ACCEL_XOUT_H, raw, 14U) != HAL_OK)
  {
    return HAL_ERROR;
  }

  *ax = S16_BE(raw, 0U);
  *ay = S16_BE(raw, 2U);
  *az = S16_BE(raw, 4U);
  *gx = S16_BE(raw, 8U);
  *gy = S16_BE(raw, 10U);
  *gz = S16_BE(raw, 12U);
  return HAL_OK;
}

/* Lecture et compensation temperature + pression du BMP280 */
static uint8_t BMP280_ReadMeasure(int32_t *temp_c100, uint32_t *press_pa)
{
  uint8_t raw[BMP280_RAW_DATA_LEN] = {0};
  if (I2C_ReadReg(bmp280_addr, BMP280_REG_PRESS_MSB, raw, BMP280_RAW_DATA_LEN) != HAL_OK)
  {
    return 0U;
  }

  int32_t adc_P = (int32_t)(((uint32_t)raw[0] << 12) | ((uint32_t)raw[1] << 4) | ((uint32_t)raw[2] >> 4));
  int32_t adc_T = (int32_t)(((uint32_t)raw[3] << 12) | ((uint32_t)raw[4] << 4) | ((uint32_t)raw[5] >> 4));

  *temp_c100 = (int32_t)bmp280_compensate_T_int32(adc_T);
  *press_pa  = (uint32_t)bmp280_compensate_P_int32(adc_P);
  return 1U;
}

/* Traitement des commandes recues du Raspberry Pi */
static void Handle_RPi_Command(char *cmd)
{
  /* Affiche la commande recue sur le terminal PC (USART2) */
  HAL_UART_Transmit(&huart2, (uint8_t *)"> ", 2, 100);
  HAL_UART_Transmit(&huart2, (uint8_t *)cmd, (uint16_t)strlen(cmd), 100);
  HAL_UART_Transmit(&huart2, (uint8_t *)" -> ", 4, 100);

  if (strcmp(cmd, "GET_T") == 0)
  {
    if (bmp280_found != 0U)
    {
      BMP280_ReadMeasure(&last_temp_c100, &last_press_pa);
    }
    int32_t t = last_temp_c100;
    char sign = '+';
    if (t < 0)
    {
      sign = '-';
      t = -t;
    }
    printf("T=%c%02ld.%02ld_C\r\n", sign, (long)(t / 100), (long)(t % 100));
  }
  else if (strcmp(cmd, "GET_P") == 0)
  {
    if (bmp280_found != 0U)
    {
      BMP280_ReadMeasure(&last_temp_c100, &last_press_pa);
    }
    printf("P=%06luPa\r\n", (unsigned long)last_press_pa);
  }
  else if (strncmp(cmd, "SET_K=", 6) == 0)
  {
    coeff_k = atoi(cmd + 6);
    printf("SET_K=OK\r\n");
  }
  else if (strcmp(cmd, "GET_K") == 0)
  {
    int32_t k = (coeff_k < 0) ? -coeff_k : coeff_k;
    printf("K=%02ld.%02ld000\r\n", (long)(k / 100), (long)(k % 100));
  }
  else if (strcmp(cmd, "GET_A") == 0)
  {
    if (bmp280_found != 0U)
    {
      BMP280_ReadMeasure(&last_temp_c100, &last_press_pa);
    }
    int32_t angle = last_temp_c100 * coeff_k;
    if (angle < 0)
    {
      angle = -angle;
    }
    printf("A=%03ld.%04ld\r\n", (long)(angle / 10000), (long)(angle % 10000));
  }
  else
  {
    printf("ERR\r\n");
  }
}

/* Reception UART1 octet par octet sous interruption */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    if (!cmd_ready)
    {
      if ((rx_byte == '\r') || (rx_byte == '\n'))
      {
        if (rx_idx > 0U)
        {
          rx_buf[rx_idx] = '\0';
          cmd_ready = 1U;
        }
      }
      else if (((rx_byte == '\b') || (rx_byte == 0x7FU)) && (rx_idx > 0U))
      {
        rx_idx--;
      }
      else if ((rx_byte >= 32U) && (rx_byte <= 126U) && (rx_idx < (sizeof(rx_buf) - 1U)))
      {
        rx_buf[rx_idx++] = (char)rx_byte;
      }
    }
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  }
}

/* Rearme l'UART1 en cas d'erreur de ligne */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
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
