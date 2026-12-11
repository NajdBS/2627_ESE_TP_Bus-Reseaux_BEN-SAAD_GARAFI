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
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static HAL_StatusTypeDef I2C_ReadReg(uint16_t devAddr, uint8_t regAddr, uint8_t *pBuf, uint16_t len);
static HAL_StatusTypeDef I2C_WriteReg(uint16_t devAddr, uint8_t regAddr, uint8_t val);
static uint16_t U16_LE(const uint8_t *buf, uint8_t offset);
static int16_t  S16_LE(const uint8_t *buf, uint8_t offset);
static int16_t  S16_BE(const uint8_t *buf, uint8_t offset);
static void print_val2(int32_t val_x100);
static void print_xyz_unit(const char *label, const char *unit, int16_t x, int16_t y, int16_t z, int32_t scale);
static BMP280_S32_t bmp280_compensate_T_int32(BMP280_S32_t adc_T);
static BMP280_U32_t bmp280_compensate_P_int32(BMP280_S32_t adc_P);
static HAL_StatusTypeDef ADXL345_Init(void);
static HAL_StatusTypeDef ADXL345_ReadXYZ(int16_t *ax, int16_t *ay, int16_t *az);
static HAL_StatusTypeDef MPU9250_Init(void);
static HAL_StatusTypeDef MPU9250_ReadAccelGyro(int16_t *ax, int16_t *ay, int16_t *az,
                                               int16_t *gx, int16_t *gy, int16_t *gz);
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
  /* USER CODE BEGIN 2 */
  printf("\r\n--- TP1 Bus I2C ---\r\n");

  const uint16_t candidates[2] = {BMP280_ADDR_LOW, BMP280_ADDR_HIGH};
  uint8_t found = 0U;
  for (uint8_t i = 0U; i < 2U; i++)
  {
    uint8_t id_probe = 0U;
    if ((I2C_ReadReg(candidates[i], BMP280_REG_ID, &id_probe, 1U) == HAL_OK) &&
        (id_probe == BMP280_CHIP_ID))
    {
      bmp280_addr = candidates[i];
      found = 1U;
      break;
    }
  }

  if (found != 0U)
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
  uint8_t adxl_ok = (ADXL345_Init() == HAL_OK) ? 1U : 0U;
  uint8_t mpu_ok  = 0U;
  if (adxl_ok == 0U)
  {
    mpu_ok = (MPU9250_Init() == HAL_OK) ? 1U : 0U;
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint8_t raw[BMP280_RAW_DATA_LEN] = {0};
    if ((found != 0U) && (I2C_ReadReg(bmp280_addr, BMP280_REG_PRESS_MSB, raw, BMP280_RAW_DATA_LEN) == HAL_OK))
    {
      int32_t adc_P = (int32_t)(((uint32_t)raw[0] << 12) | ((uint32_t)raw[1] << 4) | ((uint32_t)raw[2] >> 4));
      int32_t adc_T = (int32_t)(((uint32_t)raw[3] << 12) | ((uint32_t)raw[4] << 4) | ((uint32_t)raw[5] >> 4));

      BMP280_S32_t temp_c100 = bmp280_compensate_T_int32(adc_T);
      BMP280_U32_t press_pa  = bmp280_compensate_P_int32(adc_P);

      printf("T = ");
      print_val2((int32_t)temp_c100);
      printf(" C | P = %lu.%02lu hPa (%lu Pa)\r\n",
             (unsigned long)(press_pa / 100UL), (unsigned long)(press_pa % 100UL),
             (unsigned long)press_pa);
    }
    else if (found != 0U)
    {
      printf("Erreur lecture BMP280\r\n");
    }

    if (adxl_ok != 0U)
    {
      int16_t ax = 0, ay = 0, az = 0;
      if (ADXL345_ReadXYZ(&ax, &ay, &az) == HAL_OK)
      {
        print_xyz_unit("Accel ADXL345", "g", ax, ay, az, ADXL345_LSB_PER_G);
      }
      else
      {
        printf("Erreur lecture ADXL345\r\n");
      }
    }
    else if (mpu_ok != 0U)
    {
      int16_t ax = 0, ay = 0, az = 0;
      int16_t gx = 0, gy = 0, gz = 0;
      if (MPU9250_ReadAccelGyro(&ax, &ay, &az, &gx, &gy, &gz) == HAL_OK)
      {
        print_xyz_unit("Accel MPU9250", "g", ax, ay, az, MPU9250_LSB_PER_G);
        print_xyz_unit("Gyro  MPU9250", "deg/s", gx, gy, gz, MPU9250_GYRO_LSB_PER_DPS);
      }
      else
      {
        printf("Erreur lecture MPU9250\r\n");
      }
    }

    HAL_Delay(1000U);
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

static void print_val2(int32_t val_x100)
{
  if (val_x100 < 0)
  {
    printf("-");
    val_x100 = -val_x100;
  }
  printf("%ld.%02ld", (long)(val_x100 / 100), (long)(val_x100 % 100));
}

static void print_xyz_unit(const char *label, const char *unit, int16_t x, int16_t y, int16_t z, int32_t scale)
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

static HAL_StatusTypeDef ADXL345_ReadXYZ(int16_t *ax, int16_t *ay, int16_t *az)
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
static HAL_StatusTypeDef MPU9250_ReadAccelGyro(int16_t *ax, int16_t *ay, int16_t *az,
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
