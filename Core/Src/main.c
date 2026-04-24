/* USER CODE BEGIN Header */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bmi160.h"
#include <math.h>
#include <string.h>
#include<stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* QMC5883P (HP5883) I2C address and registers */
#define QMC5883P_I2C_ADDR_7B   0x2C
#define QMC5883P_I2C_ADDR      (QMC5883P_I2C_ADDR_7B << 1)

#define QMC_REG_CHIP_ID        0x00
#define QMC_REG_DATA_START     0x01  /* X LSB..Z MSB */
#define QMC_REG_STATUS         0x09
#define QMC_REG_CTRL1          0x0A
#define QMC_REG_CTRL2          0x0B
#define QMC_REG_AXIS_CONFIG    0x29

/* UKF state dimension:
   x = [q0 q1 q2 q3 bgx bgy bgz]^T  (quat + gyro bias) */
#define UKF_NX        7
#define UKF_NZ        3          /* measurement dimension for accel OR mag */
#define UKF_NSIGMA    (2*UKF_NX + 1)

/* Unscented transform params (Wan & van der Merwe / Becker) */
#define UKF_ALPHA     0.1f
#define UKF_BETA      2.0f
#define UKF_KAPPA     0.0f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CORDIC_HandleTypeDef hcordic;

FMAC_HandleTypeDef hfmac;

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */


/* QMC5883P calibration */
static float   qmc_offset[3]     = {0.0f, 0.0f, 0.0f};
static float   qmc_scale[3]      = {1.0f, 1.0f, 1.0f};
static int16_t qmc_min_raw[3]    = {0, 0, 0};
static int16_t qmc_max_raw[3]    = {0, 0, 0};
static uint8_t qmc_calib_started = 0;
static uint8_t qmc_calib_done    = 0;
static uint32_t qmc_calib_start_ms = 0;



/* BMI160 globals */
static struct bmi160_dev        bmi160_dev;
static struct bmi160_sensor_data bmi160_accel;
static struct bmi160_sensor_data bmi160_gyro;

/* UKF globals */
static float ukf_x[UKF_NX];               /* state mean */
static float ukf_P[UKF_NX][UKF_NX];       /* covariance */
static float ukf_Q[UKF_NX][UKF_NX];       /* process noise */
static float ukf_R_acc[UKF_NZ][UKF_NZ];   /* accel meas noise */
static float ukf_R_mag[UKF_NZ][UKF_NZ];   /* mag meas noise */

static float ukf_Wm[UKF_NSIGMA];          /* sigma weights (mean) */
static float ukf_Wc[UKF_NSIGMA];          /* sigma weights (cov) */
static float ukf_lambda;                  /* lambda */
static float ukf_gamma;                   /* sqrt(N+lambda) */

/* Reference vectors in inertial/world frame (unit length) */
static float ukf_g_ref_I[3] = {0.0f, 0.0f, 1.0f};  /* gravity "down" */
static float ukf_m_ref_I[3] = {1.0f, 0.0f, 0.0f};  /* magnetic field (set from calibration later) */
static uint8_t ukf_m_ref_set = 0;

static float bmi_gyro_bias[3] = {0.0f, 0.0f, 0.0f};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_CORDIC_Init(void);
static void MX_FMAC_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */

static void UKF_Init(void);
static void UKF_UpdateMag(const float z_mag[3]);
static void UKF_UpdateAccel(const float z_acc[3]);
static void UKF_Predict(const float u_gyro[3], float dt);
static void UKF_AlignQuatToRef(const float q_ref[4], float q[4]);
static void UKF_NormalizeQuat(float *q);

static int BMI160_Read(float *gx, float *gy, float *gz, float *ax, float *ay, float *az);
static int8_t BMI160_Init(void);
static float BMI160_GyroLSBPerDPS(void);
static float BMI160_AccelLSBPerG(void);
static void BMI160_DelayMs(uint32_t period);
static int8_t BMI160_SPI_Write(uint8_t dev_id, uint8_t reg_addr, uint8_t *data, uint16_t len);
static int8_t BMI160_SPI_Read(uint8_t dev_id, uint8_t reg_addr, uint8_t *data, uint16_t len);
static HAL_StatusTypeDef QMC_ReadCalibrated(float *mx, float *my, float *mz);
static HAL_StatusTypeDef QMC_ReadRaw(int16_t *mx, int16_t *my, int16_t *mz);
static HAL_StatusTypeDef QMC_Init(void);
static HAL_StatusTypeDef QMC_ReadReg(uint8_t reg, uint8_t *val);
static HAL_StatusTypeDef QMC_WriteReg(uint8_t reg, uint8_t val);

static void Map_BMI_to_body(const float v_in[3], float v_out[3]);
static void Map_QMC_to_body(const float v_in[3], float v_out[3]);
static void BMI160_Calibrate_Static(void);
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
  MX_USART1_UART_Init();
  MX_CORDIC_Init();
  MX_FMAC_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  if (BMI160_Init() != BMI160_OK) {
	  while(1)
	  {HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin); HAL_Delay(500);}
     }

  if (QMC_Init() != HAL_OK) {
	  while(1)
	  	  {HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin); HAL_Delay(80);}
     }

     UKF_Init();


     uint32_t loopTick = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while(1)
  {
	  uint32_t now = HAL_GetTick();

	     if (now == loopTick) {
	         continue;
	     }

	     float dt = (now - loopTick) * 0.001f;   // ms -> s
	     loopTick = now;

	     if (dt < 0.0005f) dt = 0.0005f;
	     if (dt > 0.01f)   dt = 0.01f;

	     /* 1) Read BMI160 */
	     float gx_raw, gy_raw, gz_raw;
	     float ax_raw, ay_raw, az_raw;

	     if (BMI160_Read(&gx_raw, &gy_raw, &gz_raw, &ax_raw, &ay_raw, &az_raw) == 0) {

	         /* Map from chip frame -> body frame (currently identity) */
	         float gyro_chip[3] = { gx_raw, gy_raw, gz_raw };
	         float acc_chip[3]  = { ax_raw, ay_raw, az_raw };
	         float gyro_body[3], acc_body[3];

	         Map_BMI_to_body(gyro_chip, gyro_body);
	         Map_BMI_to_body(acc_chip,  acc_body);

	         /* Subtract calibrated gyro bias */
	         gyro_body[0] -= bmi_gyro_bias[0];
	         gyro_body[1] -= bmi_gyro_bias[1];
	         gyro_body[2] -= bmi_gyro_bias[2];

	         /* 2) UKF predict with gyro in *body* frame */
	         UKF_Predict(gyro_body, dt);

	         /* 3) Accelerometer update (gravity direction) with gating */
	         const float g_const = 9.80665f;
	         float acc_mag = sqrtf(acc_body[0]*acc_body[0] +
	                               acc_body[1]*acc_body[1] +
	                               acc_body[2]*acc_body[2]);

	         /* Only trust accel when we are near 1 g (not during strong manoeuvres) */
	         if (fabsf(acc_mag - g_const) < 3.0f) {   // ±3 m/s^2 (~±0.3 g) tolerance
	             float acc_norm[3];
	             acc_norm[0] = acc_body[0] / acc_mag;
	             acc_norm[1] = acc_body[1] / acc_mag;
	             acc_norm[2] = acc_body[2] / acc_mag;
	             UKF_UpdateAccel(acc_norm);
	         }
	     }




	     /* 4) Magnetometer update for yaw */
	     float mx_raw, my_raw, mz_raw;
	     if (QMC_ReadCalibrated(&mx_raw, &my_raw, &mz_raw) == HAL_OK) {

	         float mag_chip[3] = { mx_raw, my_raw, mz_raw };
	         float mag_body[3];
	         Map_QMC_to_body(mag_chip, mag_body);  // align mag axes to BMI160/body

	         /* After calibration finished, lock in reference field in world frame */
	         if (qmc_calib_done && !ukf_m_ref_set) {
	             /* mag_body is already normalized from QMC_ReadCalibrated */
	             ukf_m_ref_I[0] = mag_body[0];
	             ukf_m_ref_I[1] = mag_body[1];
	             ukf_m_ref_I[2] = mag_body[2];
	             ukf_m_ref_set  = 1;
	         }

	         if (ukf_m_ref_set) {
	             float mag_meas[3] = { mag_body[0], mag_body[1], mag_body[2] };
	             UKF_UpdateMag(mag_meas);
	         }
	     }



	          /* ================== UART: send quaternion to ESP32-S3 ================== */
	          static uint32_t lastTxTick = 0;
	          uint32_t nowTx = HAL_GetTick();
	          if ((nowTx - lastTxTick) >= 10) {   // every 10 ms -> 100 Hz
	              lastTxTick = nowTx;

	              char buf[64];
	              float qw = ukf_x[0];
	              float qx = -ukf_x[1];
	              float qy = -ukf_x[2];
	              float qz = -ukf_x[3];

	              int len = snprintf(buf, sizeof(buf),
	                                 "%.6f,%.6f,%.6f,%.6f\n",
	                                 qw, qx, qy, qz);
	              if (len > 0 && len < (int)sizeof(buf)) {
	                  HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)len, 10);
	              }
	          }

//	          static float test_angle = 0.0f;
//	          test_angle += 0.01f;              // ~0.01 rad per loop
//	          if (test_angle > 2.0f * 3.14159f) // wrap
//	              test_angle -= 2.0f * 3.14159f;
//
//	          // rotate around Z axis: q = [cos(a/2), 0, 0, sin(a/2)]
//	          float w = cosf(0.5f * test_angle);
//	          float x = 0.0f;
//	          float y = 0.0f;
//	          float z = sinf(0.5f * test_angle);
//
//	          char buf[64];
//	          int len = snprintf(buf, sizeof(buf), "%.6f,%.6f,%.6f,%.6f\n", w, x, y, z);
//	          if (len > 0 && len < (int)sizeof(buf)) {
//	              HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)len, 10);
//	          }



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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV2;
  RCC_OscInitStruct.PLL.PLLN = 85;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV4;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CORDIC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CORDIC_Init(void)
{

  /* USER CODE BEGIN CORDIC_Init 0 */
  /* USER CODE END CORDIC_Init 0 */

  /* USER CODE BEGIN CORDIC_Init 1 */
  /* USER CODE END CORDIC_Init 1 */
  hcordic.Instance = CORDIC;
  if (HAL_CORDIC_Init(&hcordic) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CORDIC_Init 2 */
  /* USER CODE END CORDIC_Init 2 */

}

/**
  * @brief FMAC Initialization Function
  * @param None
  * @retval None
  */
static void MX_FMAC_Init(void)
{

  /* USER CODE BEGIN FMAC_Init 0 */
  /* USER CODE END FMAC_Init 0 */

  /* USER CODE BEGIN FMAC_Init 1 */
  /* USER CODE END FMAC_Init 1 */
  hfmac.Instance = FMAC;
  if (HAL_FMAC_Init(&hfmac) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FMAC_Init 2 */
  /* USER CODE END FMAC_Init 2 */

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
  hi2c1.Init.Timing = 0x00E0B1E5;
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
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */
  /* USER CODE END SPI1_Init 2 */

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
  huart1.Init.BaudRate = 460800;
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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(BMI160_CS_GPIO_Port, BMI160_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : BMI160_CS_Pin */
  GPIO_InitStruct.Pin = BMI160_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(BMI160_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static HAL_StatusTypeDef QMC_WriteReg(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&hi2c1, QMC5883P_I2C_ADDR,
                             reg, I2C_MEMADD_SIZE_8BIT,
                             &val, 1, 10);
}

static HAL_StatusTypeDef QMC_ReadReg(uint8_t reg, uint8_t *val)
{
    /* Proper use of HAL_I2C_Mem_Read does:
       START + (addr+W) + reg + RESTART + (addr+R) + data + STOP */
    return HAL_I2C_Mem_Read(&hi2c1,
                            QMC5883P_I2C_ADDR,   // (0x2C << 1)
                            reg,
                            I2C_MEMADD_SIZE_8BIT,
                            val,
                            1,
                            10);
}

/* Start an online calibration: reset min/max and start timer */


/* Update calibration with a new raw sample.
   After ~10 s, compute offsets and scale factors. */


static HAL_StatusTypeDef QMC_Init(void)
{
    HAL_StatusTypeDef status;
    uint8_t id = 0;

    status = QMC_ReadReg(QMC_REG_CHIP_ID, &id);
    if (status != HAL_OK) return status;
    /* id should be 0x80 on QMC5883P / HP5883 */

    /* Axis config (0x06 matches Arduino test setup) */
    status = QMC_WriteReg(QMC_REG_AXIS_CONFIG, 0x06);
    if (status != HAL_OK) return status;

    /* Soft reset */
    status = QMC_WriteReg(QMC_REG_CTRL2, 0x80);
    if (status != HAL_OK) return status;
    HAL_Delay(5);

    /* Set +/- 8G range, set/reset enabled */
    status = QMC_WriteReg(QMC_REG_CTRL2, 0x08);
    if (status != HAL_OK) return status;

    /* CTRL1: high OSR, 200 Hz ODR, continuous mode (0xCF) */
    status = QMC_WriteReg(QMC_REG_CTRL1, 0xCF);
    if (status != HAL_OK) return status;

    qmc_calib_started = 0;
    qmc_calib_done    = 0;
    qmc_calib_start_ms = HAL_GetTick();

    return HAL_OK;
}

/* Read raw integer magnetometer values */
static HAL_StatusTypeDef QMC_ReadRaw(int16_t *mx, int16_t *my, int16_t *mz)
{
    HAL_StatusTypeDef status;
    uint8_t status_reg;

    status = QMC_ReadReg(QMC_REG_STATUS, &status_reg);
    if (status != HAL_OK) return status;

    if ((status_reg & 0x01u) == 0u) {
        return HAL_BUSY; /* no new data */
    }

    uint8_t buf[6];
    status = HAL_I2C_Mem_Read(&hi2c1,
                              QMC5883P_I2C_ADDR,
                              QMC_REG_DATA_START,
                              I2C_MEMADD_SIZE_8BIT,
                              buf,
                              6,
                              10);
    if (status != HAL_OK) return status;

    int16_t x = (int16_t)((buf[1] << 8) | buf[0]);
    int16_t y = (int16_t)((buf[3] << 8) | buf[2]);
    int16_t z = (int16_t)((buf[5] << 8) | buf[4]);

    if (mx) *mx = x;
    if (my) *my = y;
    if (mz) *mz = z;

    return HAL_OK;
}


/* Read calibrated, normalized magnetometer vector (unit length) */
static HAL_StatusTypeDef QMC_ReadCalibrated(float *mx, float *my, float *mz)
{
    int16_t rx, ry, rz;
    HAL_StatusTypeDef status = QMC_ReadRaw(&rx, &ry, &rz);
    if (status != HAL_OK) return status;

    uint32_t now = HAL_GetTick();

    /* ---- Collect min/max for ~8 seconds after startup ---- */
    if (!qmc_calib_done) {
        if (!qmc_calib_started) {
            qmc_min_raw[0] = qmc_max_raw[0] = rx;
            qmc_min_raw[1] = qmc_max_raw[1] = ry;
            qmc_min_raw[2] = qmc_max_raw[2] = rz;
            qmc_calib_started = 1;
            qmc_calib_start_ms = now;
        } else {
            if (rx < qmc_min_raw[0]) qmc_min_raw[0] = rx;
            if (ry < qmc_min_raw[1]) qmc_min_raw[1] = ry;
            if (rz < qmc_min_raw[2]) qmc_min_raw[2] = rz;

            if (rx > qmc_max_raw[0]) qmc_max_raw[0] = rx;
            if (ry > qmc_max_raw[1]) qmc_max_raw[1] = ry;
            if (rz > qmc_max_raw[2]) qmc_max_raw[2] = rz;
        }

        if ((now - qmc_calib_start_ms) > 8000U) {   /* ~8 s calibration window */
            for (int i = 0; i < 3; i++) {
                float minv = (float)qmc_min_raw[i];
                float maxv = (float)qmc_max_raw[i];
                float span = maxv - minv;

                qmc_offset[i] = 0.5f * (maxv + minv);   // hard-iron offset
                if (span > 100.0f) {
                    qmc_scale[i] = 2.0f / span;        // scale so span ≈ 2 units
                } else {
                    qmc_scale[i] = 1.0f;
                }
            }
            qmc_calib_done = 1;
        }
    }

    /* Apply offset/scale and normalize */
    float fx = ((float)rx - qmc_offset[0]) * qmc_scale[0];
    float fy = ((float)ry - qmc_offset[1]) * qmc_scale[1];
    float fz = ((float)rz - qmc_offset[2]) * qmc_scale[2];

    float n = sqrtf(fx*fx + fy*fy + fz*fz);
    if (n > 1e-6f) {
        fx /= n; fy /= n; fz /= n;
    }

    if (mx) *mx = fx;
    if (my) *my = fy;
    if (mz) *mz = fz;

    return HAL_OK;
}



/* ============================ BMI160 FUNCTIONS ============================ */

/* SPI read/write callbacks for Bosch API */

static int8_t BMI160_SPI_Read(uint8_t dev_id, uint8_t reg_addr,
                              uint8_t *data, uint16_t len)
{
    (void)dev_id;
    HAL_StatusTypeDef status;
    uint8_t addr = reg_addr | 0x80U; /* bit7=1 for read in SPI mode */

    HAL_GPIO_WritePin(BMI160_CS_GPIO_Port, BMI160_CS_Pin, GPIO_PIN_RESET);

    status = HAL_SPI_Transmit(&hspi1, &addr, 1, 10);
    if (status == HAL_OK && len > 0) {
        status = HAL_SPI_Receive(&hspi1, data, len, 10);
    }

    HAL_GPIO_WritePin(BMI160_CS_GPIO_Port, BMI160_CS_Pin, GPIO_PIN_SET);

    return (status == HAL_OK) ? BMI160_OK : BMI160_E_COM_FAIL;
}

static int8_t BMI160_SPI_Write(uint8_t dev_id, uint8_t reg_addr,
                               uint8_t *data, uint16_t len)
{
    (void)dev_id;
    HAL_StatusTypeDef status;
    uint8_t addr = reg_addr & 0x7FU; /* bit7=0 for write */

    HAL_GPIO_WritePin(BMI160_CS_GPIO_Port, BMI160_CS_Pin, GPIO_PIN_RESET);

    status = HAL_SPI_Transmit(&hspi1, &addr, 1, 10);
    if (status == HAL_OK && len > 0) {
        status = HAL_SPI_Transmit(&hspi1, data, len, 10);
    }

    HAL_GPIO_WritePin(BMI160_CS_GPIO_Port, BMI160_CS_Pin, GPIO_PIN_SET);

    return (status == HAL_OK) ? BMI160_OK : BMI160_E_COM_FAIL;
}

static void BMI160_DelayMs(uint32_t period)
{
    HAL_Delay(period);
}

/* Helpers: sensitivity factors (LSB per g / per dps) */

static float BMI160_AccelLSBPerG(void)
{
    switch (bmi160_dev.accel_cfg.range) {
    case BMI160_ACCEL_RANGE_2G:   return 16384.0f;
    case BMI160_ACCEL_RANGE_4G:   return 8192.0f;
    case BMI160_ACCEL_RANGE_8G:   return 4096.0f;
    case BMI160_ACCEL_RANGE_16G:  return 2048.0f;
    default:                      return 16384.0f;
    }
}

static float BMI160_GyroLSBPerDPS(void)
{
    switch (bmi160_dev.gyro_cfg.range) {
    case BMI160_GYRO_RANGE_125_DPS:   return 262.4f;
    case BMI160_GYRO_RANGE_250_DPS:   return 131.2f;
    case BMI160_GYRO_RANGE_500_DPS:   return 65.6f;
    case BMI160_GYRO_RANGE_1000_DPS:  return 32.8f;
    case BMI160_GYRO_RANGE_2000_DPS:  return 16.4f;
    default:                          return 16.4f;
    }
}

static int8_t BMI160_Init(void)
{
    int8_t rslt;

    bmi160_dev.id        = 0;                /* unused for SPI */
    bmi160_dev.intf = BMI160_SPI_INTF;
    bmi160_dev.read      = BMI160_SPI_Read;
    bmi160_dev.write     = BMI160_SPI_Write;
    bmi160_dev.delay_ms  = BMI160_DelayMs;

    rslt = bmi160_init(&bmi160_dev);
    if (rslt != BMI160_OK) {
        return rslt;
    }

    /* Configure accelerometer */
    bmi160_dev.accel_cfg.odr   = BMI160_ACCEL_ODR_800HZ;
    bmi160_dev.accel_cfg.range = BMI160_ACCEL_RANGE_8G;
    bmi160_dev.accel_cfg.bw    = BMI160_ACCEL_BW_NORMAL_AVG4;
    bmi160_dev.accel_cfg.power = BMI160_ACCEL_NORMAL_MODE;

    /* Configure gyroscope */
    bmi160_dev.gyro_cfg.odr    = BMI160_GYRO_ODR_800HZ;
    bmi160_dev.gyro_cfg.range  = BMI160_GYRO_RANGE_2000_DPS;
    bmi160_dev.gyro_cfg.bw     = BMI160_GYRO_BW_NORMAL_MODE;
    bmi160_dev.gyro_cfg.power  = BMI160_GYRO_NORMAL_MODE;

    rslt = bmi160_set_power_mode(&bmi160_dev);
    if (rslt != BMI160_OK) return rslt;

    rslt = bmi160_set_sens_conf(&bmi160_dev);
    return rslt;
}

/* Read accel + gyro and convert to SI units:
   ax,ay,az in m/s^2 ; gx,gy,gz in rad/s */
static int BMI160_Read(float *gx, float *gy, float *gz,
                       float *ax, float *ay, float *az)
{
    int8_t rslt;

    rslt = bmi160_get_sensor_data(BMI160_ACCEL_SEL | BMI160_GYRO_SEL,
                                  &bmi160_accel, &bmi160_gyro, &bmi160_dev);
    if (rslt != BMI160_OK) {
        return -1;
    }

    const float g_const   = 9.80665f;
    const float deg2rad   = 3.14159265358979f / 180.0f;
    float acc_lsb_per_g   = BMI160_AccelLSBPerG();
    float gyr_lsb_per_dps = BMI160_GyroLSBPerDPS();

    if (ax) *ax = (float)bmi160_accel.x * (g_const / acc_lsb_per_g);
    if (ay) *ay = (float)bmi160_accel.y * (g_const / acc_lsb_per_g);
    if (az) *az = (float)bmi160_accel.z * (g_const / acc_lsb_per_g);

    if (gx) *gx = (float)bmi160_gyro.x / gyr_lsb_per_dps * deg2rad;
    if (gy) *gy = (float)bmi160_gyro.y / gyr_lsb_per_dps * deg2rad;
    if (gz) *gz = (float)bmi160_gyro.z / gyr_lsb_per_dps * deg2rad;

    return 0;
}

static void BMI160_Calibrate_Static(void)
{
    const int N = 800;         // ~800 samples (~1 s at ~1 kHz loop)
    float gyro_sum[3] = {0.0f, 0.0f, 0.0f};

    for (int i = 0; i < N; i++) {
        float gx, gy, gz, ax, ay, az;
        if (BMI160_Read(&gx, &gy, &gz, &ax, &ay, &az) == 0) {
            float g_chip[3] = { gx, gy, gz };
            float g_body[3];
            Map_BMI_to_body(g_chip, g_body);

            gyro_sum[0] += g_body[0];
            gyro_sum[1] += g_body[1];
            gyro_sum[2] += g_body[2];
        }
        HAL_Delay(1);  // 1 ms between samples
    }

    bmi_gyro_bias[0] = gyro_sum[0] / (float)N;
    bmi_gyro_bias[1] = gyro_sum[1] / (float)N;
    bmi_gyro_bias[2] = gyro_sum[2] / (float)N;

    /* Optional: send bias over UART once to check */
    char buf[96];
    int len = snprintf(buf, sizeof(buf),
                       "GYRO BIAS (rad/s): %.6f,%.6f,%.6f\r\n",
                       bmi_gyro_bias[0], bmi_gyro_bias[1], bmi_gyro_bias[2]);
    if (len > 0 && len < (int)sizeof(buf)) {
        HAL_UART_Transmit(&huart1, (uint8_t*)buf, (uint16_t)len, 50);
    }
}

/* ============================= UKF FUNCTIONS ============================= */

/* Normalize quaternion q[0..3] */
static void UKF_NormalizeQuat(float *q)
{
    float n = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    if (n > 1e-9f) {
        q[0] /= n;
        q[1] /= n;
        q[2] /= n;
        q[3] /= n;
    } else {
        q[0] = 1.0f;
        q[1] = q[2] = q[3] = 0.0f;
    }
}

static void UKF_AlignQuatToRef(const float q_ref[4], float q[4])
{
    float dot = q_ref[0]*q[0] + q_ref[1]*q[1] +
                q_ref[2]*q[2] + q_ref[3]*q[3];
    if (dot < 0.0f) {
        q[0] = -q[0];
        q[1] = -q[1];
        q[2] = -q[2];
        q[3] = -q[3];
    }
}

/* Cholesky decomposition A = L * L^T, A 7x7 SPD */
static int UKF_Cholesky7(const float A[UKF_NX][UKF_NX],
                         float L[UKF_NX][UKF_NX])
{
    for (uint8_t i = 0; i < UKF_NX; i++) {
        for (uint8_t j = 0; j <= i; j++) {
            float sum = A[i][j];
            for (uint8_t k = 0; k < j; k++) {
                sum -= L[i][k] * L[j][k];
            }
            if (i == j) {
                if (sum <= 0.0f) return -1;
                L[i][j] = sqrtf(sum);
            } else {
                L[i][j] = sum / L[j][j];
            }
        }
        for (uint8_t j = i + 1; j < UKF_NX; j++) {
            L[i][j] = 0.0f;
        }
    }
    return 0;
}

/* Inverse of 3x3 matrix A via explicit formula */
static int UKF_Inv3(const float A[3][3], float Ainv[3][3])
{
    float det =
        A[0][0]*(A[1][1]*A[2][2]-A[1][2]*A[2][1]) -
        A[0][1]*(A[1][0]*A[2][2]-A[1][2]*A[2][0]) +
        A[0][2]*(A[1][0]*A[2][1]-A[1][1]*A[2][0]);

    if (fabsf(det) < 1e-9f) return -1;
    float invdet = 1.0f / det;

    Ainv[0][0] =  (A[1][1]*A[2][2]-A[1][2]*A[2][1]) * invdet;
    Ainv[0][1] = -(A[0][1]*A[2][2]-A[0][2]*A[2][1]) * invdet;
    Ainv[0][2] =  (A[0][1]*A[1][2]-A[0][2]*A[1][1]) * invdet;

    Ainv[1][0] = -(A[1][0]*A[2][2]-A[1][2]*A[2][0]) * invdet;
    Ainv[1][1] =  (A[0][0]*A[2][2]-A[0][2]*A[2][0]) * invdet;
    Ainv[1][2] = -(A[0][0]*A[1][2]-A[0][2]*A[1][0]) * invdet;

    Ainv[2][0] =  (A[1][0]*A[2][1]-A[1][1]*A[2][0]) * invdet;
    Ainv[2][1] = -(A[0][0]*A[2][1]-A[0][1]*A[2][0]) * invdet;
    Ainv[2][2] =  (A[0][0]*A[1][1]-A[0][1]*A[1][0]) * invdet;

    return 0;
}

/* Rotate vector v_in by quaternion q (world->body). v_out = q * v_in * q_conj */
static void UKF_RotateVector(const float q[4],
                             const float v_in[3],
                             float v_out[3])
{
    float qw = q[0], qx = q[1], qy = q[2], qz = q[3];

    /* v_quat = (0, v) */
    float vw0 = 0.0f;
    float vwx = v_in[0];
    float vwy = v_in[1];
    float vwz = v_in[2];

    /* q * v */
    float w1 = qw*vw0 - qx*vwx - qy*vwy - qz*vwz;
    float x1 = qw*vwx + qx*vw0 + qy*vwz - qz*vwy;
    float y1 = qw*vwy - qx*vwz + qy*vw0 + qz*vwx;
    float z1 = qw*vwz + qx*vwy - qy*vwx + qz*vw0;

    /* (q*v)*q_conj */
    float qc0 = qw;
    float qc1 = -qx;
    float qc2 = -qy;
    float qc3 = -qz;

    float wb = w1*qc0 - x1*qc1 - y1*qc2 - z1*qc3;
    (void)wb;
    float xb = w1*qc1 + x1*qc0 + y1*qc3 - z1*qc2;
    float yb = w1*qc2 - x1*qc3 + y1*qc0 + z1*qc1;
    float zb = w1*qc3 + x1*qc2 - y1*qc1 + z1*qc0;

    v_out[0] = xb;
    v_out[1] = yb;
    v_out[2] = zb;
}

/* Build sigma points from current ukf_x, ukf_P */
static int UKF_BuildSigmaPoints(float sigma[UKF_NSIGMA][UKF_NX])
{
    float L[UKF_NX][UKF_NX];
    if (UKF_Cholesky7(ukf_P, L) != 0) return -1;

    /* X0 = x */
    for (uint8_t j = 0; j < UKF_NX; j++) {
        sigma[0][j] = ukf_x[j];
    }

    /* Xi = x +/- gamma * column(L) */
    for (uint8_t i = 0; i < UKF_NX; i++) {
        for (uint8_t j = 0; j < UKF_NX; j++) {
            float delta = ukf_gamma * L[j][i];
            sigma[1 + i][j]          = ukf_x[j] + delta;
            sigma[1 + UKF_NX + i][j] = ukf_x[j] - delta;
        }
    }
    return 0;
}

/* Process model: quaternion integration with gyro, bias random walk */
static void UKF_ProcessModel(const float *x_in,
                             float *x_out,
                             const float u_gyro[3],
                             float dt)
{
    /* state: [q0 q1 q2 q3 bgx bgy bgz] */
    float q[4] = { x_in[0], x_in[1], x_in[2], x_in[3] };
    float bgx  = x_in[4];
    float bgy  = x_in[5];
    float bgz  = x_in[6];

    /* unbiased angular velocity */
    float wx = u_gyro[0] - bgx;
    float wy = u_gyro[1] - bgy;
    float wz = u_gyro[2] - bgz;

    /* integrate quaternion using small rotation quaternion δq */
    float dtheta_x = wx * dt;
    float dtheta_y = wy * dt;
    float dtheta_z = wz * dt;

    float theta = sqrtf(dtheta_x*dtheta_x +
                        dtheta_y*dtheta_y +
                        dtheta_z*dtheta_z);

    float dq[4];
    if (theta > 1e-6f) {
        float half = 0.5f * theta;
        float s = sinf(half) / theta;
        dq[0] = cosf(half);
        dq[1] = dtheta_x * s;
        dq[2] = dtheta_y * s;
        dq[3] = dtheta_z * s;
    } else {
        /* small angle approx */
        dq[0] = 1.0f;
        dq[1] = 0.5f * dtheta_x;
        dq[2] = 0.5f * dtheta_y;
        dq[3] = 0.5f * dtheta_z;
    }

    /* q_new = dq * q */
    float qw = dq[0], qx = dq[1], qy = dq[2], qz = dq[3];
    float qw2 = q[0], qx2 = q[1], qy2 = q[2], qz2 = q[3];

    float qn0 = qw*qw2 - qx*qx2 - qy*qy2 - qz*qz2;
    float qn1 = qw*qx2 + qx*qw2 + qy*qz2 - qz*qy2;
    float qn2 = qw*qy2 - qx*qz2 + qy*qw2 + qz*qx2;
    float qn3 = qw*qz2 + qx*qy2 - qy*qx2 + qz*qw2;

    x_out[0] = qn0;
    x_out[1] = qn1;
    x_out[2] = qn2;
    x_out[3] = qn3;
    UKF_NormalizeQuat(&x_out[0]);

    /* gyro bias random walk (here: constant; Q handles diffusion) */
    x_out[4] = bgx;
    x_out[5] = bgy;
    x_out[6] = bgz;
}

/* UKF predict step (time update) */
static void UKF_Predict(const float u_gyro[3], float dt)
{
    /* 1. Use static to save Stack */
    static float sigma[UKF_NSIGMA][UKF_NX];
    static float sigma_prop[UKF_NSIGMA][UKF_NX];

    /* 2. Safety Reset: If math blows up, reset P and return */
    if (UKF_BuildSigmaPoints(sigma) != 0) {
        for (uint8_t r = 0; r < UKF_NX; r++) {
            for (uint8_t c = 0; c < UKF_NX; c++) ukf_P[r][c] = (r==c)? 0.1f : 0.0f;
        }
        return;
    }

    /* Propagate sigma points */
    for (uint8_t i = 0; i < UKF_NSIGMA; i++) {
        UKF_ProcessModel(sigma[i], sigma_prop[i], u_gyro, dt);
    }

    /* Align propagated sigma-point quaternions to a common reference
       so q and -q don't cancel when we take the mean. */
    float q_ref[4] = { sigma_prop[0][0], sigma_prop[0][1],
                       sigma_prop[0][2], sigma_prop[0][3] };
    for (uint8_t i = 1; i < UKF_NSIGMA; i++) {
        UKF_AlignQuatToRef(q_ref, &sigma_prop[i][0]);
    }


    /* Predicted mean */
    float x_pred[UKF_NX] = {0};
    for (uint8_t i = 0; i < UKF_NSIGMA; i++) {
        for (uint8_t j = 0; j < UKF_NX; j++) {
            x_pred[j] += ukf_Wm[i] * sigma_prop[i][j];
        }
    }
    UKF_NormalizeQuat(&x_pred[0]);

    /* Predicted covariance */
    static float P_pred[UKF_NX][UKF_NX];
    memset(P_pred, 0, sizeof(P_pred)); // Clear static array

    float dx[UKF_NX]; // <--- WAS MISSING IN YOUR CODE

    for (uint8_t i = 0; i < UKF_NSIGMA; i++) {
        for (uint8_t j = 0; j < UKF_NX; j++) {
            dx[j] = sigma_prop[i][j] - x_pred[j];
        }
        /* Accumulate covariance: P = sum(Wc * dx * dx') */
        for (uint8_t r = 0; r < UKF_NX; r++) {
            for (uint8_t c = 0; c < UKF_NX; c++) {
                P_pred[r][c] += ukf_Wc[i] * dx[r] * dx[c];
            }
        }
    }

    /* Add process noise Q */
    for (uint8_t r = 0; r < UKF_NX; r++) {
        for (uint8_t c = 0; c < UKF_NX; c++) {
            P_pred[r][c] += ukf_Q[r][c];
        }
    }

    /* Commit */
    for (uint8_t j = 0; j < UKF_NX; j++) {
        ukf_x[j] = x_pred[j];
        for (uint8_t k = 0; k < UKF_NX; k++) {
            ukf_P[j][k] = P_pred[j][k];
        }
    }
}

/* Measurement model: accelerometer -> gravity direction in body frame */
static void UKF_MeasModel_Accel(const float *x, float z_out[3])
{
    float q[4] = { x[0], x[1], x[2], x[3] };
    float g_body[3];
    UKF_RotateVector(q, ukf_g_ref_I, g_body);

    /* normalize to unit vector */
    float n = sqrtf(g_body[0]*g_body[0] +
                    g_body[1]*g_body[1] +
                    g_body[2]*g_body[2]);
    if (n > 1e-6f) {
        z_out[0] = g_body[0] / n;
        z_out[1] = g_body[1] / n;
        z_out[2] = g_body[2] / n;
    } else {
        z_out[0] = 0.0f;
        z_out[1] = 0.0f;
        z_out[2] = 1.0f;
    }
}

/* Measurement model: magnetometer -> magnetic field in body frame */
static void UKF_MeasModel_Mag(const float *x, float z_out[3])
{
    float q[4] = { x[0], x[1], x[2], x[3] };
    float m_body[3];
    UKF_RotateVector(q, ukf_m_ref_I, m_body);

    /* normalize to unit vector */
    float n = sqrtf(m_body[0]*m_body[0] +
                    m_body[1]*m_body[1] +
                    m_body[2]*m_body[2]);
    if (n > 1e-6f) {
        z_out[0] = m_body[0] / n;
        z_out[1] = m_body[1] / n;
        z_out[2] = m_body[2] / n;
    } else {
        z_out[0] = 1.0f;
        z_out[1] = 0.0f;
        z_out[2] = 0.0f;
    }
}

/* Generic 3D UKF measurement update (accel or mag) */
static void UKF_Update3(const float z_meas[3],
                        void (*h_func)(const float *x, float z_out[3]),
                        float R[3][3])
{
    /* 1. Use static to prevent Stack Overflow */
    static float sigma[UKF_NSIGMA][UKF_NX];
    static float sigma_z[UKF_NSIGMA][3];

    /* 2. Safety Reset */
    if (UKF_BuildSigmaPoints(sigma) != 0) {
        for (uint8_t r = 0; r < UKF_NX; r++) {
            for (uint8_t c = 0; c < UKF_NX; c++) ukf_P[r][c] = (r==c)? 0.1f : 0.0f;
        }
        return;
    }

    /* Align sigma-point quaternions with current mean quaternion ukf_x
       to avoid huge dx from q vs -q in the covariance. */
    for (uint8_t i = 0; i < UKF_NSIGMA; i++) {
        UKF_AlignQuatToRef(&ukf_x[0], &sigma[i][0]);
    }


    /* Propagate through measurement model */
    for (uint8_t i = 0; i < UKF_NSIGMA; i++) {
        h_func(sigma[i], sigma_z[i]);
    }

    /* Predicted measurement mean */
    float z_pred[3] = {0};
    for (uint8_t i = 0; i < UKF_NSIGMA; i++) {
        for (uint8_t k = 0; k < 3; k++) {
            z_pred[k] += ukf_Wm[i] * sigma_z[i][k];
        }
    }

    /* Covariances */
    static float Pz[3][3];
    memset(Pz, 0, sizeof(Pz));

    static float Pxz[UKF_NX][3];
    memset(Pxz, 0, sizeof(Pxz));

    for (uint8_t i = 0; i < UKF_NSIGMA; i++) {
        float dz[3];
        float dx[UKF_NX];
        for (uint8_t k = 0; k < 3; k++) {
            dz[k] = sigma_z[i][k] - z_pred[k];
        }
        for (uint8_t j = 0; j < UKF_NX; j++) {
            dx[j] = sigma[i][j] - ukf_x[j];
        }

        for (uint8_t r = 0; r < 3; r++) {
            for (uint8_t c = 0; c < 3; c++) {
                Pz[r][c] += ukf_Wc[i] * dz[r] * dz[c];
            }
        }
        for (uint8_t r = 0; r < UKF_NX; r++) {
            for (uint8_t c = 0; c < 3; c++) {
                Pxz[r][c] += ukf_Wc[i] * dx[r] * dz[c];
            }
        }
    }

    /* Add measurement noise */
    for (uint8_t r = 0; r < 3; r++) {
        for (uint8_t c = 0; c < 3; c++) {
            Pz[r][c] += R[r][c];
        }
    }

    /* Invert Pz */
    float Pz_inv[3][3];
    if (UKF_Inv3(Pz, Pz_inv) != 0) return;

    /* Kalman Gain K = Pxz * Pz_inv */
    static float K[UKF_NX][3]; // Use static
    for (uint8_t r = 0; r < UKF_NX; r++) {
        for (uint8_t c = 0; c < 3; c++) {
            float sum = 0.0f;
            for (uint8_t k = 0; k < 3; k++) {
                sum += Pxz[r][k] * Pz_inv[k][c];
            }
            K[r][c] = sum;
        }
    }

    /* Update State */
    float innov[3];
    for (uint8_t k = 0; k < 3; k++) innov[k] = z_meas[k] - z_pred[k];

    float x_new[UKF_NX];
    for (uint8_t r = 0; r < UKF_NX; r++) {
        float sum = 0.0f;
        for (uint8_t c = 0; c < 3; c++) sum += K[r][c] * innov[c];
        x_new[r] = ukf_x[r] + sum;
    }
    UKF_NormalizeQuat(&x_new[0]);

    /* Update Covariance: P_new = P - K * Pz * K^T */
    /* First, calculate K * Pz (stored in KPz) */
    static float KPz[UKF_NX][3]; // <--- WAS UNDECLARED IN YOUR CODE
    for (uint8_t r = 0; r < UKF_NX; r++) {
        for (uint8_t c = 0; c < 3; c++) {
            float sum = 0.0f;
            for (uint8_t k = 0; k < 3; k++) {
                sum += K[r][k] * Pz[k][c];
            }
            KPz[r][c] = sum;
        }
    }

    /* P_new = P - KPz * K^T */
    static float P_new[UKF_NX][UKF_NX]; // Static
    for (uint8_t r = 0; r < UKF_NX; r++) {
        for (uint8_t c = 0; c < UKF_NX; c++) {
            float sum_k_kt = 0.0f;
            for (uint8_t k = 0; k < 3; k++) {
                sum_k_kt += KPz[r][k] * K[c][k];
            }
            P_new[r][c] = ukf_P[r][c] - sum_k_kt;
        }
    }

    /* Commit */
    for (uint8_t r = 0; r < UKF_NX; r++) {
        ukf_x[r] = x_new[r];
        for (uint8_t c = 0; c < UKF_NX; c++) {
            ukf_P[r][c] = P_new[r][c];
        }
    }
}

/* Convenience wrappers */
static void UKF_UpdateAccel(const float z_acc[3])
{
    UKF_Update3(z_acc, UKF_MeasModel_Accel, ukf_R_acc);
}

static void UKF_UpdateMag(const float z_mag[3])
{
    UKF_Update3(z_mag, UKF_MeasModel_Mag, ukf_R_mag);
}

/* UKF initialization: state, P, Q, R, weights */
static void UKF_Init(void)
{
    /* State: [ q0 q1 q2 q3  bx by bz ]^T */
    for (int i = 0; i < UKF_NX; i++) {
        ukf_x[i] = 0.0f;
        for (int j = 0; j < UKF_NX; j++) {
            ukf_P[i][j] = 0.0f;
            ukf_Q[i][j] = 0.0f;
        }
    }
    ukf_x[0] = 1.0f;  // identity quaternion

    /* Slightly larger covariance so filter is not over-confident */
    const float p_q0 = 1e-3f;
    const float p_q  = 1e-3f;
    const float p_b  = 1e-2f;

    ukf_P[0][0] = p_q0;
    ukf_P[1][1] = p_q;
    ukf_P[2][2] = p_q;
    ukf_P[3][3] = p_q;
    ukf_P[4][4] = p_b;
    ukf_P[5][5] = p_b;
    ukf_P[6][6] = p_b;

    /* Process noise: allow attitude and bias to move a bit more */
    const float q_q = 5e-6f;   // was ~1e-6
    const float q_b = 5e-5f;   // was 1e-5 or smaller

    for (int i = 0; i < 4; i++) {
        ukf_Q[i][i] = q_q;
    }
    for (int i = 4; i < 7; i++) {
        ukf_Q[i][i] = q_b;
    }

    /* Measurement noise: trust sensors more than before */
    for (int i = 0; i < 3; i++) {
        ukf_R_acc[i][i] = 1e-2f;   // was 2e-2
        ukf_R_mag[i][i] = 1.5e-2f; // was 3e-2 or larger
    }

    /* Scaled UKF parameters (Wan & van der Merwe) */
    const float alpha = 1e-1f;   // you already use 0.1 → OK
    const float beta  = 2.0f;
    const float kappa = 0.0f;

    float alpha2 = alpha * alpha;
    ukf_lambda = alpha2 * (UKF_NX + kappa) - UKF_NX;
    ukf_gamma  = sqrtf(UKF_NX + ukf_lambda);

    const float Wm0 = ukf_lambda / (UKF_NX + ukf_lambda);
    const float Wc0 = Wm0 + (1.0f - alpha2 + beta);
    const float Wi  = 0.5f / (UKF_NX + ukf_lambda);

    ukf_Wm[0] = Wm0;
    ukf_Wc[0] = Wc0;
    for (int i = 1; i < UKF_NSIGMA; i++) {
        ukf_Wm[i] = Wi;
        ukf_Wc[i] = Wi;
    }

    UKF_NormalizeQuat(ukf_x);
}


/* Axis mapping: chip -> body.
   For now body frame = BMI160 IC axes, so this is identity.
   If later you find X/Y/Z are flipped on your board, you ONLY change these. */
static void Map_BMI_to_body(const float v_in[3], float v_out[3])
{
    /* Default: body X=chip X, body Y=chip Y, body Z=chip Z */
    v_out[0] =  v_in[0];  // X
    v_out[1] =  v_in[1];  // Y
    v_out[2] =  v_in[2];  // Z

    /* Example if your board is rotated:
       v_out[0] =  v_in[1];   // body X = chip Y
       v_out[1] = -v_in[0];   // body Y = -chip X
       v_out[2] =  v_in[2];   // body Z = chip Z
    */
}

/* Axis mapping: QMC chip -> BMI160/body frame.
   Start with identity; if yaw feels mirrored or 90° off, fix it HERE. */
static void Map_QMC_to_body(const float v_in[3], float v_out[3])
{
    /* Default: mag X=chip X, mag Y=chip Y, mag Z=chip Z */
    v_out[0] =  v_in[0];
    v_out[1] =  v_in[1];
    v_out[2] =  v_in[2];

    /* Example (if QMC board is rotated 90° clockwise around Z):
       v_out[0] =  v_in[1];
       v_out[1] = -v_in[0];
       v_out[2] =  v_in[2];
    */
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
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
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
