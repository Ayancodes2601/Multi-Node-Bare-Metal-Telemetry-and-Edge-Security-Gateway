/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : STM32F103C8T6 Bidirectional Telemetry & Tamper Node (Day 3)
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "adc.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
/* USER CODE END Includes */

/* USER CODE BEGIN PTD */
typedef struct __attribute__((packed)) {
    uint8_t  sof1;          // 0xAA
    uint8_t  sof2;          // 0x55
    uint8_t  msg_type;      // 0x01 = Telemetry, 0x02 = Tamper Alert
    uint8_t  payload_len;   // 20 bytes
    uint32_t timestamp_ms;
    int16_t  accel[3];      // X, Y, Z
    int16_t  gyro[3];       // X, Y, Z
    uint16_t pot[2];        // ADC1_IN0, ADC1_IN1 via DMA
    uint16_t crc16;         // CRC-16/MODBUS over bytes [0..23]
} TelemetryFrame_t;

typedef struct __attribute__((packed)) {
    uint8_t  sof1;          // 0xAA
    uint8_t  sof2;          // 0x55
    uint8_t  msg_type;      // 0x10 = CMD, 0x11 = ACK/NACK
    uint8_t  code;          // Command ID (in CMD) or 0x06 ACK / 0x15 NACK
    uint16_t param;         // Parameter (in CMD) or echoed Command ID (in ACK)
    uint16_t crc16;         // CRC-16/MODBUS over bytes [0..5]
} ControlFrame_t;
/* USER CODE END PTD */

/* USER CODE BEGIN PD */
#define MPU6050_PWR_MGMT_1  0x6B
#define MPU6050_SMPLRT_DIV  0x19
#define MPU6050_CONFIG      0x1A
#define MPU6050_GYRO_CFG    0x1B
#define MPU6050_ACCEL_CFG   0x1C
#define MPU6050_ACCEL_XOUT  0x3B

#define FRAME_SOF_1         0xAA
#define FRAME_SOF_2         0x55
#define FRAME_TYPE_TELEM    0x01
#define FRAME_TYPE_ALERT    0x02
#define FRAME_TYPE_CMD      0x10
#define FRAME_TYPE_ACK      0x11

#define CMD_SET_RATE        0x01
#define CMD_SET_ARM         0x02
#define CMD_CALIBRATE       0x03

#define STATUS_ACK          0x06
#define STATUS_NACK         0x15

#define TAMPER_ACCEL_THRESH 8192  // ~0.5g shock delta at +/-2g (16384 LSB/g)
/* USER CODE END PD */

/* USER CODE BEGIN PV */
volatile uint16_t adc_dma_buf[2] = {0};
volatile uint8_t  sample_ready_flag = 0;
volatile uint8_t  imu_online = 0;
volatile uint8_t  mpu6050_active_addr = (0x68 << 1);

volatile uint8_t  system_armed = 1;
volatile uint8_t  rate_divider = 1;      // 1 = 100Hz, 2 = 50Hz, 10 = 10Hz
volatile uint8_t  cal_requested = 0;
volatile uint32_t cmd_rx_count = 0;

static uint8_t    uart_rx_byte = 0;
static uint8_t    cmd_buf[sizeof(ControlFrame_t)];
static uint8_t    cmd_idx = 0;
static volatile uint8_t cmd_pending = 0;

static int16_t    accel_baseline[3] = {0, 0, 16384};
static int16_t    gyro_bias[3]      = {0, 0, 0};

TelemetryFrame_t  tx_frame;
/* USER CODE END PV */

void SystemClock_Config(void);

/* USER CODE BEGIN PFP */
static uint16_t crc16_compute(const uint8_t *data, uint16_t len);
static HAL_StatusTypeDef mpu6050_init(void);
static void mpu6050_read_burst(int16_t accel[3], int16_t gyro[3]);
static void mpu6050_calibrate_baseline(void);
static void process_pending_command(void);
static void send_ack(uint8_t status, uint8_t orig_cmd);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */
static uint16_t crc16_compute(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x0001) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
        }
    }
    return crc;
}

static HAL_StatusTypeDef mpu6050_init(void) {
    uint8_t data;

    __HAL_RCC_I2C1_FORCE_RESET();
    HAL_Delay(2);
    __HAL_RCC_I2C1_RELEASE_RESET();
    MX_I2C1_Init();

    if (HAL_I2C_IsDeviceReady(&hi2c1, (0x68 << 1), 2, 50) == HAL_OK) {
        mpu6050_active_addr = (0x68 << 1);
    } else if (HAL_I2C_IsDeviceReady(&hi2c1, (0x69 << 1), 2, 50) == HAL_OK) {
        mpu6050_active_addr = (0x69 << 1);
    } else {
        return HAL_ERROR;
    }

    data = 0x00;
    if (HAL_I2C_Mem_Write(&hi2c1, mpu6050_active_addr, MPU6050_PWR_MGMT_1, 1, &data, 1, 50) != HAL_OK) {
        return HAL_ERROR;
    }

    data = 0x03;
    HAL_I2C_Mem_Write(&hi2c1, mpu6050_active_addr, MPU6050_CONFIG, 1, &data, 1, 50);
    data = 0x09;
    HAL_I2C_Mem_Write(&hi2c1, mpu6050_active_addr, MPU6050_SMPLRT_DIV, 1, &data, 1, 50);

    data = 0x00;
    HAL_I2C_Mem_Write(&hi2c1, mpu6050_active_addr, MPU6050_ACCEL_CFG, 1, &data, 1, 50);
    HAL_I2C_Mem_Write(&hi2c1, mpu6050_active_addr, MPU6050_GYRO_CFG, 1, &data, 1, 50);

    return HAL_OK;
}

static void mpu6050_read_burst(int16_t accel[3], int16_t gyro[3]) {
    uint8_t raw[14] = {0};
    if (!imu_online) {
        return;
    }
    if (HAL_I2C_Mem_Read(&hi2c1, mpu6050_active_addr, MPU6050_ACCEL_XOUT, 1, raw, 14, 20) == HAL_OK) {
        accel[0] = (int16_t)((raw[0] << 8) | raw[1]);
        accel[1] = (int16_t)((raw[2] << 8) | raw[3]);
        accel[2] = (int16_t)((raw[4] << 8) | raw[5]);
        gyro[0]  = (int16_t)((raw[8] << 8) | raw[9])   - gyro_bias[0];
        gyro[1]  = (int16_t)((raw[10] << 8) | raw[11]) - gyro_bias[1];
        gyro[2]  = (int16_t)((raw[12] << 8) | raw[13]) - gyro_bias[2];
    }
}

static void mpu6050_calibrate_baseline(void) {
    if (!imu_online) {
        return;
    }
    int32_t acc_sum[3] = {0}, gyr_sum[3] = {0};
    int16_t a[3], g[3];
    gyro_bias[0] = gyro_bias[1] = gyro_bias[2] = 0;

    for (uint8_t i = 0; i < 32; i++) {
        mpu6050_read_burst(a, g);
        for (uint8_t axis = 0; axis < 3; axis++) {
            acc_sum[axis] += a[axis];
            gyr_sum[axis] += g[axis];
        }
        HAL_Delay(5);
    }
    for (uint8_t axis = 0; axis < 3; axis++) {
        accel_baseline[axis] = (int16_t)(acc_sum[axis] / 32);
        gyro_bias[axis]      = (int16_t)(gyr_sum[axis] / 32);
    }
}

static void send_ack(uint8_t status, uint8_t orig_cmd) {
    ControlFrame_t ack;
    ack.sof1     = FRAME_SOF_1;
    ack.sof2     = FRAME_SOF_2;
    ack.msg_type = FRAME_TYPE_ACK;
    ack.code     = status;
    ack.param    = orig_cmd;
    ack.crc16    = crc16_compute((uint8_t *)&ack, sizeof(ControlFrame_t) - 2);
    HAL_UART_Transmit(&huart1, (uint8_t *)&ack, sizeof(ControlFrame_t), 20);
}

static void process_pending_command(void) {
    if (!cmd_pending) {
        return;
    }
    ControlFrame_t rx_cmd;
    memcpy(&rx_cmd, cmd_buf, sizeof(ControlFrame_t));
    cmd_pending = 0;

    uint16_t calc_crc = crc16_compute((uint8_t *)&rx_cmd, sizeof(ControlFrame_t) - 2);
    if (calc_crc != rx_cmd.crc16 || rx_cmd.msg_type != FRAME_TYPE_CMD) {
        send_ack(STATUS_NACK, rx_cmd.code);
        return;
    }

    cmd_rx_count++;
    switch (rx_cmd.code) {
        case CMD_SET_RATE:
            if (rx_cmd.param == 100)      rate_divider = 1;
            else if (rx_cmd.param == 50)  rate_divider = 2;
            else if (rx_cmd.param == 10)  rate_divider = 10;
            else {
                send_ack(STATUS_NACK, rx_cmd.code);
                return;
            }
            send_ack(STATUS_ACK, rx_cmd.code);
            break;

        case CMD_SET_ARM:
            system_armed = (rx_cmd.param != 0) ? 1 : 0;
            // Blue Pill PC13 LED is active-low (RESET = ON when armed)
            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, system_armed ? GPIO_PIN_RESET : GPIO_PIN_SET);
            send_ack(STATUS_ACK, rx_cmd.code);
            break;

        case CMD_CALIBRATE:
            cal_requested = 1;
            send_ack(STATUS_ACK, rx_cmd.code);
            break;

        default:
            send_ack(STATUS_NACK, rx_cmd.code);
            break;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        if (!cmd_pending) {
            if (cmd_idx == 0) {
                if (uart_rx_byte == FRAME_SOF_1) {
                    cmd_buf[cmd_idx++] = uart_rx_byte;
                }
            } else if (cmd_idx == 1) {
                if (uart_rx_byte == FRAME_SOF_2) {
                    cmd_buf[cmd_idx++] = uart_rx_byte;
                } else {
                    cmd_idx = (uart_rx_byte == FRAME_SOF_1) ? 1 : 0;
                }
            } else {
                cmd_buf[cmd_idx++] = uart_rx_byte;
                if (cmd_idx >= sizeof(ControlFrame_t)) {
                    cmd_pending = 1;
                    cmd_idx = 0;
                }
            }
        }
        HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    static uint8_t tick_div = 0;
    if (htim->Instance == TIM2) {
        tick_div++;
        if (tick_div >= rate_divider) {
            tick_div = 0;
            sample_ready_flag = 1;
        }
    }
}
/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();

  /* USER CODE BEGIN 2 */
  HAL_ADCEx_Calibration_Start(&hadc1);
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_dma_buf, 2);

  for (uint8_t attempt = 0; attempt < 5; attempt++) {
      if (mpu6050_init() == HAL_OK) {
          imu_online = 1;
          break;
      }
      HAL_Delay(200);
  }

  mpu6050_calibrate_baseline();
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET); // Armed LED ON

  tx_frame.sof1        = FRAME_SOF_1;
  tx_frame.sof2        = FRAME_SOF_2;
  tx_frame.msg_type    = FRAME_TYPE_TELEM;
  tx_frame.payload_len = 20;

  // Arm USART1 1-byte interrupt reception for incoming ESP32 commands
  HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1);
  HAL_TIM_Base_Start_IT(&htim2);
  /* USER CODE END 2 */

  while (1)
  {
    /* USER CODE BEGIN 3 */
    process_pending_command();

    if (cal_requested) {
        cal_requested = 0;
        mpu6050_calibrate_baseline();
    }

    if (sample_ready_flag) {
        sample_ready_flag = 0;

        tx_frame.timestamp_ms = HAL_GetTick();

        int16_t accel_tmp[3] = {0}, gyro_tmp[3] = {0};
        mpu6050_read_burst(accel_tmp, gyro_tmp);
        memcpy(tx_frame.accel, accel_tmp, sizeof(accel_tmp));
        memcpy(tx_frame.gyro,  gyro_tmp,  sizeof(gyro_tmp));

        // Edge Tamper Check: detect >0.5g deviation from resting baseline when armed
        uint8_t tampered = 0;
        if (system_armed && imu_online) {
            for (uint8_t axis = 0; axis < 3; axis++) {
                if (abs((int32_t)accel_tmp[axis] - (int32_t)accel_baseline[axis]) > TAMPER_ACCEL_THRESH) {
                    tampered = 1;
                    break;
                }
            }
        }
        tx_frame.msg_type = tampered ? FRAME_TYPE_ALERT : FRAME_TYPE_TELEM;

        tx_frame.pot[0] = adc_dma_buf[0];
        tx_frame.pot[1] = adc_dma_buf[1];
        tx_frame.crc16  = crc16_compute((uint8_t *)&tx_frame, sizeof(TelemetryFrame_t) - 2);

        HAL_UART_Transmit(&huart1, (uint8_t *)&tx_frame, sizeof(TelemetryFrame_t), 20);
    }
    /* USER CODE END 3 */
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}
