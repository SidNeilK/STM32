/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    spi.c
  * @brief   This file provides code for the configuration
  *          of the SPI instances.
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
#include "spi.h"

/* USER CODE BEGIN 0 */
#include "ArduCAM.h"
#include "usart.h"
#include "rtos_sync.h"

/* USER CODE END 0 */

DMA_HandleTypeDef hdma_spi1_tx;

/* USER CODE BEGIN 1 */

uint8_t *picbuf = NULL;
volatile bool receive_OK = false;
volatile uint32_t sendlen = 0U;
volatile uint32_t jpeglen = 0U;
volatile CameraCaptureStage_t cameraCaptureStage = CAMERA_STAGE_IDLE;
volatile uint8_t cameraTestRegister = 0U;
volatile uint8_t spiDmaSignalError = 0U;
static volatile uint8_t uartTxSignalError = 0U;
static uint8_t buf1[BUFFER_MAX_SIZE];
static uint8_t spiDummyTx[BUFFER_MAX_SIZE];

HAL_StatusTypeDef SPI1_TransferByte(uint8_t txData, uint8_t *rxData)
{
  if (rxData == NULL)
  {
    return HAL_ERROR;
  }

  return HAL_SPI_TransmitReceive(&hspi1, &txData, rxData, 1U,
                                 HAL_MAX_DELAY);
}

bool DMA1_RX(uint8_t *buffer, uint32_t length)
{
  if (buffer == NULL || length == 0U)
  {
    return false;
  }

  CS_LOW();
  set_fifo_burst();
  if (ArduCAM_HasSPIError() != 0U)
  {
    CS_HIGH();
    return false;
  }
  if (HAL_SPI_TransmitReceive_DMA(&hspi1, spiDummyTx, buffer, length) != HAL_OK)
  {
    CS_HIGH();
    return false;
  }
  return true;
}

bool SendImageToESP(const uint8_t *buffer, uint32_t length)
{
  static const uint8_t imageHeader[3] = {'I', 'M', 'G'};
  uint32_t timeout;
  osStatus_t staleSignal;

  if (buffer == NULL || length == 0U || length > UINT16_MAX)
  {
    return false;
  }

  staleSignal = osSemaphoreAcquire(UartTxDoneSemHandle, 0U);
  if (staleSignal != osOK && staleSignal != osErrorResource)
  {
    return false;
  }
  uartTxSignalError = 0U;
  if (HAL_UART_Transmit_IT(&huart4, (uint8_t *)imageHeader,
                           sizeof(imageHeader)) != HAL_OK)
  {
    return false;
  }
  if (osSemaphoreAcquire(UartTxDoneSemHandle, 1000U) != osOK ||
      uartTxSignalError != 0U)
  {
    (void)HAL_UART_AbortTransmit(&huart4);
    return false;
  }
  uartTxSignalError = 0U;
  if (HAL_UART_Transmit_IT(&huart4, (uint8_t *)buffer,
                           (uint16_t)length) != HAL_OK)
  {
    return false;
  }
  timeout = 1000U + (length * 10000U) / huart4.Init.BaudRate;
  if (osSemaphoreAcquire(UartTxDoneSemHandle, timeout) != osOK ||
      uartTxSignalError != 0U)
  {
    (void)HAL_UART_AbortTransmit(&huart4);
    return false;
  }
  return true;
}

CameraCaptureStatus_t SingleCapTransfer(void)
{
  uint32_t length;
  uint32_t startTick;
  uint8_t testRegister;
  uint8_t sensorIdHigh = 0U;
  uint8_t sensorIdLow = 0U;
  uint8_t sensorIdHighStatus;
  uint8_t sensorIdLowStatus;

  cameraCaptureStage = CAMERA_STAGE_CONTROLLER_CHECK;
  ArduCAM_ClearSPIError();
  cameraTestRegister = 0U;
  write_reg(ARDUCHIP_TEST1, 0x55U);
  testRegister = read_reg(ARDUCHIP_TEST1);
  cameraTestRegister = testRegister;
  if (ArduCAM_HasSPIError() != 0U)
  {
    return CAMERA_CAPTURE_SPI_TRANSFER_FAILED;
  }
  if (testRegister != 0x55U)
  {
    return CAMERA_CAPTURE_CONTROLLER_NOT_RESPONDING;
  }

  cameraCaptureStage = CAMERA_STAGE_SENSOR_CHECK;
  /* The ArduCAM sensor helpers acquire the I2C mutex themselves. */
  (void)wrSensorReg8_8(0xFFU, 0x01U); /* select sensor bank 1 */
  sensorIdHighStatus = rdSensorReg8_8(OV2640_CHIPID_HIGH, &sensorIdHigh);
  sensorIdLowStatus = rdSensorReg8_8(OV2640_CHIPID_LOW, &sensorIdLow);
  if (sensorIdHighStatus != 0U || sensorIdLowStatus != 0U ||
      sensorIdHigh != 0x26U ||
      (sensorIdLow != 0x41U && sensorIdLow != 0x42U))
  {
    return CAMERA_CAPTURE_SENSOR_NOT_RESPONDING;
  }

  cameraCaptureStage = CAMERA_STAGE_WAIT_CAPTURE;
  flush_fifo();
  start_capture();
  if (ArduCAM_HasSPIError() != 0U)
  {
    return CAMERA_CAPTURE_SPI_TRANSFER_FAILED;
  }
  startTick = HAL_GetTick();
  for (;;)
  {
    if (get_bit(ARDUCHIP_TRIG, CAP_DONE_MASK) != 0U)
    {
      break;
    }
    if (ArduCAM_HasSPIError() != 0U)
    {
      return CAMERA_CAPTURE_SPI_TRANSFER_FAILED;
    }
    if ((HAL_GetTick() - startTick) >= 5000U)
    {
      return CAMERA_CAPTURE_TIMEOUT;
    }
    osDelay(1U);
  }

  cameraCaptureStage = CAMERA_STAGE_READ_FIFO_LENGTH;
  length = read_fifo_length();
  if (ArduCAM_HasSPIError() != 0U)
  {
    return CAMERA_CAPTURE_SPI_TRANSFER_FAILED;
  }
  if (length < 4U)
  {
    return CAMERA_CAPTURE_INVALID_FIFO_LENGTH;
  }

  sendlen = length < BUFFER_MAX_SIZE ? length : BUFFER_MAX_SIZE;
  picbuf = buf1;
  receive_OK = false;
  jpeglen = 0U;
  spiDmaSignalError = 0U;
  cameraCaptureStage = CAMERA_STAGE_START_DMA;
  if (!DMA1_RX(buf1, sendlen))
  {
    return CAMERA_CAPTURE_DMA_START_FAILED;
  }
  cameraCaptureStage = CAMERA_STAGE_DMA_ACTIVE;
  return CAMERA_CAPTURE_OK;
}

static void CameraDmaComplete(SPI_HandleTypeDef *spiHandle)
{
  if (spiHandle == &hspi1)
  {
    CS_HIGH();
    cameraCaptureStage = CAMERA_STAGE_DMA_COMPLETE;
    /* DMA1 channel 3 (TX) has no NVIC enable, so release it here */
    if (spiHandle->hdmatx != NULL &&
        spiHandle->hdmatx->State == HAL_DMA_STATE_BUSY)
    {
      (void)HAL_DMA_Abort(spiHandle->hdmatx);
    }
    if (osSemaphoreRelease(SpiDmaDoneSemHandle) != osOK)
    {
      spiDmaSignalError = 1U;
    }
  }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *spiHandle)
{
  CameraDmaComplete(spiHandle);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uartHandle)
{
  if (uartHandle == &huart4)
  {
    if (osSemaphoreRelease(UartTxDoneSemHandle) != osOK)
    {
      uartTxSignalError = 1U;
    }
  }
}

/* USER CODE END 1 */
