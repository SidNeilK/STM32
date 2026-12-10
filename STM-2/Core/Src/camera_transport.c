#include "main.h"
#include "ArduCAM.h"
#include "i2c.h"
#include "spi.h"
#include "usart.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

static uint8_t cameraBuffer[BUFFER_MAX_SIZE];
static const uint8_t spiDummyTx[128] = {0U};

uint8_t *picbuf = NULL;
volatile bool receive_OK = false;
volatile uint32_t sendlen = 0U;
volatile uint32_t jpeglen = 0U;

HAL_StatusTypeDef SPI1_TransferByte(uint8_t txData, uint8_t *rxData)
{
  if (rxData == NULL)
  {
    return HAL_ERROR;
  }

  return HAL_SPI_TransmitReceive(&hspi1, &txData, rxData, 1U, 100U);
}

bool DMA1_RX(uint8_t *buffer, uint32_t dataLength)
{
  uint32_t offset = 0U;

  if (buffer == NULL || dataLength == 0U || dataLength > BUFFER_MAX_SIZE)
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

  while (offset < dataLength)
  {
    uint16_t chunkLength = (uint16_t)(dataLength - offset);
    if (chunkLength > sizeof(spiDummyTx))
    {
      chunkLength = sizeof(spiDummyTx);
    }

    if (HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)spiDummyTx,
                                &buffer[offset], chunkLength, 100U) != HAL_OK)
    {
      CS_HIGH();
      return false;
    }
    offset += chunkLength;
  }

  CS_HIGH();
  return true;
}

bool SendImageToESP(const uint8_t *buffer, uint32_t dataLength)
{
  static const uint8_t imageHeader[3] = {'I', 'M', 'G'};
  uint32_t timeout;

  if (buffer == NULL || dataLength == 0U || dataLength > UINT16_MAX ||
      huart4.Init.BaudRate == 0U)
  {
    return false;
  }

  timeout = 1000U +
            (dataLength * 10000U) / huart4.Init.BaudRate;
  if (HAL_UART_Transmit(&huart4, (uint8_t *)imageHeader,
                        sizeof(imageHeader), 1000U) != HAL_OK)
  {
    return false;
  }

  return HAL_UART_Transmit(&huart4, (uint8_t *)buffer,
                           (uint16_t)dataLength, timeout) == HAL_OK;
}

CameraCaptureStatus_t SingleCapTransfer(void)
{
  uint32_t startTick;
  uint32_t fifoLength;
  uint8_t testRegister;
  uint8_t sensorIdHigh = 0U;
  uint8_t sensorIdLow = 0U;

  ArduCAM_ClearSPIError();
  write_reg(ARDUCHIP_TEST1, 0x55U);
  testRegister = read_reg(ARDUCHIP_TEST1);
  if (ArduCAM_HasSPIError() != 0U)
  {
    return CAMERA_CAPTURE_SPI_TRANSFER_FAILED;
  }
  if (testRegister != 0x55U)
  {
    return CAMERA_CAPTURE_CONTROLLER_NOT_RESPONDING;
  }

  if (rdSensorReg8_8(OV2640_CHIPID_HIGH, &sensorIdHigh) != 0U ||
      rdSensorReg8_8(OV2640_CHIPID_LOW, &sensorIdLow) != 0U ||
      sensorIdHigh != 0x26U ||
      (sensorIdLow != 0x41U && sensorIdLow != 0x42U))
  {
    return CAMERA_CAPTURE_SENSOR_NOT_RESPONDING;
  }

  flush_fifo();
  start_capture();
  if (ArduCAM_HasSPIError() != 0U)
  {
    return CAMERA_CAPTURE_SPI_TRANSFER_FAILED;
  }

  startTick = HAL_GetTick();
  while (get_bit(ARDUCHIP_TRIG, CAP_DONE_MASK) == 0U)
  {
    if (ArduCAM_HasSPIError() != 0U)
    {
      return CAMERA_CAPTURE_SPI_TRANSFER_FAILED;
    }
    if ((HAL_GetTick() - startTick) >= 5000U)
    {
      return CAMERA_CAPTURE_TIMEOUT;
    }
    HAL_Delay(1U);
  }

  fifoLength = read_fifo_length();
  if (ArduCAM_HasSPIError() != 0U)
  {
    return CAMERA_CAPTURE_SPI_TRANSFER_FAILED;
  }
  if (fifoLength < 4U)
  {
    return CAMERA_CAPTURE_INVALID_FIFO_LENGTH;
  }

  sendlen = fifoLength < BUFFER_MAX_SIZE ? fifoLength : BUFFER_MAX_SIZE;
  picbuf = cameraBuffer;
  jpeglen = 0U;
  receive_OK = false;

  if (!DMA1_RX(cameraBuffer, sendlen))
  {
    return CAMERA_CAPTURE_DMA_START_FAILED;
  }

  receive_OK = true;
  return CAMERA_CAPTURE_OK;
}
