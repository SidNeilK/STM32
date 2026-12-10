/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "rtos_sync.h"
#include "proximity_sensor.h"
#include "ssd1306.h"
#include "ssd1306_fonts.h"
#include "usbd_cdc_if.h"
#include "usb_device.h"
#include "spi.h"
#include "ArduCAM.h"
#include "sram.h"
#include "can.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  uint8_t kind;
  uint8_t detected;
  uint16_t value;
  char text[16];
} DisplayMsg_t;

enum
{
  DISPLAY_MSG_PROXIMITY = 1U,
  DISPLAY_MSG_HELP,
  DISPLAY_MSG_COMMAND
};

#define USB_RX_QUEUE_SIZE 128U
#define USB_COMMAND_SIZE 64U
#define GPS_PACKET_COUNT 2U
#define GPS_TIMEOUT_MS 10000U

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
osMutexId_t I2C1MutexHandle;
osMutexId_t SPI1MutexHandle;
osMutexId_t UsbTxMutexHandle;
osMutexId_t CAN1MutexHandle;
osSemaphoreId_t UsbCmdSemHandle;
osSemaphoreId_t SnapSemHandle;
osSemaphoreId_t SpiDmaDoneSemHandle;
osSemaphoreId_t UartTxDoneSemHandle;
osMessageQueueId_t DisplayQueueHandle;
osMessageQueueId_t UsbRxQueueHandle;

volatile uint8_t vcnl4040Ready = 0U;
static volatile uint8_t vcnl4040InitComplete = 0U;
static volatile uint8_t cameraInitComplete = 0U;
volatile uint8_t proximityDisplayEnabled = 0U;
volatile uint8_t proximityMonitorEnabled = 0U;
extern volatile uint8_t usbCommandSignalError;
volatile UBaseType_t usbTaskStackHighWaterWords = 0U;
volatile UBaseType_t sensorTaskStackHighWaterWords = 0U;
volatile UBaseType_t displayTaskStackHighWaterWords = 0U;
volatile UBaseType_t cameraTaskStackHighWaterWords = 0U;
static char usbCommand[USB_COMMAND_SIZE];
static size_t usbCommandLength = 0U;
static uint8_t usbCommandOverflowed = 0U;

/* USER CODE END Variables */
/* Definitions for USBTask */
osThreadId_t USBTaskHandle;
const osThreadAttr_t USBTask_attributes = {
  .name = "USBTask",
  .stack_size = 384 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for SensorTask */
osThreadId_t SensorTaskHandle;
const osThreadAttr_t SensorTask_attributes = {
  .name = "SensorTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for DisplayTask */
osThreadId_t DisplayTaskHandle;
const osThreadAttr_t DisplayTask_attributes = {
  .name = "DisplayTask",
  .stack_size = 384 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for CameraTask */
osThreadId_t CameraTaskHandle;
const osThreadAttr_t CameraTask_attributes = {
  .name = "CameraTask",
  .stack_size = 384 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void ProcessUsbInput(void);
static void ProcessUsbCommand(void);
static void ProcessSramMemoryCommand(void);
static uint8_t ParseHexValue(const char *text, uint32_t maxValue,
                             uint32_t *value);
static void ReportProximityIfEnabled(void);
static void PostDisplayMessage(const DisplayMsg_t *message);
static uint8_t USB_Send(const char *text);
static uint8_t USB_SendBufferLocked(const uint8_t *buffer, uint16_t length);
static uint8_t USB_SendSnapshotHex(const uint8_t *buffer, uint32_t length);
static void CaptureAndSendSnapshot(void);
static void ReadGpsPackets(void);
static void UpdateTaskStackHighWaterMarks(void);
static const char *CameraStageText(CameraCaptureStage_t stage);

/* USER CODE END FunctionPrototypes */

void StartUSBTask(void *argument);
void StartSensorTask(void *argument);
void StartDisplayTask(void *argument);
void StartCameraTask(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  I2C1MutexHandle = osMutexNew(NULL);
  SPI1MutexHandle = osMutexNew(NULL);
  UsbTxMutexHandle = osMutexNew(NULL);
  CAN1MutexHandle = osMutexNew(NULL);
  if (I2C1MutexHandle == NULL || SPI1MutexHandle == NULL ||
      UsbTxMutexHandle == NULL || CAN1MutexHandle == NULL)
  {
    Error_Handler();
  }
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  UsbCmdSemHandle = osSemaphoreNew(1U, 0U, NULL);
  if (UsbCmdSemHandle == NULL)
  {
    Error_Handler();
  }
  SnapSemHandle = osSemaphoreNew(1U, 0U, NULL);
  if (SnapSemHandle == NULL)
  {
    Error_Handler();
  }
  SpiDmaDoneSemHandle = osSemaphoreNew(1U, 0U, NULL);
  UartTxDoneSemHandle = osSemaphoreNew(1U, 0U, NULL);
  if (SpiDmaDoneSemHandle == NULL || UartTxDoneSemHandle == NULL)
  {
    Error_Handler();
  }
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  DisplayQueueHandle = osMessageQueueNew(4U, sizeof(DisplayMsg_t), NULL);
  UsbRxQueueHandle = osMessageQueueNew(USB_RX_QUEUE_SIZE, sizeof(uint8_t),
                                       NULL);
  if (DisplayQueueHandle == NULL || UsbRxQueueHandle == NULL)
  {
    Error_Handler();
  }
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of USBTask */
  USBTaskHandle = osThreadNew(StartUSBTask, NULL, &USBTask_attributes);

  /* creation of SensorTask */
  SensorTaskHandle = osThreadNew(StartSensorTask, NULL, &SensorTask_attributes);

  /* creation of DisplayTask */
  DisplayTaskHandle = osThreadNew(StartDisplayTask, NULL, &DisplayTask_attributes);

  /* creation of CameraTask */
  CameraTaskHandle = osThreadNew(StartCameraTask, NULL, &CameraTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  if (USBTaskHandle == NULL || SensorTaskHandle == NULL ||
      DisplayTaskHandle == NULL || CameraTaskHandle == NULL)
  {
    Error_Handler();
  }
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartUSBTask */
/**
  * @brief  Function implementing the USBTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartUSBTask */
void StartUSBTask(void *argument)
{
  /* Initialize USB only after the RTOS queues and semaphore exist. */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartUSBTask */
  (void)argument;
  uint32_t lastStackSampleTick = 0U;
  CameraCaptureStage_t lastReportedCameraStage = CAMERA_STAGE_IDLE;
  /* Infinite loop */
  for(;;)
  {
    osStatus_t status = osSemaphoreAcquire(UsbCmdSemHandle, 100U);
    if (usbCommandSignalError != 0U)
    {
      Error_Handler();
    }
    if (status == osOK)
    {
      ProcessUsbInput();
    }
    else if (status == osErrorTimeout)
    {
      ProcessUsbInput();
      ReportProximityIfEnabled();
    }
    else
    {
      Error_Handler();
    }
    if (cameraCaptureStage != lastReportedCameraStage)
    {
      char stageMessage[64];
      int stageLength = snprintf(stageMessage, sizeof(stageMessage),
                                 "Camera stage: %s\r\n",
                                 CameraStageText(cameraCaptureStage));
      if (stageLength > 0 && (size_t)stageLength < sizeof(stageMessage))
      {
        (void)USB_Send(stageMessage);
      }
      lastReportedCameraStage = cameraCaptureStage;
    }
    if (usbRxOverflow != 0U)
    {
      taskENTER_CRITICAL();
      usbRxOverflow = 0U;
      taskEXIT_CRITICAL();
      (void)USB_Send("\r\nUSB input buffer full; some characters were lost.\r\n");
    }
    if ((HAL_GetTick() - lastStackSampleTick) >= 1000U)
    {
      UpdateTaskStackHighWaterMarks();
      lastStackSampleTick = HAL_GetTick();
    }
  }
  /* USER CODE END StartUSBTask */
}

/* USER CODE BEGIN Header_StartSensorTask */
/**
* @brief Function implementing the SensorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSensorTask */
void StartSensorTask(void *argument)
{
  /* USER CODE BEGIN StartSensorTask */
  (void)argument;
  vcnl4040Ready =
    (ProximitySensor_Init() == HAL_OK) ? 1U : 0U;
  vcnl4040InitComplete = 1U;
  uint16_t proximity;
  uint8_t previousDetected = 0xFFU;
  uint32_t lastDisplayTick = 0U;

  /* Infinite loop */
  for(;;)
  {
    uint8_t detected = 0U;

    if (vcnl4040Ready != 0U &&
        ProximitySensor_Read(&proximity) == HAL_OK)
    {
      detected = proximity >= PROXIMITY_SENSOR_DETECTION_LEVEL ? 1U : 0U;

      if (proximityDisplayEnabled != 0U &&
          (detected != previousDetected ||
           (HAL_GetTick() - lastDisplayTick) >= 500U))
      {
        DisplayMsg_t message = {0};
        message.kind = DISPLAY_MSG_PROXIMITY;
        message.detected = detected;
        message.value = proximity;
        osStatus_t queueStatus =
          osMessageQueuePut(DisplayQueueHandle, &message, 0U, 0U);
        if (queueStatus == osOK)
        {
          previousDetected = detected;
          lastDisplayTick = HAL_GetTick();
        }
        else if (queueStatus != osErrorResource)
        {
          Error_Handler();
        }
      }
    }

    osDelay(100U);
  }
  /* USER CODE END StartSensorTask */
}

/* USER CODE BEGIN Header_StartDisplayTask */
/**
* @brief Function implementing the DisplayTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDisplayTask */
void StartDisplayTask(void *argument)
{
  /* USER CODE BEGIN StartDisplayTask */
  DisplayMsg_t message;
  char valueLine[16];
  (void)argument;

  ssd1306_Init();
  ssd1306_Fill(Black);
  ssd1306_SetCursor(0U, 0U);
  ssd1306_WriteString("TYPE COMMAND", Font_7x10, White);
  ssd1306_SetCursor(0U, 16U);
  ssd1306_WriteString("help", Font_7x10, White);
  ssd1306_UpdateScreen();

  /* Infinite loop */
  for(;;)
  {
    if (osMessageQueueGet(DisplayQueueHandle, &message, NULL,
                          osWaitForever) != osOK)
    {
      Error_Handler();
    }

    if (message.kind == DISPLAY_MSG_PROXIMITY)
    {
      ssd1306_Fill(Black);
      ssd1306_SetCursor(0U, 0U);
      ssd1306_WriteString(message.detected != 0U
                            ? "HAND DETECTED" : "NO HAND",
                          Font_7x10, White);
      (void)snprintf(valueLine, sizeof(valueLine), "VALUE: %u",
                     message.value);
      ssd1306_SetCursor(0U, 16U);
      ssd1306_WriteString(valueLine, Font_7x10, White);
      ssd1306_UpdateScreen();
    }
    else if (message.kind == DISPLAY_MSG_HELP)
    {
      ssd1306_Fill(Black);
      ssd1306_SetCursor(0U, 0U);
      ssd1306_WriteString("COMMANDS:", Font_7x10, White);
      ssd1306_SetCursor(0U, 16U);
      ssd1306_WriteString("prox = sensor", Font_7x10, White);
      ssd1306_SetCursor(0U, 28U);
      ssd1306_WriteString("snap = camera", Font_7x10, White);
      ssd1306_UpdateScreen();
    }
    else if (message.kind == DISPLAY_MSG_COMMAND)
    {
      ssd1306_Fill(Black);
      ssd1306_SetCursor(0U, 0U);
      ssd1306_WriteString("CMD:", Font_7x10, White);
      ssd1306_SetCursor(0U, 16U);
      ssd1306_WriteString(message.text, Font_7x10, White);
      ssd1306_UpdateScreen();
    }
  }
  /* USER CODE END StartDisplayTask */
}

/* USER CODE BEGIN Header_StartCameraTask */
/**
* @brief Function implementing the CameraTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCameraTask */
void StartCameraTask(void *argument)
{
  /* USER CODE BEGIN StartCameraTask */
  (void)argument;
  ArduCAM_CS_init();
  set_format(JPEG);
  ArduCAM_ClearSPIError();
  cameraInitComplete = 0U;
  ArduCAM_Init(OV2640);
  OV2640_set_JPEG_size(OV2640_160x120);
  cameraInitComplete = 1U;

  /* Infinite loop */
  for(;;)
  {
    if (osSemaphoreAcquire(SnapSemHandle, osWaitForever) != osOK)
    {
      Error_Handler();
    }
    (void)USB_Send("\r\nStarting camera capture...\r\n");
    CaptureAndSendSnapshot();
  }
  /* USER CODE END StartCameraTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static void PostDisplayMessage(const DisplayMsg_t *message)
{
  osStatus_t status = osMessageQueuePut(DisplayQueueHandle, message, 0U, 0U);
  if (status == osErrorResource)
  {
    (void)USB_Send("\r\nDisplay queue full; update skipped.\r\n");
  }
  else if (status != osOK)
  {
    Error_Handler();
  }
}

static uint8_t USB_Send(const char *text)
{
  static uint8_t txBuffer[APP_TX_DATA_SIZE];
  size_t length;
  uint8_t status;

  if (text == NULL)
  {
    return 0U;
  }

  if (osMutexAcquire(UsbTxMutexHandle, osWaitForever) != osOK)
  {
    Error_Handler();
  }
  length = strlen(text);
  if (length >= sizeof(txBuffer))
  {
    length = sizeof(txBuffer) - 1U;
  }
  memcpy(txBuffer, text, length);
  txBuffer[length] = '\0';
  status = USB_SendBufferLocked(txBuffer, (uint16_t)length);
  if (osMutexRelease(UsbTxMutexHandle) != osOK)
  {
    Error_Handler();
  }
  return status;
}

static uint8_t USB_SendBufferLocked(const uint8_t *buffer, uint16_t length)
{
  uint32_t startTick = HAL_GetTick();
  USBD_CDC_HandleTypeDef *cdcHandle;

  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED ||
      hUsbDeviceFS.pClassData == NULL)
  {
    return 0U;
  }

  while ((HAL_GetTick() - startTick) < 1000U)
  {
    if (CDC_Transmit_FS((uint8_t *)buffer, length) == USBD_OK)
    {
      cdcHandle = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
      while (cdcHandle != NULL && cdcHandle->TxState != 0U &&
             (HAL_GetTick() - startTick) < 2000U)
      {
        osDelay(1U);
      }
      return cdcHandle != NULL && cdcHandle->TxState == 0U;
    }
    osDelay(1U);
  }
  return 0U;
}

static uint8_t USB_SendSnapshotHex(const uint8_t *buffer, uint32_t length)
{
  static const char hexDigits[] = "0123456789ABCDEF";
  uint8_t output[192];
  uint32_t index = 0U;

  while (index < length)
  {
    uint16_t outputLength = 0U;
    while (index < length && outputLength + 2U <= sizeof(output))
    {
      uint8_t value = buffer[index++];
      output[outputLength++] = (uint8_t)hexDigits[value >> 4];
      output[outputLength++] = (uint8_t)hexDigits[value & 0x0FU];
    }
    if (USB_SendBufferLocked(output, outputLength) == 0U)
    {
      return 0U;
    }
  }
  return 1U;
}

static void CaptureAndSendSnapshot(void)
{
  uint8_t jpegFound = 0U;
  uint8_t spiLocked;
  CameraCaptureStatus_t captureStatus;
  uint32_t jpegLength;
  uint32_t cameraFifoLength;
  int formattedLength;
  char response[112];
  uint8_t usbDumpFailed;

  spiLocked = SPI1_LockIfRunning();
  cameraCaptureStage = CAMERA_STAGE_CONTROLLER_CHECK;
  (void)osSemaphoreAcquire(SpiDmaDoneSemHandle, 0U); /* drop stale signal */
  captureStatus = SingleCapTransfer();
  if (captureStatus != CAMERA_CAPTURE_OK)
  {
    cameraCaptureStage = CAMERA_STAGE_FAILED;
    SPI1_UnlockIfRunning(spiLocked);
    switch (captureStatus)
    {
      case CAMERA_CAPTURE_SPI_TRANSFER_FAILED:
        (void)USB_Send("\r\nCamera SPI HAL transfer failed\r\n");
        break;
      case CAMERA_CAPTURE_CONTROLLER_NOT_RESPONDING:
        (void)USB_Send("\r\nArduCAM SPI controller did not respond to TEST1\r\n");
        (void)snprintf(response, sizeof(response),
                       "TEST1 readback=0x%02X expected=0x55; "
                       "SPI_SR=0x%08lX CS=%u\r\n",
                       (unsigned int)cameraTestRegister,
                       (unsigned long)hspi1.Instance->SR,
                       (unsigned int)HAL_GPIO_ReadPin(CS_GPIO_Port, CS_Pin));
        (void)USB_Send(response);
        break;
      case CAMERA_CAPTURE_SENSOR_NOT_RESPONDING:
        (void)USB_Send("\r\nOV2640 did not return chip ID 26/41 or 26/42 over I2C\r\n");
        break;
      case CAMERA_CAPTURE_TIMEOUT:
        (void)USB_Send("\r\nCamera capture timed out waiting for CAP_DONE\r\n");
        break;
      case CAMERA_CAPTURE_INVALID_FIFO_LENGTH:
        (void)USB_Send("\r\nCamera FIFO length is invalid\r\n");
        break;
      case CAMERA_CAPTURE_DMA_START_FAILED:
        (void)USB_Send("\r\nCamera FIFO SPI read failed\r\n");
        break;
      default:
        (void)USB_Send("\r\nUnknown camera capture error\r\n");
        break;
    }
    return;
  }

  if (osSemaphoreAcquire(SpiDmaDoneSemHandle, 1000U) != osOK)
  {
    (void)HAL_SPI_Abort(&hspi1);
    CS_HIGH();
    SPI1_UnlockIfRunning(spiLocked);
    cameraCaptureStage = CAMERA_STAGE_FAILED;
    (void)USB_Send("\r\nCamera DMA read timed out\r\n");
    return;
  }

  cameraCaptureStage = CAMERA_STAGE_READ_FIFO;
  receive_OK = true;
  cameraFifoLength = read_fifo_length();
  if (ArduCAM_HasSPIError() != 0U)
  {
    SPI1_UnlockIfRunning(spiLocked);
    cameraCaptureStage = CAMERA_STAGE_FAILED;
    (void)USB_Send("\r\nCamera SPI HAL transfer failed while reading FIFO length\r\n");
    return;
  }
  SPI1_UnlockIfRunning(spiLocked);

  for (uint32_t end = 2U; end <= sendlen; end++)
  {
    if (picbuf[end - 2U] == 0xFFU && picbuf[end - 1U] == 0xD9U)
    {
      jpeglen = end;
      jpegFound = 1U;
      break;
    }
  }
  if (jpegFound == 0U)
  {
    formattedLength = snprintf(
      response, sizeof(response),
      "\r\nJPEG end marker not found: FIFO=%lu, read=%lu, "
      "head=%02X %02X, tail=%02X %02X\r\n"
      "Raw capture follows as hex:\r\n",
      (unsigned long)cameraFifoLength, (unsigned long)sendlen,
      (unsigned int)picbuf[0U], (unsigned int)picbuf[1U],
      (unsigned int)picbuf[sendlen - 2U],
      (unsigned int)picbuf[sendlen - 1U]);
    if (formattedLength < 0 ||
        (size_t)formattedLength >= sizeof(response))
    {
      Error_Handler();
    }
    if (USB_Send(response) == 0U)
    {
      cameraCaptureStage = CAMERA_STAGE_FAILED;
      receive_OK = false;
      return;
    }
    if (osMutexAcquire(UsbTxMutexHandle, osWaitForever) != osOK)
    {
      Error_Handler();
    }
    usbDumpFailed =
      USB_SendSnapshotHex(picbuf, sendlen) == 0U ||
      USB_SendBufferLocked((const uint8_t *)"\r\n",
                           (uint16_t)strlen("\r\n")) == 0U;
    if (osMutexRelease(UsbTxMutexHandle) != osOK)
    {
      Error_Handler();
    }
    if (usbDumpFailed != 0U)
    {
      cameraCaptureStage = CAMERA_STAGE_FAILED;
      (void)USB_Send("\r\nRaw camera dump failed\r\n");
    }
    receive_OK = false;
    cameraCaptureStage = CAMERA_STAGE_DONE;
    return;
  }

  jpegLength = jpeglen;
  if (jpegLength < 4U || picbuf[0U] != 0xFFU || picbuf[1U] != 0xD8U)
  {
    char markerResponse[80];
    int markerLength = snprintf(markerResponse, sizeof(markerResponse),
                                "\r\nInvalid JPEG start: %02X %02X "
                                "(expected FF D8)\r\n",
                                (unsigned int)picbuf[0U],
                                (unsigned int)picbuf[1U]);
    if (markerLength < 0 ||
        (size_t)markerLength >= sizeof(markerResponse))
    {
      Error_Handler();
    }
    (void)USB_Send(markerResponse);
    cameraCaptureStage = CAMERA_STAGE_FAILED;
    receive_OK = false;
    return;
  }

  formattedLength = snprintf(response, sizeof(response),
                             "\r\nCaptured JPEG: %lu bytes\r\n",
                             (unsigned long)jpegLength);
  if (formattedLength < 0 ||
      (size_t)formattedLength >= sizeof(response))
  {
    Error_Handler();
  }

  if (osMutexAcquire(UsbTxMutexHandle, osWaitForever) != osOK)
  {
    Error_Handler();
  }
  usbDumpFailed =
    USB_SendBufferLocked((const uint8_t *)response,
                         (uint16_t)formattedLength) == 0U ||
    USB_SendSnapshotHex(picbuf, jpegLength) == 0U ||
    USB_SendBufferLocked((const uint8_t *)"\r\n",
                         (uint16_t)strlen("\r\n")) == 0U;
  if (osMutexRelease(UsbTxMutexHandle) != osOK)
  {
    Error_Handler();
  }
  if (usbDumpFailed != 0U)
  {
    cameraCaptureStage = CAMERA_STAGE_FAILED;
    (void)USB_Send("\r\nUSB JPEG dump failed\r\n");
    receive_OK = false;
    return;
  }

  cameraCaptureStage = CAMERA_STAGE_SEND_ESP32;
  if (!SendImageToESP(picbuf, jpegLength))
  {
    cameraCaptureStage = CAMERA_STAGE_FAILED;
    (void)USB_Send("\r\nUART4 image transmission failed\r\n");
    receive_OK = false;
    return;
  }
  cameraCaptureStage = CAMERA_STAGE_DONE;
  if (USB_Send("\r\nJPEG sent to ESP32\r\n") == 0U)
  {
    receive_OK = false;
    return;
  }
  receive_OK = false;
}

static const char *CameraStageText(CameraCaptureStage_t stage)
{
  switch (stage)
  {
    case CAMERA_STAGE_IDLE: return "idle";
    case CAMERA_STAGE_CONTROLLER_CHECK: return "controller check";
    case CAMERA_STAGE_SENSOR_CHECK: return "sensor check";
    case CAMERA_STAGE_WAIT_CAPTURE: return "waiting for capture done";
    case CAMERA_STAGE_READ_FIFO_LENGTH: return "reading FIFO length";
    case CAMERA_STAGE_START_DMA: return "starting SPI DMA";
    case CAMERA_STAGE_DMA_ACTIVE: return "SPI DMA active";
    case CAMERA_STAGE_DMA_COMPLETE: return "SPI DMA complete";
    case CAMERA_STAGE_READ_FIFO: return "reading captured FIFO";
    case CAMERA_STAGE_SEND_ESP32: return "sending JPEG to ESP32";
    case CAMERA_STAGE_DONE: return "done";
    case CAMERA_STAGE_FAILED: return "failed";
    default: return "unknown";
  }
}

static void UpdateTaskStackHighWaterMarks(void)
{
  usbTaskStackHighWaterWords =
    uxTaskGetStackHighWaterMark((TaskHandle_t)USBTaskHandle);
  sensorTaskStackHighWaterWords =
    uxTaskGetStackHighWaterMark((TaskHandle_t)SensorTaskHandle);
  displayTaskStackHighWaterWords =
    uxTaskGetStackHighWaterMark((TaskHandle_t)DisplayTaskHandle);
  cameraTaskStackHighWaterWords =
    uxTaskGetStackHighWaterMark((TaskHandle_t)CameraTaskHandle);
}

static void ProcessUsbInput(void)
{
  uint8_t character;

  while (osMessageQueueGet(UsbRxQueueHandle, &character, NULL, 0U) == osOK)
  {
    if (character == '\r' || character == '\n')
    {
      if (usbCommandOverflowed != 0U)
      {
        (void)USB_Send("Command too long; maximum is 63 characters.\r\n");
      }
      else if (usbCommandLength > 0U)
      {
        usbCommand[usbCommandLength] = '\0';
        ProcessUsbCommand();
      }
      usbCommandLength = 0U;
      usbCommandOverflowed = 0U;
      usbCommand[0] = '\0';
    }
    else if (character == '\b' || character == 0x7FU)
    {
      if (usbCommandLength > 0U && usbCommandOverflowed == 0U)
      {
        usbCommandLength--;
        usbCommand[usbCommandLength] = '\0';
      }
    }
    else if (character >= 32U && character <= 126U &&
             usbCommandOverflowed == 0U)
    {
      if (usbCommandLength < sizeof(usbCommand) - 1U)
      {
        usbCommand[usbCommandLength++] = (char)character;
        usbCommand[usbCommandLength] = '\0';
      }
      else
      {
        usbCommandOverflowed = 1U;
      }
    }
  }
}

static void ProcessUsbCommand(void)
{
  char response[160];
  uint16_t proximity;
  DisplayMsg_t message = {0};

  if (strcmp(usbCommand, "help") == 0)
  {
    proximityDisplayEnabled = 0U;
    proximityMonitorEnabled = 0U;
    message.kind = DISPLAY_MSG_HELP;
    PostDisplayMessage(&message);
    (void)USB_Send("\r\nCommands:\r\n  help - show this message\r\n  proximity (prox) - read VCNL4040\r\n  picture (snap) - capture JPEG and send to ESP32\r\n  ram - check/invert all external SPI SRAM\r\n  mem read <hex address> - inspect SRAM byte\r\n  mem write <hex address> <hex byte> - edit SRAM byte\r\n  gps - read 2 GPS packets over CAN\r\n\r\n");
  }
  else if (strcmp(usbCommand, "prox") == 0 ||
           strcmp(usbCommand, "proximity") == 0)
  {
    if (vcnl4040InitComplete == 0U)
    {
      (void)USB_Send("\r\nProximity sensor is still initializing; retry shortly.\r\n");
      return;
    }
    if (vcnl4040Ready == 0U)
    {
      (void)USB_Send("\r\nVCNL4040 initialization failed; check I2C1 wiring and address\r\n");
      return;
    }
    if (ProximitySensor_Read(&proximity) != HAL_OK)
    {
      (void)USB_Send("\r\nVCNL4040 I2C read failed\r\n");
      return;
    }

    proximityDisplayEnabled = 1U;
    proximityMonitorEnabled = 1U;
    message.kind = DISPLAY_MSG_PROXIMITY;
    message.detected =
      proximity >= PROXIMITY_SENSOR_DETECTION_LEVEL ? 1U : 0U;
    message.value = proximity;
    PostDisplayMessage(&message);
    (void)snprintf(response, sizeof(response),
                   "\r\nProximity: 0x%04X (%u)\r\n",
                   proximity, proximity);
    (void)USB_Send(response);
  }
  else if (strcmp(usbCommand, "snap") == 0 ||
           strcmp(usbCommand, "picture") == 0)
  {
    proximityMonitorEnabled = 0U;
    proximityDisplayEnabled = 0U;
    message.kind = DISPLAY_MSG_COMMAND;
    memcpy(message.text, "PICTURE", sizeof("PICTURE"));
    PostDisplayMessage(&message);
    osStatus_t snapStatus = osSemaphoreRelease(SnapSemHandle);
    if (snapStatus == osErrorResource)
    {
      (void)USB_Send("\r\nA snapshot is already queued.\r\n");
    }
    else if (snapStatus == osOK)
    {
      (void)USB_Send("\r\nSnapshot queued\r\n");
    }
    else
    {
      Error_Handler();
    }
  }
  else if (strcmp(usbCommand, "ram") == 0)
  {
    message.kind = DISPLAY_MSG_COMMAND;
    (void)USB_Send("\r\nTesting all external SRAM addresses with pattern and inverse...\r\n");
    if (SRAM_SelfTest())
    {
      memcpy(message.text, "RAM TEST OK", sizeof("RAM TEST OK"));
      (void)USB_Send("\r\nFull external SRAM test passed; contents are the inverted test pattern.\r\n");
    }
    else
    {
      memcpy(message.text, "RAM TEST FAIL", sizeof("RAM TEST FAIL"));
      (void)USB_Send("\r\nFull external SRAM test failed; check power, CS, and SPI wiring.\r\n");
    }
    PostDisplayMessage(&message);
  }
  else if (strncmp(usbCommand, "mem", 3U) == 0 &&
           (usbCommand[3] == '\0' || usbCommand[3] == ' ' ||
            usbCommand[3] == '\t'))
  {
    ProcessSramMemoryCommand();
  }
  else if (strcmp(usbCommand, "gps") == 0 ||
           strcmp(usbCommand, "GPS") == 0)
  {
    message.kind = DISPLAY_MSG_COMMAND;
    memcpy(message.text, "GPS", sizeof("GPS"));
    PostDisplayMessage(&message);
    ReadGpsPackets();
  }
  else
  {
    message.kind = DISPLAY_MSG_COMMAND;
    strncpy(message.text, usbCommand, sizeof(message.text) - 1U);
    PostDisplayMessage(&message);
    (void)USB_Send("\r\nUnknown command. Type help.\r\n");
  }
}

static uint8_t ParseHexValue(const char *text, uint32_t maxValue,
                             uint32_t *value)
{
  char *end;
  unsigned long parsed;

  if (text == NULL || text[0] == '\0' || value == NULL)
  {
    return 0U;
  }
  parsed = strtoul(text, &end, 16);
  if (end == text || *end != '\0' || parsed > maxValue)
  {
    return 0U;
  }
  *value = (uint32_t)parsed;
  return 1U;
}

static void ProcessSramMemoryCommand(void)
{
  char command[USB_COMMAND_SIZE];
  char response[96];
  char *operation;
  char *addressText;
  char *valueText;
  char *extra;
  char *token;
  char *save = NULL;
  uint32_t address;
  uint32_t value;
  uint8_t readback;
  int length;

  memcpy(command, usbCommand, sizeof(command));
  command[sizeof(command) - 1U] = '\0';
  token = strtok_r(command, " \t", &save); /* mem */
  operation = strtok_r(NULL, " \t", &save);
  addressText = strtok_r(NULL, " \t", &save);
  valueText = strtok_r(NULL, " \t", &save);
  extra = strtok_r(NULL, " \t", &save);

  if (token == NULL || strcmp(token, "mem") != 0 || operation == NULL ||
      addressText == NULL ||
      !ParseHexValue(addressText, 0x3FFFFUL, &address))
  {
    (void)USB_Send("\r\nUsage: mem read <hex address> | mem write <hex address> <hex byte>\r\n");
    return;
  }

  if (SRAM_Init() != HAL_OK)
  {
    (void)USB_Send("\r\nSRAM initialization failed; check the SRAM SPI connection.\r\n");
    return;
  }

  if (strcmp(operation, "read") == 0 && valueText == NULL && extra == NULL)
  {
    if (SRAM_ReadByte(address, &readback) != HAL_OK)
    {
      (void)USB_Send("\r\nSRAM read failed.\r\n");
      return;
    }
    length = snprintf(response, sizeof(response),
                      "\r\nSRAM[0x%05lX] = 0x%02X\r\n",
                      (unsigned long)address, (unsigned int)readback);
  }
  else if (strcmp(operation, "write") == 0 && valueText != NULL &&
           extra == NULL && ParseHexValue(valueText, 0xFFUL, &value))
  {
    if (SRAM_WriteByte(address, (uint8_t)value) != HAL_OK ||
        SRAM_ReadByte(address, &readback) != HAL_OK)
    {
      (void)USB_Send("\r\nSRAM write/readback failed.\r\n");
      return;
    }
    length = snprintf(response, sizeof(response),
                      "\r\nSRAM[0x%05lX] <= 0x%02X; readback 0x%02X %s\r\n",
                      (unsigned long)address, (unsigned int)value,
                      (unsigned int)readback,
                      readback == (uint8_t)value ? "OK" : "MISMATCH");
  }
  else
  {
    (void)USB_Send("\r\nUsage: mem read <hex address> | mem write <hex address> <hex byte>\r\n");
    return;
  }

  if (length > 0 && (size_t)length < sizeof(response))
  {
    (void)USB_Send(response);
  }
}

static void ReportProximityIfEnabled(void)
{
  uint16_t proximity;
  char response[64];

  if (proximityMonitorEnabled == 0U)
  {
    return;
  }
  if (vcnl4040Ready == 0U ||
      ProximitySensor_Read(&proximity) != HAL_OK)
  {
    proximityMonitorEnabled = 0U;
    USB_Send("\r\nVCNL4040 read error; monitoring stopped\r\n");
    return;
  }

  (void)snprintf(response, sizeof(response),
                 "Proximity: 0x%04X (%u)\r\n",
                 proximity, proximity);
  USB_Send(response);
}

uint8_t I2C1_LockIfRunning(void)
{
  if (osKernelGetState() != osKernelRunning)
  {
    return 0U;
  }

  if (I2C1MutexHandle == NULL ||
      osMutexAcquire(I2C1MutexHandle, osWaitForever) != osOK)
  {
    Error_Handler();
  }
  return 1U;
}

void I2C1_UnlockIfRunning(uint8_t locked)
{
  if (locked != 0U &&
      osMutexRelease(I2C1MutexHandle) != osOK)
  {
    Error_Handler();
  }
}

uint8_t SPI1_LockIfRunning(void)
{
  if (osKernelGetState() != osKernelRunning)
  {
    return 0U;
  }

  if (SPI1MutexHandle == NULL ||
      osMutexAcquire(SPI1MutexHandle, osWaitForever) != osOK)
  {
    Error_Handler();
  }
  return 1U;
}

void SPI1_UnlockIfRunning(uint8_t locked)
{
  if (locked != 0U &&
      osMutexRelease(SPI1MutexHandle) != osOK)
  {
    Error_Handler();
  }
}

uint8_t CAN1_LockIfRunning(void)
{
  if (osKernelGetState() != osKernelRunning)
  {
    return 0U;
  }

  if (CAN1MutexHandle == NULL ||
      osMutexAcquire(CAN1MutexHandle, osWaitForever) != osOK)
  {
    Error_Handler();
  }
  return 1U;
}

void CAN1_UnlockIfRunning(uint8_t locked)
{
  if (locked != 0U && osMutexRelease(CAN1MutexHandle) != osOK)
  {
    Error_Handler();
  }
}

static void ReadGpsPackets(void)
{
  CAN_RxHeaderTypeDef header;
  uint8_t data[8];
  uint8_t latitude[8];
  uint8_t haveLatitude = 0U;
  uint8_t gotCoordinatePair = 0U;
  char line[160];
  uint32_t startTick;

  if (CAN_GPS_Start() != HAL_OK)
  {
    (void)USB_Send("\r\nCAN failed to start: check pins, transceiver power, Rs low\r\n");
    return;
  }

  (void)USB_Send("\r\nWaiting for 2 GPS packets...\r\n");
  startTick = HAL_GetTick();
  while (gotCoordinatePair == 0U &&
         (HAL_GetTick() - startTick) < GPS_TIMEOUT_MS)
  {
    if (CAN_GPS_Receive(&header, data) == HAL_OK)
    {
      uint32_t id = header.IDE == CAN_ID_STD ? header.StdId : header.ExtId;

      if (header.IDE != CAN_ID_STD || id != GPS_CAN_ID)
      {
        continue;
      }
      if (header.RTR != CAN_RTR_DATA || header.DLC != 8U)
      {
        continue;
      }

      if (memcmp(data, "LA", 2U) == 0)
      {
        memcpy(latitude, data, sizeof(latitude));
        haveLatitude = 1U;
      }
      else if (haveLatitude != 0U && memcmp(data, "LO", 2U) == 0)
      {
        gotCoordinatePair = CAN_GPS_FormatCoordinates(
          line, sizeof(line), latitude, data);
        if (gotCoordinatePair != 0U)
        {
          (void)USB_Send(line);
        }
        else
        {
          haveLatitude = 0U;
        }
      }
    }
    else
    {
      osDelay(1U);
    }
  }

  if (gotCoordinatePair == 0U)
  {
    (void)USB_Send("\r\nGPS: NO LOCK\r\nGPS LA00.00NLO000.0E\r\n");
  }
}

/* USER CODE END Application */
