#include "app.h"

#include "ArduCAM.h"
#include "i2c.h"
#include "proximity_sensor.h"
#include "sram.h"
#include "spi.h"
#include "ssd1306.h"
#include "ssd1306_fonts.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"

#include <stdio.h>
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

#define APP_RX_BUFFER_SIZE 512U
#define APP_COMMAND_SIZE 64U
#define APP_USB_TX_SIZE 2048U

static volatile uint8_t rxBuffer[APP_RX_BUFFER_SIZE];
static volatile uint16_t rxHead;
static volatile uint16_t rxTail;
static volatile uint8_t rxOverflow;
static char commandBuffer[APP_COMMAND_SIZE];
static size_t commandLength;
static uint8_t commandOverflow;
static uint8_t skipNextLineFeed;
static uint8_t proximityReady;
static uint8_t cameraInitialized;
static uint8_t proximityMonitorEnabled;
static uint8_t startupMessageSent;
static uint32_t lastProximityTick;
static uint8_t previousProximityDetected = 0xFFU;

static uint8_t USB_Send(const char *text);
static uint8_t USB_SendBuffer(const uint8_t *buffer, uint16_t length);
static uint8_t USB_SendSnapshotHex(const uint8_t *buffer, uint32_t length);
static void ProcessUsbInput(void);
static void ProcessUsbCommand(void);
static void ReportProximityIfEnabled(void);
static void DisplayMessage(const char *line1, const char *line2);
static uint8_t Camera_EnsureInitialized(void);
static void CaptureAndSendSnapshot(void);

void App_Init(void)
{
  ssd1306_Init();
  DisplayMessage("STM-2 READY", "Type help");
  proximityReady = (ProximitySensor_Init() == HAL_OK) ? 1U : 0U;
}

void App_UsbReceiveData(const uint8_t *data, uint32_t length)
{
  if (data == NULL)
  {
    return;
  }

  for (uint32_t index = 0U; index < length; index++)
  {
    uint16_t next = (uint16_t)((rxHead + 1U) & (APP_RX_BUFFER_SIZE - 1U));
    if (next == rxTail)
    {
      rxOverflow = 1U;
      continue;
    }

    rxBuffer[rxHead] = data[index];
    rxHead = next;
  }
}

void App_Run(void)
{
  if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED &&
      startupMessageSent == 0U)
  {
    startupMessageSent = 1U;
    (void)USB_Send("\r\nSTM-2 ready. Type help for commands.\r\n");
    (void)USB_Send(proximityReady != 0U
                     ? "VCNL4040: ready\r\n"
                     : "VCNL4040: not detected\r\n");
  }

  ProcessUsbInput();

  if (rxOverflow != 0U)
  {
    rxOverflow = 0U;
    (void)USB_Send("\r\nUSB input buffer full; some characters were lost.\r\n");
  }

  ReportProximityIfEnabled();
}

static uint8_t USB_SendBuffer(const uint8_t *buffer, uint16_t length)
{
  uint32_t startTick = HAL_GetTick();
  USBD_CDC_HandleTypeDef *cdcHandle;

  if (buffer == NULL || hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED)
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
        HAL_Delay(1U);
      }
      return (cdcHandle != NULL && cdcHandle->TxState == 0U) ? 1U : 0U;
    }

    HAL_Delay(1U);
  }

  return 0U;
}

static uint8_t USB_Send(const char *text)
{
  static uint8_t txBuffer[APP_USB_TX_SIZE];
  size_t length;

  if (text == NULL)
  {
    return 0U;
  }

  length = strlen(text);
  if (length >= sizeof(txBuffer))
  {
    length = sizeof(txBuffer) - 1U;
  }
  memcpy(txBuffer, text, length);
  return USB_SendBuffer(txBuffer, (uint16_t)length);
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
    if (USB_SendBuffer(output, outputLength) == 0U)
    {
      return 0U;
    }
  }

  return 1U;
}

static void DisplayMessage(const char *line1, const char *line2)
{
  ssd1306_Fill(Black);
  ssd1306_SetCursor(0U, 0U);
  ssd1306_WriteString((char *)line1, Font_7x10, White);
  ssd1306_SetCursor(0U, 16U);
  ssd1306_WriteString((char *)line2, Font_7x10, White);
  ssd1306_UpdateScreen();
}

static uint8_t Camera_EnsureInitialized(void)
{
  uint8_t idHigh = 0U;
  uint8_t idLow = 0U;

  if (cameraInitialized != 0U)
  {
    return 1U;
  }

  if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(0x30U << 1), 2U, 100U) !=
      HAL_OK)
  {
    return 0U;
  }

  ArduCAM_CS_init();
  set_format(JPEG);
  ArduCAM_ClearSPIError();
  ArduCAM_Init(OV2640);
  OV2640_set_JPEG_size(OV2640_160x120);
  if (ArduCAM_HasSPIError() != 0U ||
      rdSensorReg8_8(OV2640_CHIPID_HIGH, &idHigh) != 0U ||
      rdSensorReg8_8(OV2640_CHIPID_LOW, &idLow) != 0U ||
      idHigh != 0x26U || (idLow != 0x41U && idLow != 0x42U))
  {
    return 0U;
  }

  cameraInitialized = 1U;
  return 1U;
}

static void ProcessUsbInput(void)
{
  while (rxTail != rxHead)
  {
    uint8_t character = rxBuffer[rxTail];
    rxTail = (uint16_t)((rxTail + 1U) & (APP_RX_BUFFER_SIZE - 1U));

    if (character == '\n' && skipNextLineFeed != 0U)
    {
      skipNextLineFeed = 0U;
      continue;
    }

    if (character == '\r' || character == '\n')
    {
      skipNextLineFeed = (character == '\r') ? 1U : 0U;
      (void)USB_Send("\r\n");
      if (commandOverflow != 0U)
      {
        (void)USB_Send("Command too long; maximum is 63 characters.\r\n");
      }
      else if (commandLength > 0U)
      {
        commandBuffer[commandLength] = '\0';
        ProcessUsbCommand();
      }
      commandLength = 0U;
      commandOverflow = 0U;
      commandBuffer[0] = '\0';
    }
    else if (character == '\b' || character == 0x7FU)
    {
      if (commandLength > 0U && commandOverflow == 0U)
      {
        commandLength--;
        commandBuffer[commandLength] = '\0';
        (void)USB_Send("\b \b");
      }
    }
    else if (character >= 32U && character <= 126U &&
             commandOverflow == 0U)
    {
      if (commandLength < sizeof(commandBuffer) - 1U)
      {
        commandBuffer[commandLength++] = (char)character;
        commandBuffer[commandLength] = '\0';
        char echo[2] = {(char)character, '\0'};
        (void)USB_Send(echo);
      }
      else
      {
        commandOverflow = 1U;
      }
    }
  }
}

static void ProcessUsbCommand(void)
{
  char response[160];
  uint16_t proximity;

  if (strcmp(commandBuffer, "help") == 0)
  {
    proximityMonitorEnabled = 0U;
    DisplayMessage("COMMANDS:", "prox / snap");
    (void)USB_Send("\r\nCommands:\r\n  help - show this message\r\n"
                   "  proximity (prox) - read/monitor VCNL4040\r\n"
                   "  picture (snap) - capture JPEG; send to ESP32\r\n"
                   "  ram - check/invert all external SPI SRAM\r\n"
                   "  gps - report GPS/CAN availability\r\n\r\n");
  }
  else if (strcmp(commandBuffer, "prox") == 0 ||
           strcmp(commandBuffer, "proximity") == 0)
  {
    if (proximityReady == 0U)
    {
      (void)USB_Send("\r\nVCNL4040 not detected; check I2C1 wiring/address.\r\n");
      return;
    }
    if (ProximitySensor_Read(&proximity) != HAL_OK)
    {
      (void)USB_Send("\r\nVCNL4040 I2C read failed.\r\n");
      return;
    }

    proximityMonitorEnabled = 1U;
    lastProximityTick = HAL_GetTick();
    previousProximityDetected =
      (proximity >= PROXIMITY_SENSOR_DETECTION_LEVEL) ? 1U : 0U;
    DisplayMessage(previousProximityDetected != 0U
                     ? "HAND DETECTED" : "NO HAND",
                   "Proximity value");
    (void)snprintf(response, sizeof(response),
                   "\r\nProximity: 0x%04X (%u)\r\n",
                   proximity, proximity);
    (void)USB_Send(response);
  }
  else if (strcmp(commandBuffer, "snap") == 0 ||
           strcmp(commandBuffer, "picture") == 0)
  {
    proximityMonitorEnabled = 0U;
    if (Camera_EnsureInitialized() == 0U)
    {
      (void)USB_Send("\r\nCamera/OV2640 not detected; check SPI, I2C, and power.\r\n");
      return;
    }
    DisplayMessage("CAPTURING", "Please wait");
    (void)USB_Send("\r\nCapturing image...\r\n");
    CaptureAndSendSnapshot();
  }
  else if (strcmp(commandBuffer, "ram") == 0)
  {
    (void)USB_Send("\r\nTesting all external SRAM addresses with pattern and inverse...\r\n");
    if (SRAM_SelfTest())
    {
      DisplayMessage("RAM TEST", "PASSED");
      (void)USB_Send("\r\nFull external SRAM test passed; contents are the inverted test pattern.\r\n");
    }
    else
    {
      DisplayMessage("RAM TEST", "FAILED");
      (void)USB_Send("\r\nFull external SRAM test failed; check power, CS, and SPI wiring.\r\n");
    }
  }
  else if (strcmp(commandBuffer, "gps") == 0)
  {
    DisplayMessage("GPS/CAN", "Unavailable");
    (void)USB_Send("\r\nGPS/CAN is not configured: no CAN pin map or GPS receive driver is present.\r\n");
  }
  else
  {
    DisplayMessage("UNKNOWN CMD", "Type help");
    (void)USB_Send("\r\nUnknown command. Type help.\r\n");
  }
}

static void ReportProximityIfEnabled(void)
{
  uint16_t proximity;
  uint32_t now = HAL_GetTick();
  uint8_t detected;
  char response[64];

  if (proximityMonitorEnabled == 0U ||
      (now - lastProximityTick) < 500U)
  {
    return;
  }

  lastProximityTick = now;
  if (ProximitySensor_Read(&proximity) != HAL_OK)
  {
    proximityMonitorEnabled = 0U;
    (void)USB_Send("\r\nVCNL4040 read error; monitoring stopped.\r\n");
    return;
  }

  detected = (proximity >= PROXIMITY_SENSOR_DETECTION_LEVEL) ? 1U : 0U;
  if (detected != previousProximityDetected)
  {
    DisplayMessage(detected != 0U ? "HAND DETECTED" : "NO HAND",
                   "Proximity value");
    previousProximityDetected = detected;
  }

  (void)snprintf(response, sizeof(response),
                 "Proximity: 0x%04X (%u)\r\n", proximity, proximity);
  (void)USB_Send(response);
}

static void CaptureAndSendSnapshot(void)
{
  static const char newline[] = "\r\n";
  CameraCaptureStatus_t captureStatus;
  uint32_t jpegLength = 0U;
  uint8_t jpegFound = 0U;
  char response[96];

  captureStatus = SingleCapTransfer();
  if (captureStatus != CAMERA_CAPTURE_OK)
  {
    switch (captureStatus)
    {
      case CAMERA_CAPTURE_SPI_TRANSFER_FAILED:
        (void)USB_Send("\r\nCamera SPI transfer failed.\r\n");
        break;
      case CAMERA_CAPTURE_CONTROLLER_NOT_RESPONDING:
        (void)USB_Send("\r\nArduCAM controller did not respond.\r\n");
        break;
      case CAMERA_CAPTURE_SENSOR_NOT_RESPONDING:
        (void)USB_Send("\r\nOV2640 ID check failed.\r\n");
        break;
      case CAMERA_CAPTURE_TIMEOUT:
        (void)USB_Send("\r\nCamera capture timed out.\r\n");
        break;
      case CAMERA_CAPTURE_INVALID_FIFO_LENGTH:
        (void)USB_Send("\r\nCamera FIFO length is invalid.\r\n");
        break;
      case CAMERA_CAPTURE_DMA_START_FAILED:
      default:
        (void)USB_Send("\r\nCamera FIFO read failed.\r\n");
        break;
    }
    return;
  }

  for (uint32_t end = 2U; end <= sendlen; end++)
  {
    if (picbuf[end - 2U] == 0xFFU && picbuf[end - 1U] == 0xD9U)
    {
      jpegLength = end;
      jpegFound = 1U;
      break;
    }
  }

  if (jpegFound == 0U)
  {
    (void)USB_Send("\r\nJPEG end marker not found; raw capture follows as hex:\r\n");
    if (USB_SendSnapshotHex(picbuf, sendlen) == 0U)
    {
      (void)USB_Send("\r\nUSB raw camera dump failed.\r\n");
      return;
    }
    (void)USB_Send(newline);
    return;
  }

  if (jpegLength < 4U || picbuf[0U] != 0xFFU || picbuf[1U] != 0xD8U)
  {
    (void)USB_Send("\r\nCamera data has an invalid JPEG start marker.\r\n");
    return;
  }

  (void)snprintf(response, sizeof(response),
                 "\r\nCaptured JPEG: %lu bytes\r\n",
                 (unsigned long)jpegLength);
  if (USB_Send(response) == 0U ||
      USB_SendSnapshotHex(picbuf, jpegLength) == 0U ||
      USB_Send(newline) == 0U)
  {
    (void)USB_Send("\r\nUSB JPEG dump failed.\r\n");
    return;
  }

  if (SendImageToESP(picbuf, jpegLength) == 0U)
  {
    (void)USB_Send("\r\nUART4 image transmission failed.\r\n");
    return;
  }

  (void)USB_Send("\r\nJPEG sent to ESP32.\r\n");
}
