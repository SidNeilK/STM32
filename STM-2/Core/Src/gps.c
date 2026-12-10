/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gps.c
  * @brief   This file provides code for the GPS UART interface (USART2)
  *          and NMEA sentence parsing for u-blox MAX-M10M GNSS receiver.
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
#include "gps.h"
#include "main.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* USER CODE BEGIN 0 */
UART_HandleTypeDef huart2;
GPS_Fix_t g_gpsFix = {0};

static uint8_t g_gpsRxByte;
static uint8_t g_gpsRxQueue[GPS_NMEA_BUFFER_SIZE];
static volatile uint16_t g_gpsRxHead = 0U;
static volatile uint16_t g_gpsRxTail = 0U;
static volatile uint8_t g_gpsRxOverflow = 0U;
static uint8_t g_gpsLine[GPS_NMEA_BUFFER_SIZE];
static uint16_t g_gpsLineLength = 0U;
static uint8_t g_gpsLineOverflow = 0U;
static volatile uint8_t g_gpsFixUpdated = 0U;

static void GPS_ParseNMEA(char *sentence);
static bool GPS_ParseGPGGA(char *sentence);
static void GPS_ParseGPRMC(char *sentence);

/* Unlike strtok, keeps empty NMEA fields so indices do not shift */
static uint8_t GPS_SplitFields(char *text, char *fields[], uint8_t maxFields)
{
  uint8_t count = 0U;
  while (count < maxFields)
  {
    fields[count++] = text;
    text = strchr(text, ',');
    if (text == NULL)
    {
      break;
    }
    *text++ = '\0';
  }
  return count;
}

/* USART2 init function */
void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = GPS_UART_BAUDRATE;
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

}

/* USER CODE BEGIN 1 */

/**
  * @brief  Initialize GPS module and UART
  * @retval HAL status
  */
HAL_StatusTypeDef GPS_Init(void)
{
  MX_USART2_UART_Init();

  g_gpsFix.latitude = 0;
  g_gpsFix.longitude = 0;
  g_gpsFix.fix = 0U;
  g_gpsFix.satellites = 0U;
  g_gpsFix.utcTime = 0U;
  g_gpsFix.date = 0U;

  g_gpsRxHead = 0U;
  g_gpsRxTail = 0U;
  g_gpsRxOverflow = 0U;
  g_gpsLineLength = 0U;
  g_gpsLineOverflow = 0U;
  g_gpsFixUpdated = 0U;

  return HAL_UART_Receive_IT(&huart2, &g_gpsRxByte, 1U);
}

/**
  * @brief  Process pending NMEA data from GPS UART
  * @retval HAL status
  */
HAL_StatusTypeDef GPS_ProcessNMEA(void)
{
  if (g_gpsRxOverflow != 0U)
  {
    g_gpsRxTail = g_gpsRxHead;
    g_gpsLineLength = 0U;
    g_gpsLineOverflow = 0U;
    g_gpsRxOverflow = 0U;
  }

  while (g_gpsRxTail != g_gpsRxHead)
  {
    uint8_t ch = g_gpsRxQueue[g_gpsRxTail];
    g_gpsRxTail = (uint16_t)((g_gpsRxTail + 1U) %
                             GPS_NMEA_BUFFER_SIZE);

    if (ch == '$')
    {
      g_gpsLineLength = 0U;
      g_gpsLineOverflow = 0U;
      g_gpsLine[g_gpsLineLength++] = ch;
    }
    else if (g_gpsLineLength > 0U && g_gpsLineOverflow == 0U)
    {
      if (g_gpsLineLength < GPS_NMEA_BUFFER_SIZE - 1U)
      {
        g_gpsLine[g_gpsLineLength++] = (char)ch;
        if (ch == '\n')
        {
          g_gpsLine[g_gpsLineLength] = '\0';
          GPS_ParseNMEA((char *)g_gpsLine);
          g_gpsLineLength = 0U;
        }
      }
      else
      {
        g_gpsLineOverflow = 1U;
      }
    }
  }

  if (g_gpsRxOverflow != 0U)
  {
    g_gpsRxTail = g_gpsRxHead;
    g_gpsLineLength = 0U;
    g_gpsLineOverflow = 0U;
    g_gpsRxOverflow = 0U;
  }
  return HAL_OK;
}

/**
  * @brief  Check if GPS has a valid fix
  * @retval true if valid fix, false otherwise
  */
bool GPS_HasValidFix(void)
{
  return g_gpsFix.fix != 0U;
}

/**
  * @brief  Copy current GPS fix data to caller-provided structure
  * @param  fix: pointer to GPS_Fix_t to populate
  * @retval None
  */
void GPS_GetCopy(GPS_Fix_t *fix)
{
  if (fix == NULL)
  {
    return;
  }
  fix->latitude = g_gpsFix.latitude;
  fix->longitude = g_gpsFix.longitude;
  fix->fix = g_gpsFix.fix;
  fix->satellites = g_gpsFix.satellites;
  fix->utcTime = g_gpsFix.utcTime;
  fix->date = g_gpsFix.date;
}

bool GPS_TakeUpdatedFix(GPS_Fix_t *fix)
{
  if (fix == NULL || g_gpsFixUpdated == 0U)
  {
    return false;
  }

  GPS_GetCopy(fix);
  g_gpsFixUpdated = 0U;
  return true;
}

/**
  * @brief  Parse a single NMEA sentence ($GPGGA or $GPRMC)
  * @param  sentence: null-terminated NMEA string
  * @retval None
  */
static void GPS_ParseNMEA(char *sentence)
{
  if (sentence == NULL || strlen(sentence) < 6U || sentence[0] != '$')
  {
    return;
  }

  char *checksum = strchr(sentence, '*');
  if (checksum != NULL)
  {
    *checksum = '\0';
  }

  if (strncmp(&sentence[3], "GGA", 3U) == 0)
  {
    if (GPS_ParseGPGGA(sentence))
    {
      g_gpsFixUpdated = 1U;
    }
  }
  else if (strncmp(&sentence[3], "RMC", 3U) == 0)
  {
    GPS_ParseGPRMC(sentence);
  }
}

/**
  * @brief  Parse $GPGGA sentence
  * @param  sentence: null-terminated GPGGA string (checksum stripped)
  * @retval None
  */
static bool GPS_ParseGPGGA(char *sentence)
{
  char *fields[16];
  uint8_t fieldCount = GPS_SplitFields(sentence, fields, 16U);

  if (fieldCount < 8U)
  {
    return false;
  }

  uint8_t fixQuality = (uint8_t)atoi(fields[6]);
  g_gpsFix.fix = (fixQuality > 0U) ? 1U : 0U;

  g_gpsFix.satellites = (uint8_t)atoi(fields[7]);

  if (fieldCount > 3U && fields[2][0] != '\0' && fields[3][0] != '\0')
  {
    double latRaw = atof(fields[2]);
    int32_t deg = (int32_t)(latRaw / 100.0);
    double min = latRaw - (deg * 100.0);
    double latDeg = deg + (min / 60.0);
    if (fields[3][0] == 'S')
    {
      latDeg = -latDeg;
    }
    g_gpsFix.latitude = (int32_t)(latDeg * 10000000.0);
  }

  if (fieldCount > 5U && fields[4][0] != '\0' && fields[5][0] != '\0')
  {
    double lonRaw = atof(fields[4]);
    int32_t deg = (int32_t)(lonRaw / 100.0);
    double min = lonRaw - (deg * 100.0);
    double lonDeg = deg + (min / 60.0);
    if (fields[5][0] == 'W')
    {
      lonDeg = -lonDeg;
    }
    g_gpsFix.longitude = (int32_t)(lonDeg * 10000000.0);
  }

  if (fieldCount > 1U && fields[1][0] != '\0')
  {
    g_gpsFix.utcTime = (uint32_t)atof(fields[1]);
  }

  return true;
}

/**
  * @brief  Parse $GPRMC sentence
  * @param  sentence: null-terminated GPRMC string (checksum stripped)
  * @retval None
  */
static void GPS_ParseGPRMC(char *sentence)
{
  char *fields[14];
  uint8_t fieldCount = GPS_SplitFields(sentence, fields, 14U);

  if (fieldCount < 10U)
  {
    return;
  }

  if (fields[2][0] == 'A')
  {
    g_gpsFix.fix = 1U;
  }
  else
  {
    g_gpsFix.fix = 0U;
  }

  if (fieldCount > 1U && fields[1][0] != '\0')
  {
    g_gpsFix.utcTime = (uint32_t)atof(fields[1]);
  }

  if (fieldCount > 9U && fields[9][0] != '\0')
  {
    g_gpsFix.date = (uint32_t)atoi(fields[9]);
  }

  if (fieldCount > 4U && fields[3][0] != '\0' && fields[4][0] != '\0')
  {
    double latRaw = atof(fields[3]);
    int32_t deg = (int32_t)(latRaw / 100.0);
    double min = latRaw - (deg * 100.0);
    double latDeg = deg + (min / 60.0);
    if (fields[4][0] == 'S')
    {
      latDeg = -latDeg;
    }
    g_gpsFix.latitude = (int32_t)(latDeg * 10000000.0);
  }

  if (fieldCount > 6U && fields[5][0] != '\0' && fields[6][0] != '\0')
  {
    double lonRaw = atof(fields[5]);
    int32_t deg = (int32_t)(lonRaw / 100.0);
    double min = lonRaw - (deg * 100.0);
    double lonDeg = deg + (min / 60.0);
    if (fields[6][0] == 'W')
    {
      lonDeg = -lonDeg;
    }
    g_gpsFix.longitude = (int32_t)(lonDeg * 10000000.0);
  }
}

/**
  * @brief  USART2 interrupt handler (called from stm32l4xx_it.c)
  * @retval None
  */
void GPS_UART_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart2);
}

/* USER CODE END 1 */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart2)
  {
    uint16_t next = (uint16_t)((g_gpsRxHead + 1U) %
                               GPS_NMEA_BUFFER_SIZE);
    if (next != g_gpsRxTail)
    {
      g_gpsRxQueue[g_gpsRxHead] = g_gpsRxByte;
      g_gpsRxHead = next;
    }
    else
    {
      g_gpsRxOverflow = 1U;
    }

    if (HAL_UART_Receive_IT(&huart2, &g_gpsRxByte, 1U) != HAL_OK)
    {
      g_gpsRxOverflow = 1U;
    }
  }
}

/* Without this, one overrun or framing error stops reception for good */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart2)
  {
    g_gpsRxOverflow = 1U;
    (void)HAL_UART_Receive_IT(&huart2, &g_gpsRxByte, 1U);
  }
}
