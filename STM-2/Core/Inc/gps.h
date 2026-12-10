#ifndef __GPS_H__
#define __GPS_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/
typedef struct
{
  int32_t latitude;      /* Latitude in 1e-7 degrees (negative = South) */
  int32_t longitude;     /* Longitude in 1e-7 degrees (negative = West) */
  uint8_t fix;           /* 0 = no fix, 1 = valid fix */
  uint8_t satellites;    /* Number of satellites used in solution */
  uint32_t utcTime;      /* HHMMSS from NMEA */
  uint32_t date;         /* DDMMYY from NMEA */
} GPS_Fix_t;

/* Exported constants --------------------------------------------------------*/
#define GPS_UART_BAUDRATE   9600U
#define GPS_NMEA_BUFFER_SIZE 128U

/* Exported variables --------------------------------------------------------*/
extern UART_HandleTypeDef huart2;
extern GPS_Fix_t g_gpsFix;

/* Exported functions prototypes ---------------------------------------------*/
void MX_USART2_UART_Init(void);
HAL_StatusTypeDef GPS_Init(void);
HAL_StatusTypeDef GPS_ProcessNMEA(void);
bool GPS_HasValidFix(void);
void GPS_GetCopy(GPS_Fix_t *fix);
bool GPS_TakeUpdatedFix(GPS_Fix_t *fix);
void GPS_UART_IRQHandler(void);
void GPS_UART_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __GPS_H__ */