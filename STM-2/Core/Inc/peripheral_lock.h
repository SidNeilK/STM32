#ifndef PERIPHERAL_LOCK_H
#define PERIPHERAL_LOCK_H

#include <stdint.h>

/* Bus access is serialized by the single-threaded main loop. */
static inline uint8_t I2C1_LockIfRunning(void)
{
  return 0U;
}

static inline void I2C1_UnlockIfRunning(uint8_t locked)
{
  (void)locked;
}

static inline uint8_t SPI1_LockIfRunning(void)
{
  return 0U;
}

static inline void SPI1_UnlockIfRunning(uint8_t locked)
{
  (void)locked;
}

#endif
