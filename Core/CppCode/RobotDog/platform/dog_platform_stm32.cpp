#include "../dog_platform.h"
#include "main.h" // HAL_GetTick / HAL_Delay; TODO(check): adjust to your HAL include


double dogTimeSeconds()
{
  static const uint32_t start_tick = HAL_GetTick();

  const uint32_t elapsed_ms = HAL_GetTick() - start_tick;

  return static_cast<double>(elapsed_ms) * 0.001;
}

void dogDelayMs( unsigned ms )
{
  HAL_Delay( ms );
}
