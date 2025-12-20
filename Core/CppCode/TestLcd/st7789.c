#include "st7789.h"

#ifdef USE_DMA
#include <string.h>
uint16_t DMA_MIN_SIZE = 16;
/* If you're using DMA, then u need a "framebuffer" to store datas to be displayed.
 * If your MCU don't have enough RAM, please avoid using DMA(or set 5 to 1).
 * And if your MCU have enough RAM(even larger than full-frame size),
 * Then you can specify the framebuffer size to the full resolution below.
 */
 #define HOR_LEN  5 //  Also mind the resolution of your screen!
uint16_t disp_buf[ST7789_WIDTH * HOR_LEN];
#endif

/**
 * @brief Write command to ST7789 controller
 * @param cmd -> command to write
 * @return none
 */
void ST7789_WriteCommand(uint8_t cmd)
{
  ST7789_Select();
  //ST7789_ForceSelect();
  ST7789_DC_Clr();
  HAL_SPI_Transmit(&ST7789_SPI_PORT, &cmd, sizeof(cmd), HAL_MAX_DELAY);
  ST7789_UnSelect();
}

/**
 * @brief Write data to ST7789 controller
 * @param buf -> pointer of data buffer
 * @param buf_sz -> size of the data buffer
 * @return none
 */
/*
static void ST7789_WriteBigBuf(uint8_t *buf, size_t buf_sz)
{
  ST7789_Select();
  ST7789_DC_Set();

  // split data in small chunks because HAL can't send more than 64K at once

  while (buf_sz > 0) {
    uint16_t chunk_size = buf_sz > 65535 ? 65535 : buf_sz;
    #ifdef USE_DMA
      if (DMA_MIN_SIZE <= buf_sz)
      {
        HAL_SPI_Transmit_DMA(&ST7789_SPI_PORT, buf, chunk_size);
        while (ST7789_SPI_PORT.hdmatx->State != HAL_DMA_STATE_READY)
        {}
      }
      else
        HAL_SPI_Transmit(&ST7789_SPI_PORT, buf, chunk_size, HAL_MAX_DELAY);
    #else
      HAL_SPI_Transmit(&ST7789_SPI_PORT, buf, chunk_size, HAL_MAX_DELAY);
    #endif
    buf += chunk_size;
    buf_sz -= chunk_size;
  }

  ST7789_UnSelect();
}
*/


/**
 * @brief Write data to ST7789 controller, simplify for 8bit data.
 * data -> data to write
 * @return none
 */
void ST7789_WriteSmallBuf(uint8_t *buf, size_t buf_sz)
{
  ST7789_Select();
  ST7789_DC_Set();
  HAL_SPI_Transmit(&ST7789_SPI_PORT, buf, buf_sz, HAL_MAX_DELAY);
  ST7789_UnSelect();
}

static void ST7789_WriteByte(uint8_t data)
{
  ST7789_Select();
  ST7789_DC_Set();
  HAL_SPI_Transmit(&ST7789_SPI_PORT, &data, 1, HAL_MAX_DELAY);
  ST7789_UnSelect();
}

/*
static void ST7789_WriteWordFast(uint16_t data)
{
  //ST7789_Select();
  //ST7789_DC_Set();
  HAL_SPI_Transmit(&ST7789_SPI_PORT, (uint8_t*)&data, 2, HAL_MAX_DELAY);
  //ST7789_UnSelect();
}
*/

/**
 * @brief Set the rotation direction of the display
 * @param m -> rotation parameter(please refer it in st7789.h)
 * @return none
 */
void ST7789_SetRotation(uint8_t m)
{
  ST7789_WriteCommand(ST7789_MADCTL); // MADCTL
  switch (m) {
  case 0:
    ST7789_WriteByte(ST7789_MADCTL_MX | ST7789_MADCTL_MY | ST7789_MADCTL_RGB);
    break;
  case 1:
    ST7789_WriteByte(ST7789_MADCTL_MY | ST7789_MADCTL_MV | ST7789_MADCTL_RGB);
    break;
  case 2:
    ST7789_WriteByte(ST7789_MADCTL_RGB);
    break;
  case 3:
    ST7789_WriteByte(ST7789_MADCTL_MX | ST7789_MADCTL_MV | ST7789_MADCTL_RGB);
    break;
  default:
    break;
  }
}

/**
 * @brief Set address of DisplayWindow
 * @param xi&yi -> coordinates of window
 * @return none
 */
void ST7789_SetAddressWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
  //ST7789_Select();
  uint16_t x_start = x0 + X_SHIFT, x_end = x1 + X_SHIFT;
  uint16_t y_start = y0 + Y_SHIFT, y_end = y1 + Y_SHIFT;

  /* Column Address set */
  ST7789_WriteCommand(ST7789_CASET);
  {
    uint8_t data[] = {x_start >> 8, x_start & 0xFF, x_end >> 8, x_end & 0xFF};
    ST7789_WriteSmallBuf(data, sizeof(data));
  }

  /* Row Address set */
  ST7789_WriteCommand(ST7789_RASET);
  {
    uint8_t data[] = {y_start >> 8, y_start & 0xFF, y_end >> 8, y_end & 0xFF};
    ST7789_WriteSmallBuf(data, sizeof(data));
  }
  /* Write to RAM */
  ST7789_WriteCommand(ST7789_RAMWR);
  //ST7789_UnSelect();
}

/**
 * @brief Initialize ST7789 controller
 * @param none
 * @return none
 */
void ST7789_Init(void)
{
  #ifdef USE_DMA
    memset(disp_buf, 0, sizeof(disp_buf));
  #endif
  HAL_Delay(10);
  ST7789_RST_Clr();
  HAL_Delay(10);
  ST7789_RST_Set();
  HAL_Delay(20);

  //ST7789_Select();
  //HAL_Delay(10);

  ST7789_WriteCommand(ST7789_COLMOD);   //  Set color mode
  ST7789_WriteByte(ST7789_COLOR_MODE_16bit);
  ST7789_WriteCommand(0xB2);        //  Porch control
  {
    uint8_t data[] = {0x0C, 0x0C, 0x00, 0x33, 0x33};
    ST7789_WriteSmallBuf(data, sizeof(data));
  }
  ST7789_SetRotation(ST7789_ROTATION);  //  MADCTL (Display Rotation)

  /* Internal LCD Voltage generator settings */
  ST7789_WriteCommand(0XB7);        //  Gate Control
  ST7789_WriteByte(0x35);      //  Default value

  ST7789_WriteCommand(0xBB);        //  VCOM setting
  ST7789_WriteByte(0x19);      //  0.725v (default 0.75v for 0x20)

  ST7789_WriteCommand(0xC0);        //  LCMCTRL
  ST7789_WriteByte (0x2C);     //  Default value

  ST7789_WriteCommand (0xC2);       //  VDV and VRH command Enable
  ST7789_WriteByte (0x01);     //  Default value

  ST7789_WriteCommand (0xC3);       //  VRH set
  ST7789_WriteByte (0x12);     //  +-4.45v (defalut +-4.1v for 0x0B)

  ST7789_WriteCommand (0xC4);       //  VDV set
  ST7789_WriteByte (0x20);     //  Default value

  ST7789_WriteCommand (0xC6);       //  Frame rate control in normal mode
  ST7789_WriteByte (0x0F);     //  Default value (60HZ)

  ST7789_WriteCommand (0xD0);       //  Power control
  ST7789_WriteByte (0xA4);     //  Default value
  ST7789_WriteByte (0xA1);     //  Default value
  /**************** Division line ****************/

  ST7789_WriteCommand(0xE0);
  {
    uint8_t data[] = {0xD0, 0x04, 0x0D, 0x11, 0x13, 0x2B, 0x3F, 0x54, 0x4C, 0x18, 0x0D, 0x0B, 0x1F, 0x23};
    ST7789_WriteSmallBuf(data, sizeof(data));
  }

  ST7789_WriteCommand(0xE1);
  {
    uint8_t data[] = {0xD0, 0x04, 0x0C, 0x11, 0x13, 0x2C, 0x3F, 0x44, 0x51, 0x2F, 0x1F, 0x1F, 0x20, 0x23};
    ST7789_WriteSmallBuf(data, sizeof(data));
  }

  ST7789_WriteCommand (ST7789_INVON);   //  Inversion ON
  ST7789_WriteCommand (ST7789_SLPOUT);  //  Out of sleep mode
  ST7789_WriteCommand (ST7789_NORON);   //  Normal Display on
  ST7789_WriteCommand (ST7789_DISPON);  //  Main screen turned on

  //while(HAL_SPI_GetState(&ST7789_SPI_PORT) != HAL_SPI_STATE_READY)
  //  ;
  //HAL_Delay(10);
  //ST7789_UnSelect();

  HAL_Delay(50);
  //ST7789_Fill_Color(BLACK);       //  Fill with Black.
}


#ifndef USE_DMA
static void SPI_CloseTransfer(SPI_HandleTypeDef *hspi)
{
  uint32_t itflag = hspi->Instance->SR;

  __HAL_SPI_CLEAR_EOTFLAG(hspi);
  __HAL_SPI_CLEAR_TXTFFLAG(hspi);

  /* Disable SPI peripheral */
  __HAL_SPI_DISABLE(hspi);

  /* Disable ITs */
  __HAL_SPI_DISABLE_IT(hspi, (SPI_IT_EOT | SPI_IT_TXP | SPI_IT_RXP | SPI_IT_DXP | SPI_IT_UDR | SPI_IT_OVR | \
                              SPI_IT_FRE | SPI_IT_MODF));

  /* Disable Tx DMA Request */
  CLEAR_BIT(hspi->Instance->CFG1, SPI_CFG1_TXDMAEN | SPI_CFG1_RXDMAEN);

  /* Report UnderRun error for non RX Only communication */
  if (hspi->State != HAL_SPI_STATE_BUSY_RX)
  {
    if ((itflag & SPI_FLAG_UDR) != 0UL)
    {
      SET_BIT(hspi->ErrorCode, HAL_SPI_ERROR_UDR);
      __HAL_SPI_CLEAR_UDRFLAG(hspi);
    }
  }

  /* Report OverRun error for non TX Only communication */
  if (hspi->State != HAL_SPI_STATE_BUSY_TX)
  {
    if ((itflag & SPI_FLAG_OVR) != 0UL)
    {
      SET_BIT(hspi->ErrorCode, HAL_SPI_ERROR_OVR);
      __HAL_SPI_CLEAR_OVRFLAG(hspi);
    }

#if (USE_SPI_CRC != 0UL)
    /* Check if CRC error occurred */
    if (hspi->Init.CRCCalculation == SPI_CRCCALCULATION_ENABLE)
    {
      if ((itflag & SPI_FLAG_CRCERR) != 0UL)
      {
        SET_BIT(hspi->ErrorCode, HAL_SPI_ERROR_CRC);
        __HAL_SPI_CLEAR_CRCERRFLAG(hspi);
      }
    }
#endif /* USE_SPI_CRC */
  }

  /* SPI Mode Fault error interrupt occurred -------------------------------*/
  if ((itflag & SPI_FLAG_MODF) != 0UL)
  {
    SET_BIT(hspi->ErrorCode, HAL_SPI_ERROR_MODF);
    __HAL_SPI_CLEAR_MODFFLAG(hspi);
  }

  /* SPI Frame error interrupt occurred ------------------------------------*/
  if ((itflag & SPI_FLAG_FRE) != 0UL)
  {
    SET_BIT(hspi->ErrorCode, HAL_SPI_ERROR_FRE);
    __HAL_SPI_CLEAR_FREFLAG(hspi);
  }

  hspi->TxXferCount = (uint16_t)0UL;
  hspi->RxXferCount = (uint16_t)0UL;
}
#endif // USE_DMA

//#define TRANSMIT_WORD(data) ST7789_SPI_PORT.Instance->TXDR = data

/**
 * @brief Fill the DisplayWindow with single color
 * @param color -> color to Fill with
 * @return none
 */
void ST7789_Fill_Color(uint16_t color)
{
  //ST7789_Select();
  //HAL_Delay(10);

  ST7789_SetAddressWindow(0, 0, ST7789_WIDTH - 1, ST7789_HEIGHT - 1);
  //ST7789_Select();

#ifdef USE_DMA
  uint16_t i;
  for (i = 0; i < ST7789_HEIGHT / HOR_LEN; i++)
  {
    memset(disp_buf, color, sizeof(disp_buf));
    ST7789_WriteSmallBuf((uint8_t*)disp_buf, sizeof(disp_buf));
  }
#else
  uint16_t i, j;

  ST7789_Select();
  ST7789_DC_Set();

  uint16_t Size = 0x7fff;//0xffff;//ST7789_WIDTH * ST7789_HEIGHT;

  SPI_HandleTypeDef* hspi = &(ST7789_SPI_PORT);

  /* Set the transaction information */
  hspi->State       = HAL_SPI_STATE_BUSY_TX;
  hspi->ErrorCode   = HAL_SPI_ERROR_NONE;
  hspi->pTxBuffPtr  = (const uint8_t *)&color;//pData;
  hspi->TxXferSize  = Size;
  hspi->TxXferCount = Size;

  /*Init field not used in handle to zero */
  hspi->pRxBuffPtr  = NULL;
  hspi->RxXferSize  = (uint16_t) 0UL;
  hspi->RxXferCount = (uint16_t) 0UL;
  hspi->TxISR       = NULL;
  hspi->RxISR       = NULL;

  MODIFY_REG(hspi->Instance->CR2, SPI_CR2_TSIZE, Size);
  __HAL_SPI_ENABLE(hspi);
  SET_BIT(hspi->Instance->CR1, SPI_CR1_CSTART);

  for (i = 0; i < ST7789_WIDTH; i++)
      for (j = 0; j < ST7789_HEIGHT; j++)
  //while (hspi->TxXferCount > 0UL)
  {
    //ST7789_WriteWordFast(color);
    //TRANSMIT_WORD(color);

    while (!__HAL_SPI_GET_FLAG(hspi, SPI_FLAG_TXP))
    {}

    *((__IO uint8_t *)&hspi->Instance->TXDR) = *(((const uint8_t *)hspi->pTxBuffPtr) + 1);
    //hspi->pTxBuffPtr += sizeof(uint8_t);
    //hspi->TxXferCount--;

    while (!__HAL_SPI_GET_FLAG(hspi, SPI_FLAG_TXP))
    {}

    *((__IO uint8_t *)&hspi->Instance->TXDR) = *((const uint8_t *)hspi->pTxBuffPtr);
    //hspi->pTxBuffPtr += sizeof(uint8_t);
    //hspi->TxXferCount--;

/*

    while ( !(hspi.Instance->SR & SPI_SR_TXP) ) {}
    hspi.Instance->TXDR = color;

    while ( hspi.Instance->SR & SPI_SR_EOT ) {}
*/
  }

  while ((__HAL_SPI_GET_FLAG(hspi, SPI_FLAG_EOT) ? SET : RESET) == RESET)
  {}

  SPI_CloseTransfer( hspi );

  hspi->State = HAL_SPI_STATE_READY;

  ST7789_UnSelect();
#endif

  //while(HAL_SPI_GetState(&ST7789_SPI_PORT) != HAL_SPI_STATE_READY)
  //  ;
  //HAL_Delay(10);
  //ST7789_UnSelect();
}

