/**
 * @file peripherals.h
 * @author Will Grove
 * @brief 
 * @version 2027_Rev1
 * @date 2026-12-02
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#ifndef PERIPHERALS_H
#define PERIPHERALS_H

#include "main.h"

#if defined(__has_include)
  #if __has_include("gpio.h")
    #include "gpio.h"
  #endif
  #if __has_include("tim.h")
    #include "tim.h"
  #endif
  #if __has_include("usart.h")
    #include "usart.h"
  #endif
  #if __has_include("spi.h")
    #include "spi.h"
  #endif
  #if __has_include("i2c.h")
    #include "i2c.h"
  #endif
  #if __has_include("adc.h")
    #include "adc.h"
  #endif
  #if __has_include("fdcan.h")
    #include "fdcan.h"
  #endif
  #if __has_include("can.h")
    #include "can.h"
  #endif
  #if __has_include("dma.h")
    #include "dma.h"
  #endif
#endif

/* ========================================================================== */
/*  Peripheral Definitions                                                    */
/* ========================================================================== */
#define MAIN_TIM_HANDLE &htim6
#define ROVECOMM_FDCAN_HANDLE &hfdcan1

#endif /* PERIPHERALS_H */