/**
 * @file Heartbeat.h
 * @author Will Grove
 * @brief Controls the heartbeat LED on RoveNode
 * @version 2027_Rev1
 * @date 2026-12-01
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#ifndef HEARTBEAT_H
#define HEARTBEAT_H

#include "peripherals.h"

typedef enum {
    TOGGLE,
    FADE,
    HEARTBEAT_BLINK,
    HEARTBEAT_FADE,
    DISABLED,
    PATTERN_COUNT
} heartbeat_pattern_t;

typedef struct
{
    TIM_HandleTypeDef* tim_hndl;
    uint8_t tickrate;
    heartbeat_pattern_t pattern;

    uint16_t LED_brightness;
} heartbeat_t;

void Heartbeat_init(heartbeat_t* self, TIM_HandleTypeDef* _tim_hndl, uint8_t _tickrate, heartbeat_pattern_t _pattern);
void Heartbeat_update(const heartbeat_t* self);

#endif /* HEARTBEAT_H */