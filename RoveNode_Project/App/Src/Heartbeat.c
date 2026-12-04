/**
 * @file Heartbeat.c
 * @author Will Grove
 * @brief Controls the heartbeat LED on RoveNode
 * @version 2027_Rev1
 * @date 2026-12-01
 * 
 * @copyright Copyright (c) 2026
 * 
 */

 #include "Heartbeat.h"

/**
 * @brief Initializes heartbeat object.
 * 
 * @param[out] self 
 * @param[in] _tim_hndl 
 * @param[in] _tickrate 
 * @param[in] _pattern 
 */
void Heartbeat_init(heartbeat_t* self, TIM_HandleTypeDef* _tim_hndl, uint8_t _tickrate, heartbeat_pattern_t _pattern)
{
    self->tim_hndl = _tim_hndl;
    self->tickrate = _tickrate;
    self->pattern = _pattern;
} /* Heartbeat_init() */

/**
 * @brief Non-blocking update of heartbeat LED according to set pattern.
 * 
 * @param[in] self 
 */
void Heartbeat_update(const heartbeat_t* self)
{
    if (self == NULL) return;

    switch (self->pattern)
    {
        case TOGGLE:
            break;
        case FADE:
            break;
        case HEARTBEAT_BLINK:
            break;
        case HEARTBEAT_FADE:
            break;
        case DISABLED:
        default:
            
    }
} /* Heartbeat_update() */