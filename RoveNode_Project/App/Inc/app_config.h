/**
 * @file app_config.h
 * @author <YOUR_NAME>
 * @brief <BRIEF_FILE_DESCRIPTION>
 * @version 2027_Rev1
 * @date 2026-12-01
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ========================================================================== */
/*  Value Configurations                                                      */
/* ========================================================================== */
#define BOARD_REVISION_1

#define CAN_ID 2

#define MAIN_PERIOD_MS 10U
#define CONTROL_PERIOD_MS 10U
#define TELEMETRY_PERIOD_MS 250U
#define HEARTBEAT_PERIOD_MS 1000U
#define WATCHDOG_TIMEOUT_MS 100U

#define HEARTBEAT_UPDATE_TICKRATE 10U

/* ========================================================================== */
/*  Toggle Configurations                                                     */
/* ========================================================================== */
#define HEARTBEAT_ENABLED 1
#define WATCHDOG_ENABLED 1

/* ========================================================================== */
/*  Macros                                                                    */
/* ========================================================================== */
#define DEG_TO_RAD(x) ((x) * (PI_VALUE / 180.0))
#define RAD_TO_DEG(x) ((x) * (180.0 / PI_VALUE))

/* ========================================================================== */
/*  Constants                                                                 */
/* ========================================================================== */
#define PI_VALUE 3.14159265358979323846

#endif /* APP_CONFIG_H */