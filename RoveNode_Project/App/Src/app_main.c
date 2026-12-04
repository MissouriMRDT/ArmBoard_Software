/**
 * @file app_main.c
 * @author <YOUR_NAME>
 * @brief <BRIEF_FILE_DESCRIPTION>
 * @version 2027_Rev1
 * @date 2026-12-01
 * 
 * @copyright Copyright (c) 2026
 * 
 */

/* ========================================================================== */
/*  Includes                                                                  */
/* ========================================================================== */
#include "APP_main.h"
#include "../../Libs/RoveComm/RoveComm_CAN.h"
#include "Heartbeat.h"
#include "app_config.h"
#include "peripherals.h"

/* ========================================================================== */
/*  Static Variables                                                          */
/* ========================================================================== */
static volatile uint8_t control_flag = 0;
static uint8_t control_divider = 0;
static volatile uint8_t telemetry_flag = 0;
static uint8_t telemetry_divider = 0;
static volatile uint8_t heartbeat_flag = 0;
static uint8_t heartbeat_divider = 0;
static volatile uint8_t watchdog_time_to_starve = WATCHDOG_TIMEOUT_MS;

static heartbeat_t app_heartbeat;


/* ========================================================================== */
/*  Private Functions                                                         */
/* ========================================================================== */
/**
 * @brief Send control commands to hardware.
 * 
 */
static void perform_controls()
{

} /* perform_controls() */

/**
 * @brief Send telemetry over RoveComm to all subscribers.
 * 
 */
static void send_telemetry()
{
    RC_write_u8(69, 420);
} /* send_telemetry() */

/**
 * @brief Emergency stop, return system to a known safe state.
 * 
 */
static void emergency_stop()
{

} /* emergency_stop() */


/* ========================================================================== */
/*  Public Functions                                                          */
/* ========================================================================== */

/**
 * @brief Initializes application software. Called once before while(1) loop in main.c.
 * 
 */
void APP_init()
{
    HAL_TIM_Base_Start_IT(MAIN_TIM_HANDLE); // Start main timer loop
    RC_CAN_init(ROVECOMM_FDCAN_HANDLE, CAN_ID);

    // Heartbeat_init(&app_heartbeat, );
} /* APP_init() */

/**
 * @brief main application processing. Called in main.c while(1) loop continuously.
 * 
 */
void APP_loop()
{

    if (control_flag)
    {
        control_flag = 0;
        perform_controls();
    }

    if (telemetry_flag)
    {
        telemetry_flag = 0;
        send_telemetry();
    }

#if (HEARTBEAT_ENABLED)
    if (heartbeat_flag)
    {
        heartbeat_flag = 0;
        /* Blink Heartbeat LED */
        Heartbeat_update(&app_heartbeat);
    }
#endif

#if (WATCHDOG_ENABLED)
    if (watchdog_time_to_starve <= 0)
    {
        /* Watchdog starved to death! */
        emergency_stop();
    }
#endif

} /* APP_loop() */


/* ========================================================================== */
/*  Callbacks                                                                 */
/* ========================================================================== */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (MAIN_TIM_HANDLE == htim)
    {
        control_divider++;
        if (control_divider >= (CONTROL_PERIOD_MS / MAIN_PERIOD_MS))
        {
            control_divider = 0;
            control_flag = 1;
        }

        telemetry_divider++;
        if (telemetry_divider >= (TELEMETRY_PERIOD_MS / MAIN_PERIOD_MS))
        {
            telemetry_divider = 0;
            telemetry_flag = 1;
        }

        heartbeat_divider++;
        if (heartbeat_divider >= (HEARTBEAT_PERIOD_MS / MAIN_PERIOD_MS))
        {
            heartbeat_divider = 0;
            heartbeat_flag = 1;
        }

        watchdog_time_to_starve -= MAIN_PERIOD_MS; /* Watchdog gets more hungry */
    }
} /* HAL_TIM_PeriodElapsedCallback() */

/**
 * @brief RoveComm CAN receive callback. Processes incoming data from RoveComm.
 * 
 * @param header 
 * @param payload 
 */
void RC_FunctionCallBack(CAN_ID_h header, CAN_payload_h payload)
{
    watchdog_time_to_starve = WATCHDOG_TIMEOUT_MS; /* Feed watchdog */

    switch (header.header.data_ID)
    {
        /* Process RoveComm packet */
    }
} /* RC_FunctionCallBack */