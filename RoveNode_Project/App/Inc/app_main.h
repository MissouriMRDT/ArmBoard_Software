/**
 * @file app_main.h
 * @author <YOUR_NAME>
 * @brief <BRIEF_FILE_DESCRIPTION>
 * @version 2027_Rev1
 * @date 2026-12-02
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#ifndef APP_MAIN_H
#define APP_MAIN_H

/* ========================================================================== */
/*  Public Types                                                              */
/* ========================================================================== */


/* ========================================================================== */
/*  Public Functions                                                          */
/* ========================================================================== */

/**
 * @brief Initializes application software. Called once before while(1) loop in main.c.
 * 
 */
void APP_init();

/**
 * @brief main application processing. Called in main.c while(1) loop.
 * 
 */
void APP_loop();

#endif /* APP_MAIN_H */