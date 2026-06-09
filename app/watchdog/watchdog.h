#ifndef WATCHDOG_H
#define WATCHDOG_H

/*==============================================================================
 * watchdog.h
 *
 * Software watchdog — resets the system if no state change happens
 * within 60 seconds.
 *
 * How to use:
 *   1. Call watchdog_init() once at startup in main.c.
 *   2. Call watchdog_kick() every time any state machine changes state.
 *   3. If 60 seconds pass with no kick → system resets automatically.
 *============================================================================*/

/* How long before the system resets if no kick arrives */
#define WATCHDOG_TIMEOUT_SEC   60

/*
 * watchdog_init
 * Call once at the very start of ctrl_task, before anything else.
 * Starts the 60-second countdown immediately.
 */
void watchdog_init(void);

/*
 * watchdog_kick
 * Call every time a state machine changes state.
 * Resets the 60-second countdown back to zero.
 */
void watchdog_kick(void);

#endif /* WATCHDOG_H */
