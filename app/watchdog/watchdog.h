#ifndef WATCHDOG_H
#define WATCHDOG_H

/*==============================================================================
 * watchdog.h
 * Software watchdog : resets the system if no state change happens
 * within 60 seconds.
 *==============================================================================
 */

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
