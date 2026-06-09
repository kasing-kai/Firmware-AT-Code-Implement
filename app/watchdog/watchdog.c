#include "watchdog.h"
#include "debug.h"
#include <zephyr/kernel.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/device.h>

/*==============================================================================
 * Zephyr hardware watchdog
 * Uses the built-in WDT peripheral on nRF52840
 *============================================================================*/
#define WDT_NODE        DT_NODELABEL(wdt0)   /* nRF52840 watchdog node */
#define WDT_TIMEOUT_MS  60000                /* 60 seconds             */

static const struct device *wdt_dev;
static int  wdt_channel_id;

/*==============================================================================
 * watchdog_init
 * Sets up the hardware watchdog with a 60-second timeout.
 * Call once at startup before anything else.
 *============================================================================*/
void watchdog_init(void)
{
    wdt_dev = DEVICE_DT_GET(WDT_NODE);

    if (!device_is_ready(wdt_dev)) {
        DEBUG("[WATCHDOG] Hardware WDT not ready!\n");
        return;
    }

    /* Configure watchdog timeout */
    struct wdt_timeout_cfg wdt_config = {
        .flags          = WDT_FLAG_RESET_SOC,  /* reset whole chip on timeout */
        .window.min     = 0,                   /* no minimum feed interval    */
        .window.max     = WDT_TIMEOUT_MS,      /* must feed within 60 seconds */
    };

    /* Install timeout — returns channel id */
    wdt_channel_id = wdt_install_timeout(wdt_dev, &wdt_config);
    if (wdt_channel_id < 0) {
        DEBUG("[WATCHDOG] Failed to install timeout: %d\n", wdt_channel_id);
        return;
    }

    /* Start the watchdog — cannot be stopped after this */
    int ret = wdt_setup(wdt_dev, WDT_OPT_PAUSE_HALTED_BY_DBG);
    if (ret < 0) {
        DEBUG("[WATCHDOG] Failed to start: %d\n", ret);
        return;
    }

    DEBUG("[WATCHDOG] Hardware watchdog started (%d ms timeout)\n", WDT_TIMEOUT_MS);
    // DEBUG("[WATCHDOG] Hardware watchdog started\n");
}

/*==============================================================================
 * watchdog_kick
 * Feed the watchdog — resets the 60-second countdown.
 * Call every time a state machine changes state.
 *============================================================================*/
void watchdog_kick(void)
{
    if (!device_is_ready(wdt_dev)) return;

    wdt_feed(wdt_dev, wdt_channel_id);
    DEBUG("[WATCHDOG] Feeding 60s timeout\n");
}