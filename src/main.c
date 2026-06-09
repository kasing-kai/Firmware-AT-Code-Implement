#include <zephyr/kernel.h>
#include "ctrl_task.h"
#include "watchdog.h"
#include "debug.h"

extern void ctrl_task_start(void);

int main(void)
{

    DEBUG("========== SYSTEM BOOT =========\n");

    watchdog_init();
    DEBUG("[CTRL] Watchdog initialized\n");

    ctrl_task_start();
    while (1) {
        k_sleep(K_SECONDS(1));
    }
    return 0;
}
