#include "debug.h"
#include <zephyr/sys/printk.h>
#include <stdarg.h>

static bool debug_enabled = true;

void debug_init(void)
{
    printk("[DEBUG] Debug initialized\n");
}

void debug_enable(bool enable)
{
    debug_enabled = enable;
}

void debug_log(const char *fmt, ...)
{
    if (!debug_enabled) return;

    va_list args;
    va_start(args, fmt);
    printk("[DEBUG] ");
    vprintk(fmt, args);
    va_end(args);
}
