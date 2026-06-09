#ifndef DEBUG_H
#define DEBUG_H

#include <stdbool.h>

void debug_init(void);
void debug_enable(bool enable);
void debug_log(const char *fmt, ...);

/* Shorthand macro used everywhere in the project */
#define DEBUG(fmt, ...) debug_log(fmt, ##__VA_ARGS__)

#endif /* DEBUG_H */
