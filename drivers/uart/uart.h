#ifndef UART_H
#define UART_H

#include <stdbool.h>
#include <zephyr/kernel.h>

/* Semaphore used by modem.c to wait for AT responses */
extern struct k_sem response_sem;

typedef void (*uart_cmd_cb_t)(const char *cmd, const char *args);

typedef enum {
    CMD_OK            =  0,
    CMD_FULL          = -1,
    CMD_EXIST         = -2,
    CMD_INVALID_PARAM = -3,
} cmd_reg_error_t;

int uart_init(void);
bool uart_send_cmd(const char *str, k_timeout_t timeout);
cmd_reg_error_t uart_register_cmd(const char *cmd, uart_cmd_cb_t cb);
const struct device *uart_get_device(void);

#endif /* UART_H */
