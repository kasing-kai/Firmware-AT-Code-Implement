#include "uart.h"
#include "debug.h"
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <string.h>

/*==============================================================================
 * Configuration
 *============================================================================*/
#define UART_NODE       DT_NODELABEL(uart1)
#define RX_BUF_SIZE     1024
#define MAX_CMDS        50

/*==============================================================================
 * Command registry
 *============================================================================*/
typedef struct {
    const char    *cmd;
    uart_cmd_cb_t  cb;
} cmd_entry_t;

static cmd_entry_t cmd_registry[MAX_CMDS];

/*==============================================================================
 * Static data
 *============================================================================*/
/* Shared semaphore : modem.c waits on this after every AT command */
struct k_sem response_sem;

static const struct device *uart_dev;
static char   rx_buf[RX_BUF_SIZE];
static size_t rx_len;
bool          cmd_success = false;

/*==============================================================================
 * UART ISR
 * Accumulates bytes until '\n', then scans the command registry.
 *============================================================================*/
static void uart_cb(const struct device *dev, void *user_data)
{
    uint8_t c;

    while (uart_irq_update(dev) && uart_irq_rx_ready(dev)) {

        uart_fifo_read(dev, &c, 1);

        /* Store character */
        if (rx_len < RX_BUF_SIZE - 1) {
            rx_buf[rx_len++] = c;
            rx_buf[rx_len]   = '\0';
        } else {
            /* Buffer overflow : reset and keep reading */
            rx_len = 0;
        }

        /* End of modem line */
        if (c == '\n') {
            rx_buf[rx_len] = '\0';

            /* Strip CR/LF */
            rx_buf[strcspn(rx_buf, "\r\n")] = '\0';

            /* Scan registered commands */
            for (int i = 0; i < MAX_CMDS; i++) {
                if (cmd_registry[i].cmd &&
                    strstr(rx_buf, cmd_registry[i].cmd)) {

                    uint16_t cmd_len = strlen(cmd_registry[i].cmd);
                    cmd_registry[i].cb(cmd_registry[i].cmd,
                                       rx_buf + cmd_len);

                    if (strstr(rx_buf, "OK") != NULL) {
                        cmd_success = true;
                        break;
                    } else if (strstr(rx_buf, "ERROR") != NULL) {
                        cmd_success = false;
                        break;
                    }
                }
            }

            /* Reset buffer for next line */
            rx_len = 0;
            memset(rx_buf, 0, sizeof(rx_buf));
        }
    }
}

/*==============================================================================
 * Public API
 *============================================================================*/
int uart_init(void)
{
    uart_dev = DEVICE_DT_GET(UART_NODE);

    if (!device_is_ready(uart_dev)) {
        DEBUG("UART not ready\n");
        return -1;
    }

    uart_irq_callback_user_data_set(uart_dev, uart_cb, NULL);
    uart_irq_rx_enable(uart_dev);

    k_sem_init(&response_sem, 0, 1);

    DEBUG("UART initialized\n");
    return 0;
}

bool uart_send_cmd(const char *cmd, k_timeout_t timeout)
{
    int ret;

    k_sem_reset(&response_sem);
    cmd_success = false;
    rx_len      = 0;

    DEBUG("TX: %s\n", cmd);
    memset(rx_buf, 0, sizeof(rx_buf));

    /* Send command bytes */
    for (int i = 0; cmd[i]; i++) {
        uart_poll_out(uart_dev, cmd[i]);
    }
    /* Modem expects CR terminator */
    uart_poll_out(uart_dev, '\r');

    /* Wait for response_sem (given by OK/ERROR callback) */
    ret = k_sem_take(&response_sem, timeout);
    if (ret < 0) {
        DEBUG("Response timeout: %s\n", cmd);
        return false;
    }
    return cmd_success;
}

const struct device *uart_get_device(void)
{
    return uart_dev;
}

cmd_reg_error_t uart_register_cmd(const char *cmd, uart_cmd_cb_t cb)
{
    if (!cmd || !cb) {
        return CMD_INVALID_PARAM;
    }

    for (int i = 0; i < MAX_CMDS; i++) {
        if (cmd_registry[i].cmd == NULL) {
            cmd_registry[i].cmd = cmd;
            cmd_registry[i].cb  = cb;
            return CMD_OK;
        } else if (strcmp(cmd_registry[i].cmd, cmd) == 0) {
            return CMD_EXIST;
        }
    }
    return CMD_FULL;
}
