/*
 * ctrl_task.c
 *
 * The supervisor task — runs first and controls everything else.
 * It powers on the modem, starts the other tasks in the right order, and reacts to their status reports.
 */

#include "ctrl_task.h"
#include "queue.h"
#include "uart.h"
#include "led.h"
#include "debug.h"
#include "modem.h"
#include "watchdog.h"
#include <zephyr/kernel.h>

/*==============================================================================
 * Forward declarations
 * These functions are defined in gnss_task.c and lte_task.c
 *============================================================================*/
extern void gnss_task_start(void);
extern void lte_task_start(void);

/*==============================================================================
 * ctrl_event_queue
 * gnss_task and lte_task post status reports here.
 * ctrl_task reads from this queue in its main loop.
 *============================================================================*/
K_MSGQ_DEFINE(ctrl_event_queue,
              sizeof(ctrl_event_t),
              8,    /* hold up to 8 events */
              4);   /* 4-byte alignment    */

/*==============================================================================
 * Control task states
 *============================================================================*/
typedef enum {
    CTRL_ST_WAITING_FOR_GNSS,  /* GNSS task is starting up     */
    CTRL_ST_WAITING_FOR_LTE,   /* LTE task is starting up      */
    CTRL_ST_RUNNING,           /* everything working normally  */
} ctrl_state_t;

static ctrl_state_t  current_state = CTRL_ST_WAITING_FOR_GNSS;




/*==============================================================================
 * calculate_checksum
 * XOR every byte of the payload together.
 * Example: byte0=0x4A, byte1=0x31 → checksum = 0x4A ^ 0x31 = 0x7B
 * The receiver does the same — if one bit flipped in transit, result differs.
 *============================================================================*/
static uint8_t calculate_checksum(const gps_payload_t *payload)
{
    uint8_t checksum = 0;
    /* XOR the checksum with the header fields */
    checksum ^= PACKET_CMD_GPS;
    checksum ^= PACKET_CTRL_NONE;
    checksum ^= sizeof(gps_payload_t);
    return checksum;
}

/*==============================================================================
 * build_packet
 * Fill all fields of the packet and compute the checksum.
 *============================================================================*/
void build_packet(app_packet_t *packet,
                  uint8_t  move_type,
                  uint32_t timestamp,
                  int32_t  latitude,
                  int32_t  longitude,
                  uint16_t speed,
                  int8_t   temperature,
                  uint8_t  fix_status,
                  uint16_t packet_number)
{
    /* Zero everything first — clears any garbage in padding bytes */
    memset(packet, 0, sizeof(*packet));

    /* Fill payload fields */
    packet->payload.move_type       = move_type;
    packet->payload.timestamp_unix  = timestamp;
    packet->payload.latitude        = latitude;
    packet->payload.longitude       = longitude;
    packet->payload.speed           = speed;
    packet->payload.temperature     = temperature;
    packet->payload.gnss_fix_status = fix_status;
    packet->payload.packet_number   = packet_number;

    /* Fill header — checksum must come after payload is ready */
    packet->cmd      = PACKET_CMD_GPS;
    packet->control  = PACKET_CTRL_NONE;
    packet->length   = sizeof(gps_payload_t);         /* always 19 */
    packet->checksum = calculate_checksum(&packet->payload);

}

/*==============================================================================
 * serialize_packet
 * Write every field byte by byte into buf, big-endian order.
 * Multi-byte fields are split into high byte and low byte.
 *============================================================================*/
int serialize_packet(uint8_t *buf, const app_packet_t *packet)
{
    int position = 0;  /* current write position in buf */

    /*  Header (5 bytes)  */
    buf[position++] = packet->cmd;
    buf[position++] = packet->control;
    buf[position++] = (uint8_t)(packet->length >> 8);    /* high byte */
    buf[position++] = (uint8_t)(packet->length & 0xFF);  /* low byte  */
    buf[position++] = packet->checksum;

    /* Payload (19 bytes) */

    /* move_type — 1 byte, no byte-order needed */
    buf[position++] = packet->payload.move_type;

    /* timestamp — 4 bytes, big-endian */
    buf[position++] = (uint8_t)(packet->payload.timestamp_unix >> 24);
    buf[position++] = (uint8_t)(packet->payload.timestamp_unix >> 16);
    buf[position++] = (uint8_t)(packet->payload.timestamp_unix >>  8);
    buf[position++] = (uint8_t)(packet->payload.timestamp_unix);

    /* latitude — 4 bytes, big-endian */
    buf[position++] = (uint8_t)((uint32_t)packet->payload.latitude >> 24);
    buf[position++] = (uint8_t)((uint32_t)packet->payload.latitude >> 16);
    buf[position++] = (uint8_t)((uint32_t)packet->payload.latitude >>  8);
    buf[position++] = (uint8_t)((uint32_t)packet->payload.latitude);

    /* longitude — 4 bytes, big-endian */
    buf[position++] = (uint8_t)((uint32_t)packet->payload.longitude >> 24);
    buf[position++] = (uint8_t)((uint32_t)packet->payload.longitude >> 16);
    buf[position++] = (uint8_t)((uint32_t)packet->payload.longitude >>  8);
    buf[position++] = (uint8_t)((uint32_t)packet->payload.longitude);

    /* speed — 2 bytes, big-endian */
    buf[position++] = (uint8_t)(packet->payload.speed >> 8);
    buf[position++] = (uint8_t)(packet->payload.speed);

    /* temperature — 1 byte */
    buf[position++] = (uint8_t)packet->payload.temperature;

    /* gnss_fix_status — 1 byte */
    buf[position++] = packet->payload.gnss_fix_status;

    /* packet_number — 2 bytes, big-endian */
    buf[position++] = (uint8_t)(packet->payload.packet_number >> 8);
    buf[position++] = (uint8_t)(packet->payload.packet_number);

    return position;  /* always 24 */
}


/*==============================================================================
 * ctrl_handle_event
 * Reacts to status reports from gnss_task and lte_task.
 *============================================================================*/
static void ctrl_handle_event(ctrl_event_t event)
{
    gnss_event_t gnss_event;
    lte_event_t  lte_event;

    switch (current_state) {

    /* Control State */
    case CTRL_ST_WAITING_FOR_GNSS:

        if (event == CTRL_EVT_GNSS_READY) {
            /* GNSS is working — now start LTE */
            DEBUG("[CTRL] GNSS ready, starting LTE task\n");
            lte_task_start();
            lte_event = LTE_EVT_START;
            k_msgq_put(&lte_event_queue, &lte_event, K_NO_WAIT);
            current_state = CTRL_ST_WAITING_FOR_LTE;

        } else if (event == CTRL_EVT_GNSS_FAILED) {
            /* GNSS failed — kick it to try again */
            DEBUG("[CTRL] GNSS failed, restarting\n");
            gnss_event = GNSS_EVT_START;
            k_msgq_put(&gnss_event_queue, &gnss_event, K_NO_WAIT);
        }
        break;

    /*==========================================================================
     * WAITING_FOR_LTE — LTE task is running, not ready yet
     *========================================================================*/
    case CTRL_ST_WAITING_FOR_LTE:

        if (event == CTRL_EVT_LTE_READY) {
            /* Both GNSS and LTE are working */
            DEBUG("[CTRL] LTE ready, system is running\n");
            led_green_update(true);
            current_state = CTRL_ST_RUNNING;
        } else if (event == CTRL_EVT_LTE_FAILED) {
            /* LTE failed — lte_task handles its own 5s retry, just log it */
            DEBUG("[CTRL] LTE failed, lte_task will retry automatically\n");
            led_red_update(true);
        }
        break;

    /*==========================================================================
     * RUNNING — normal operation
     * Both tasks are running. React to failures by re-kicking the right task.
     *========================================================================*/
    case CTRL_ST_RUNNING:

        if (event == CTRL_EVT_GNSS_FAILED) {
            DEBUG("[CTRL] GNSS stopped working, restarting it\n");
            gnss_event = GNSS_EVT_START;
            k_msgq_put(&gnss_event_queue, &gnss_event, K_NO_WAIT);

        } else if (event == CTRL_EVT_LTE_FAILED) {
            /* lte_task handles retry — just update the LED */
            DEBUG("[CTRL] LTE lost connection, lte_task is retrying\n");
            led_red_update(true);

        } else if (event == CTRL_EVT_LTE_READY) {
            /* LTE reconnected after a drop */
            DEBUG("[CTRL] LTE reconnected\n");
            led_green_update(true);
        }
        break;

    default:
        break;
    }
}

/*==============================================================================
 * Thread settings
 *============================================================================*/
#define CTRL_THREAD_STACK_SIZE   1024
#define CTRL_THREAD_PRIORITY     3    /* higher than gnss and lte tasks */

K_THREAD_STACK_DEFINE(ctrl_thread_stack, CTRL_THREAD_STACK_SIZE);
static struct k_thread ctrl_thread;

/*==============================================================================
 * ctrl_thread_main
 * Runs the startup sequence, then enters the event loop.
 *============================================================================*/
static void ctrl_thread_main(void *arg1, void *arg2, void *arg3)
{
    ARG_UNUSED(arg1);
    ARG_UNUSED(arg2);
    ARG_UNUSED(arg3);

    uart_init();
    DEBUG("[CTRL] UART initialized\n");

    debug_init();
    DEBUG("[CTRL] System starting\n");

    // watchdog_init();
    // DEBUG("[CTRL] Watchdog initialized\n");

    led_init();
    DEBUG("[CTRL] LEDs initialized\n");

    led_red_update(true);

    DEBUG("[CTRL] Powering on modem\n");
    int result = modem_power();
    if (result < 0) {
        DEBUG("[CTRL] ERROR: Modem failed to power on. Halting.\n");
        while (1) {
            k_sleep(K_SECONDS(5));  /* nothing we can do without the modem */
        }
    }
    watchdog_kick();
    DEBUG("[CTRL] Modem is ready\n");

    queue_init();

    gnss_task_start();
    watchdog_kick();
    // gnss_event_t gnss_start = GNSS_EVENT_START;
    // k_msgq_put(&gnss_event_queue, &gnss_start, K_NO_WAIT);
    DEBUG("[CTRL] GNSS task started, waiting for GPS lock\n");

    /* LTE task is NOT started here.
     * We wait for CTRL_EVENT_GNSS_READY before starting LTE.
     * This ensures GPS is working before we try to send anything. */
    ctrl_event_t event;
    while (1) {
        /* Sleep until gnss_task or lte_task sends us a status report */
        if (k_msgq_get(&ctrl_event_queue, &event, K_FOREVER) == 0) {
            watchdog_kick();
            ctrl_handle_event(event);
        }
    }
}

/*==============================================================================
 * ctrl_task_start
 * Called by main.c — the only thing main.c does.
 *============================================================================*/

 void ctrl_task_start(void)
{
    k_thread_create(&ctrl_thread,
                    ctrl_thread_stack,
                    K_THREAD_STACK_SIZEOF(ctrl_thread_stack),
                    ctrl_thread_main,
                    NULL, NULL, NULL,
                    CTRL_THREAD_PRIORITY,
                    0,
                    K_NO_WAIT);
    k_thread_name_set(&ctrl_thread, "ctrl_task");
}


