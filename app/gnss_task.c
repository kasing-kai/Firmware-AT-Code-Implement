/*
 * gnss_task.c
 *
 * This task reads GPS data from the modem every 20 seconds,
 * builds a 24-byte packet, and puts it in the shared queue.
 * It also sends status updates to ctrl_task so it can kick the watchdog
 * and manage the LTE task.
 * The main loop is a state machine that reacts to events from timers and modem calls.
 * 
 */

#include "ctrl_task.h"
#include "queue.h"
#include "modem.h"
#include "debug.h"
#include "watchdog.h"
#include <zephyr/kernel.h>


/*==============================================================================
 * Thread settings
 *============================================================================*/
#define USE_MOCK_GNSS               0 /* if 1, ignore modem and return fake GPS data for testing */
#define MOCK_GPRMC                  "$GPRMC,082345.00,A,1134.1234,N,10452.5678,E,000.5,123.4,040626,001.2,W,A*7A"

#define GNSS_READ_FAIL_RETRIES      5      /* if GPS read fails, retry up to 5 times */

#define GNSS_THREAD_STACK_SIZE      2048
#define GNSS_THREAD_PRIORITY        5


K_THREAD_STACK_DEFINE(gnss_thread_stack, GNSS_THREAD_STACK_SIZE);
static struct k_thread gnss_thread;

/*==============================================================================
 * Event queue for this task
 * ctrl_task sends GNSS_EVENT_START here to begin.
 * The timer and callbacks also post events here.
 *============================================================================*/
K_MSGQ_DEFINE(gnss_event_queue,
              sizeof(gnss_event_t),
              8,    /* hold up to 8 events at once */
              4);   /* 4-byte alignment            */

/*==============================================================================
 * Task state variables
 * These live for the whole program — they remember where we are between events.
 *============================================================================*/
static gnss_state_t             current_state  = GNSS_ST_IDLE;    

static struct simcom_gnss_data  raw_gps_data;   // filled by mdm_query_gnss_data 
static app_packet_t             current_packet;   // built packet, ready for queue
static uint16_t                 packet_counter = 0; // counts up for each packet
static uint8_t                  gnss_read_retries = 0; // counts retried reading GPS after a failure


/*==============================================================================
 * send_event_to_self
 * Post an event to this task's own queue.
 * Used instead of calling the handler directly — keeps the call stack flat.
 * Safe to call from timer callbacks (interrupt context).
 *============================================================================*/
static void send_event_to_self(gnss_event_t event)
{
    k_msgq_put(&gnss_event_queue, &event, K_NO_WAIT);
}

/*==============================================================================
 * Twenty-second read timer
 * Fires every GNSS_READ_EVERY_MS milliseconds.
 * Cannot call modem functions here (interrupt context) — just sends an event.
 *============================================================================*/
static struct k_timer read_gnss_timer;

static void read_gnss_timer_fired(struct k_timer *timer)
{
    ARG_UNUSED(timer);
    send_event_to_self(GNSS_EVT_TIMER_FIRED);
}

/*==============================================================================
 * GNSS State Machine
 * Called every time an event arrives.
 * Outer switch = current state. Inner switch = what event arrived.
 *============================================================================*/
static void gnss_handle_event(gnss_event_t event)
{
    int result;

    switch (current_state) {

        /* STATE 1 : IDLE — doing nothing, waiting for ctrl_task to say start */
        case GNSS_ST_IDLE:
            DEBUG("[GNSS] State: IDLE, Event: %d\n", event);
            
            switch (event) {

                case GNSS_EVT_START:
                    DEBUG("[GNSS] Starting up\n");
                    current_state = GNSS_ST_POWER_UP;
                    watchdog_kick();
                    /* Modem is already on (ctrl_task powered it), skip power step */
                    send_event_to_self(GNSS_EVT_POWER_OK);
                break;

                default:
                break;
            }
            break;

        /* STATE 2 : POWER_UP — powering up the GNSS module */
        case GNSS_ST_POWER_UP:
            DEBUG("[GNSS] State: POWER_UP, Event: %d\n", event);

            switch (event) {

                case GNSS_EVT_POWER_OK:
                    DEBUG("[GNSS] Modem is on, starting GNSS engine\n");

                    current_state = GNSS_ST_GNSS_INIT;
                    watchdog_kick();
                    result = mdm_open_gnss();
                    if (result == 0) {
                        send_event_to_self(GNSS_EVT_GNSS_OK);
                    } else {
                        send_event_to_self(GNSS_EVT_FAILED);
                    }
                break;

                case GNSS_EVT_FAILED:
                    DEBUG("[GNSS] Power-up failed, going back to IDLE\n");
                    current_state = GNSS_ST_IDLE;
                    send_event_to_self(GNSS_EVT_START);
                break;

                default:
                break;
            }
            break;

        /* STATE 3 : GNSS_INIT — initializing the GNSS engine */
        case GNSS_ST_GNSS_INIT:
            DEBUG("[GNSS] State: GNSS_INIT, Event: %d\n", event);

            switch (event) {

                case GNSS_EVT_GNSS_OK: 
                    DEBUG("[GNSS] GPS engine ready, starting 20-second timer\n");
                    current_state = GNSS_ST_READY;
                    watchdog_kick();

                    /* Tell ctrl_task that GNSS is working */
                    ctrl_event_t report = CTRL_EVT_GNSS_READY;
                    k_msgq_put(&ctrl_event_queue, &report, K_NO_WAIT);

                    /* Start the 20-second periodic timer */
                    k_timer_start(&read_gnss_timer,
                                K_MSEC(GNSS_READ_EVERY_MS),   /* first fire */
                                K_MSEC(GNSS_READ_EVERY_MS));  /* repeat     */
                break;

                case GNSS_EVT_FAILED:
                    DEBUG("[GNSS] GNSS engine failed, retrying in 3 seconds\n");
                    k_sleep(K_SECONDS(3));
                    result = mdm_open_gnss();
                    if(result == 0){
                        send_event_to_self(GNSS_EVT_GNSS_OK);
                    } 
                    else{
                        send_event_to_self(GNSS_EVT_FAILED);
                    }
                break;

                default:
                break;
            }
            break;

        /* STATE 4 : READY — GNSS is ready, waiting for timer to fire */
        case GNSS_ST_READY:
            DEBUG("[GNSS] State: READY, Event: %d\n", event);

            switch (event) {

                /* Timer fired — read GPS data */
                case GNSS_EVT_TIMER_FIRED:
                    DEBUG("[GNSS] Timer fired, reading GPS\n");
                    current_state = GNSS_ST_READ;
                    watchdog_kick();
                    memset(&raw_gps_data, 0, sizeof(raw_gps_data));

                #if USE_MOCK_GNSS
                    {
                        /* Copy mock sentence into a buffer — parse_gps_data modifies the string */
                        char mock_buf[128];
                        strncpy(mock_buf, MOCK_GPRMC, sizeof(mock_buf));
                        mock_buf[sizeof(mock_buf) - 1] = '\0';

                        /* temperature */
                        

                        /* Skip the "$GPRMC" prefix — parse_gps_data expects args after prefix */
                        char *args = mock_buf + strlen("$GPRMC");
                        
                        int result = parse_gps_data(args, &raw_gps_data);
                        if (result == 0) {
                            raw_gps_data.temperature = 2500; /* 25°C in hundredths, for testing */
                            DEBUG("[GNSS] Mock GPS parsed: ts=%u lat=%d lon=%d speed=%d temperature=%d\n",
                                raw_gps_data.timestamp_unix,
                                raw_gps_data.lat,
                                raw_gps_data.lon,
                                raw_gps_data.speed,
                                raw_gps_data.temperature);
                            send_event_to_self(GNSS_EVT_READ_OK);
                        } else {
                            DEBUG("[GNSS] Mock GPS parse failed\n");
                            send_event_to_self(GNSS_EVT_READ_FAILED);
                        }
                    }
                #else
                    {
                        int result = mdm_query_gnss_data(&raw_gps_data);
                        if (result == 0 && raw_gps_data.fix_status == 1) {
                            send_event_to_self(GNSS_EVT_READ_OK);
                        } else {
                            DEBUG("[GNSS] No GPS fix yet\n");
                            send_event_to_self(GNSS_EVT_READ_FAILED);
                        }
                    }
                #endif
                    break;
                default:
                break;
            }
        break;

        /* STATE 5 : READ — reading GPS data */
        case GNSS_ST_READ:
            DEBUG("[GNSS] State: READ, Event: %d\n", event);
            switch (event) {

                case GNSS_EVT_READ_OK:
                    DEBUG("[GNSS] Got fix: timestamp=%u, latitude=%d, longitude=%d, speed=%d, temperature=%d\n",
                        raw_gps_data.timestamp_unix,
                        raw_gps_data.lat,
                        raw_gps_data.lon,
                        raw_gps_data.speed,
                        raw_gps_data.temperature);

                    gnss_read_retries = 0;
                    current_state = GNSS_ST_PRE_PACKET;
                    watchdog_kick();
                    send_event_to_self(GNSS_EVT_PACKET_READY);
                break;

                case GNSS_EVT_READ_FAILED:
                    
                    gnss_read_retries++; // increase retry count
                    
                    DEBUG("[GNSS] Read failed, attempt %u/%u\n", gnss_read_retries, GNSS_READ_FAIL_RETRIES);
                    if (gnss_read_retries < GNSS_READ_FAIL_RETRIES) {
                        /* Still have retries left — wait 1s and try again */
                        DEBUG("[GNSS] Retrying...\n");
                        k_sleep(K_SECONDS(1));
                        watchdog_kick();

                        result = mdm_query_gnss_data(&raw_gps_data);
                        if (result == 0 && raw_gps_data.fix_status == 1) {
                            send_event_to_self(GNSS_EVT_READ_OK);
                        } else {
                            send_event_to_self(GNSS_EVT_READ_FAILED);
                        }

                    } else {
                        /* GNSS retry fail, send empty data packet */
                        DEBUG("[GNSS] Max retries reached, sending empty data\n");
                        gnss_read_retries = 0;

                        /* Mark as no-fix so downstream knows data is unreliable */
                        raw_gps_data.fix_status = 0;
                        
                        current_state = GNSS_ST_PRE_PACKET;
                        watchdog_kick();
                        send_event_to_self(GNSS_EVT_PACKET_READY);
                    }
                break;

                default:
                break;
            }
        break;

        /* STATE 6 : PRE_PACKET — preparing packet */
        case  GNSS_ST_PRE_PACKET:
            DEBUG("[GNSS] State: PRE_PACKET, Event: %d\n", event);

            switch (event) {

                case GNSS_EVT_PACKET_READY:
                    build_packet(
                        &current_packet,
                        0x01,                                    /* move_type: moving  */
                        raw_gps_data.timestamp_unix,             /* timestamp          */
                        raw_gps_data.lat,                        /* latitude           */
                        raw_gps_data.lon,                        /* longitude          */
                        raw_gps_data.speed,                      /* speed              */
                        (int8_t)(raw_gps_data.temperature/100),  /* temperature        */
                        raw_gps_data.fix_status,                 /* 1 = has fix        */
                        packet_counter++                         /* sequence number    */
                    );
                    DEBUG("[GNSS] Packet #%u built\n", packet_counter - 1);
                    current_state = GNSS_ST_Q_PACKET;
                    watchdog_kick();
                    send_event_to_self(GNSS_EVT_SAVE_OK);
                break;

                case GNSS_EVT_SAVE_FAILED:
                //     DEBUG("[GNSS] Failed to build packet\n");
                //     current_state = GNSS_ST_READY; /* skip this packet, wait for next timer */
                //     watchdog_kick();
                //     break;

                default:
                break;
            }
        break;

        /* STATE 7 : Q_PACKET — saving packet to queue */
        case GNSS_ST_Q_PACKET:
            DEBUG("[GNSS] State: Q_PACKET, Event: %d\n", event);

            switch (event) {

                case GNSS_EVT_SAVE_OK: {
                    int save_result = queue_save_packet(&current_packet);

                    if (save_result == 0) {
                        DEBUG("[GNSS] Packet saved to queue (%u waiting)\n", queue_count());
                        current_state = GNSS_ST_READY;
                        watchdog_kick();
                        lte_event_t lte_ev = LTE_EVT_DRAIN_QUEUE;
                        k_msgq_put(&lte_event_queue, &lte_ev, K_NO_WAIT);
                    } else {
                        DEBUG("[GNSS] Queue is full, will retry in 500ms\n");
                        send_event_to_self(GNSS_EVT_QUEUE_FULL);
                    }
                break;
                }

                case GNSS_EVT_QUEUE_FULL:
                    /* Queue full — give LTE task time to drain it, then retry */
                    k_sleep(K_MSEC(500));
                    send_event_to_self(GNSS_EVT_SAVE_OK);
                    break;

                default:
                    break;
                }
            break;

        default:
            DEBUG("[GNSS] Unknown state %d, ignoring event %d\n", current_state, event);
        break;
    }
}

/*==============================================================================
 * gnss_thread_main
 * The thread loop — sleeps until an event arrives, then handles it.
 * K_FOREVER means: do not waste CPU, sleep until something happens.
 *============================================================================*/
static void gnss_thread_main(void *arg1, void *arg2, void *arg3)
{
    ARG_UNUSED(arg1);
    ARG_UNUSED(arg2);
    ARG_UNUSED(arg3);

    DEBUG("[GNSS] Thread started\n");

    /* Timer must be initialised inside the thread, not at global scope */
    k_timer_init(&read_gnss_timer, read_gnss_timer_fired, NULL);

    send_event_to_self(GNSS_EVT_START);  /* start the state machine */

    gnss_event_t event;
    while (1) {
        /* Sleep until an event arrives */
        if (k_msgq_get(&gnss_event_queue, &event, K_FOREVER) == 0) {
            DEBUG("[GNSS] Event: %d in State: %d\n", event, current_state);
            gnss_handle_event(event);
        }
    }
}

/*==============================================================================
 * gnss_task_start
 * Called once by ctrl_task to create the thread.
 *============================================================================*/
void gnss_task_start(void)
{
    k_thread_create(&gnss_thread,
                    gnss_thread_stack,
                    K_THREAD_STACK_SIZEOF(gnss_thread_stack),
                    gnss_thread_main,
                    NULL, NULL, NULL,
                    GNSS_THREAD_PRIORITY,
                    0,
                    K_NO_WAIT);
    k_thread_name_set(&gnss_thread, "gnss_task");
}
