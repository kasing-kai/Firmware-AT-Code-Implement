/*
 * lte_task.c
 *
 * This task connects to the 4G network, connects to the MQTT broker,
 * then takes GPS packets from the queue and publishes them.
 *
 */

#include "ctrl_task.h"
#include "queue.h"
#include "modem.h"
#include "led.h"
#include "debug.h"
#include "watchdog.h"
#include <zephyr/kernel.h>
#include <string.h>
#include <stdio.h>

/*==============================================================================
 * Thread settings
 *============================================================================*/
#define LTE_THREAD_STACK_SIZE   3072
#define LTE_THREAD_PRIORITY     5

K_THREAD_STACK_DEFINE(lte_thread_stack, LTE_THREAD_STACK_SIZE); // increased stack size for MQTT operations
static struct k_thread lte_thread;

/*==============================================================================
 * Event queue for this task
 * ctrl_task sends LTE_EVENT_START here to begin.
 *============================================================================*/
K_MSGQ_DEFINE(lte_event_queue,
              sizeof(lte_event_t),
              19,    /* hold up to 19 events at once */
              4);   /* 4-byte alignment            */

/*==============================================================================
 * MQTT broker connection details — from ctrl_task.h
 *============================================================================*/
static const struct simcom_mqtt_param broker_settings = {
    .url      = MQTT_BROKER_URL,
    .port     = MQTT_BROKER_PORT,
    .username = MQTT_BROKER_USER,
    .password = MQTT_BROKER_PASS,
};

/*==============================================================================
 * Task state variables
 *============================================================================*/
static lte_state_t current_state = LTE_ST_IDLE;
// static lte_state_t state_before_suspend = LTE_ST_IDLE;

/* Buffers for serialising and hex-encoding the packet before sending */
static uint8_t raw_bytes[sizeof(app_packet_t)];          /* 24 binary bytes */
static char    hex_string[sizeof(app_packet_t) * 2 + 1]; /* 48 hex chars + null */
static app_packet_t packet_to_send; 

/*==============================================================================
 * send_event_to_self
 * Post an event to this task's own queue.
 * Safe to call from timer callbacks (interrupt context).
 *============================================================================*/
static void send_event_to_self(lte_event_t event)
{
    k_msgq_put(&lte_event_queue, &event, K_NO_WAIT);
}

/*==============================================================================
 * Five-second reconnect timer
 * When MQTT disconnects, this timer waits 5 seconds then fires a reconnect event.
 * K_NO_WAIT as repeat = fires once only, not repeatedly.
 *============================================================================*/
static struct k_timer reconnect_timer;

static void reconnect_timer_fired(struct k_timer *timer)
{
    ARG_UNUSED(timer);
    send_event_to_self(LTE_EVT_MQTT_RECONNECT);
}

/*==============================================================================
 * start_reconnect_timer
 * Helper — start the 5-second retry timer.
 * Called whenever MQTT disconnects or fails to connect.
 *============================================================================*/
static void start_reconnect_timer(void)
{
    k_timer_start(&reconnect_timer,
                  K_MSEC(MQTT_RETRY_WAIT_MS),  /* fire after 5 seconds */
                  K_NO_WAIT);                   /* do not repeat        */
}

/*==============================================================================
 * LTE State Machine
 *============================================================================*/
static void lte_handle_event(lte_event_t event)
{
    int result;
    ctrl_event_t report;

    switch (current_state) {

    
    /* STATE 1 : IDLE — doing nothing, waiting for ctrl_task to say start */
    case LTE_ST_IDLE:
        DEBUG("[LTE] State: IDLE, Event: %d\n", event);

        switch (event) {

            case LTE_EVT_START:
                DEBUG("[LTE] Starting up\n");
                current_state = LTE_ST_POWER_UP;
                watchdog_kick();
                /* Modem is already on (ctrl_task powered it), skip power step */
                send_event_to_self(LTE_EVT_POWER_OK);
                break;

            case LTE_EVT_SUSPEND:
                // state_before_suspend = current_state; //remenber current state for resume
                current_state = LTE_ST_SUSPENDED;
                watchdog_kick();
                break;

            default:
            break;
        }
        break;

    
    /* STATE 2 : POWER_UP — modem is turning on (already done by ctrl_task) */
    case LTE_ST_POWER_UP:
        DEBUG("[LTE] State: POWER_UP, Event: %d\n", event);

        switch (event) {

            case LTE_EVT_POWER_OK:
                DEBUG("[LTE] Modem is on, connecting to network\n");
                current_state = LTE_ST_CONNECTING_LTE;
                watchdog_kick();
                result = mdm_lte_init(MODE_4G);
                if (result == 0){
                    send_event_to_self(LTE_EVT_LTE_CONNECTED);
                } else {
                    send_event_to_self(LTE_EVT_FAILED);
                }
                break;

            case LTE_EVT_FAILED:
                DEBUG("[LTE] Power-up failed, going back to IDLE\n");
                current_state = LTE_ST_IDLE;
                watchdog_kick();
                send_event_to_self(LTE_EVT_START);
                break;

            case LTE_EVT_SUSPEND:
                // state_before_suspend = current_state;
                current_state = LTE_ST_SUSPENDED;
                watchdog_kick();
                break;

            default:
            break;
        }
        break;
    
    /* STATE 3 : CONNECTING_LTE — registering to the 4G/3G/2G network */
    // mdm_lte_init() handles all the waiting for CEREG internally.
    case LTE_ST_CONNECTING_LTE:
        DEBUG("[LTE] State: CONNECTING_LTE, Event: %d\n", event);

        switch (event) {

            case LTE_EVT_LTE_CONNECTED:
                DEBUG("[LTE] Registered, connecting to MQTT broker\n");
                current_state = LTE_ST_CONNECTING_MQTT;
                watchdog_kick();
                result = mdm_open_mqtt(&broker_settings);
                if(result == 0){
                    send_event_to_self(LTE_EVT_MQTT_CONNECTED);
                } else {
                    send_event_to_self(LTE_EVT_MQTT_FAILED);
                }
                break;

            case LTE_EVT_FAILED:
                /* LTE registration failed — wait 5 seconds, try again */
                DEBUG("[LTE] Registration failed, retrying in 5s\n");
                start_reconnect_timer();
                break;

            case LTE_EVT_MQTT_RECONNECT:
                /* Timer fired — retry LTE */
                result = mdm_lte_init(MODE_4G);
                if (result == 0) {
                    send_event_to_self(LTE_EVT_LTE_CONNECTED);
                } else {
                    send_event_to_self(LTE_EVT_FAILED);
                }
                break;

            case LTE_EVT_LTE_REINIT:
                DEBUG("[LTE] Full LTE reinit requested\n");
                result = mdm_lte_init(MODE_4G);
                if (result == 0) {
                    send_event_to_self(LTE_EVT_LTE_CONNECTED);
                } else {
                    send_event_to_self(LTE_EVT_FAILED);
                }
                break;

            case LTE_EVT_SUSPEND:
                // state_before_suspend = current_state;
                current_state = LTE_ST_SUSPENDED;
                watchdog_kick();
                break;

            default:
            break;
        }
        break;

   
    /* STATE 4 : CONNECTING_MQTT — connecting to the MQTT broker */ 
    case LTE_ST_CONNECTING_MQTT:
        DEBUG("[LTE] State: CONNECTING_MQTT, Event: %d\n", event);

        switch (event) {

            case LTE_EVT_MQTT_CONNECTED:
                DEBUG("[LTE] MQTT broker connected, ready to send data\n");
                current_state = LTE_ST_MQTT_CONNECTED;
                watchdog_kick();

                /* Green LED: connected and ready */
                led_green_update(true);

                /* Tell ctrl_task that LTE + MQTT is ready */
                report = CTRL_EVT_LTE_READY;
                k_msgq_put(&ctrl_event_queue, &report, K_NO_WAIT);

                /* If GPS packets are already waiting, start sending immediately */
                if (queue_count() > 0) {
                    send_event_to_self(LTE_EVT_DRAIN_QUEUE);
                }
                break;

            case LTE_EVT_MQTT_FAILED:
            case LTE_EVT_MQTT_TIMEOUT:
                /* Connection refused or timed out — wait 5s, try again */
                DEBUG("[LTE] MQTT connect failed, retrying in 5s\n");
                led_red_update(true);
                start_reconnect_timer(); // after 5s timer will fire
                break;

            case LTE_EVT_MQTT_RECONNECT:
                /* Timer fired — retry MQTT connect */
                DEBUG("[LTE] Retrying MQTT connection\n");
                result = mdm_open_mqtt(&broker_settings);
                if (result == 0) {
                    send_event_to_self(LTE_EVT_MQTT_CONNECTED);
                } else {
                    send_event_to_self(LTE_EVT_MQTT_FAILED);
                }
                break;

            case LTE_EVT_LTE_REINIT:
                DEBUG("[LTE] Full LTE reinit from MQTT connect state\n");
                current_state = LTE_ST_CONNECTING_LTE;
                watchdog_kick();
                result = mdm_lte_init(MODE_4G);
                if (result == 0) {
                    send_event_to_self(LTE_EVT_LTE_CONNECTED);
                } else {
                    send_event_to_self(LTE_EVT_FAILED);
                }
                break;

            case LTE_EVT_SUSPEND:
                // state_before_suspend = current_state;
                current_state = LTE_ST_SUSPENDED;
                watchdog_kick();
                break;

            default:
            break;
        }
        break;

    
    /* STATE 5 : MQTT_CONNECTED — connected to broker, watching the queue for packets to send */  
    case LTE_ST_MQTT_CONNECTED:
        DEBUG("[LTE] State: MQTT_CONNECTED, Event: %d\n", event);   

        switch (event) {

            case LTE_EVT_DRAIN_QUEUE:
            case LTE_EVT_SEND_PACKET: {
                /* Try to take one packet from the queue */
                int take_result = queue_take_packet(&packet_to_send, K_NO_WAIT);

                if (take_result != 0) {
                    /* Queue is empty — go back to waiting */
                    DEBUG("[LTE] Queue empty, waiting for GPS data\n");
                    break;
                }

                /* Serialise the 24-byte binary packet in raw_bytes */
                int byte_count = serialize_packet(raw_bytes, &packet_to_send);

                /* Convert binary bytes to hex string for MQTT text payload, 24 bytes → 48 hex characters */
                // int hex_result = packet_to_hex_string(&packet_to_send, hex_string, sizeof(hex_string));

                for (int i = 0; i < byte_count; i++) {
                    sprintf(&hex_string[i * 2], "%02X", raw_bytes[i]); // convert each byte to 2 hex chars
                }
                hex_string[byte_count * 2] = '\0';

                DEBUG("[LTE] Sending packet #%u (%u left in queue)\n", packet_to_send.payload.packet_number, queue_count());

                /* Move to PUBLISHING state before calling publish */
                current_state = LTE_ST_PUBLISHING;
                watchdog_kick();

                result = mdm_publish_mqtt(1, MQTT_PUBLISH_TOPIC, hex_string);
                // result = mdm_publish_mqtt(1, MQTT_PUBLISH_TOPIC, hex_result); // publish can fail if modem is busy, try again immediately
                watchdog_kick();

                // After successful publish, explicitly continue draining:
                if (result == 0) {
                    if (queue_count() > 0) {
                        send_event_to_self(LTE_EVT_DRAIN_QUEUE);
                    }
                    send_event_to_self(LTE_EVT_SEND_OK);
                } else {
                    send_event_to_self(LTE_EVT_MQTT_LOST);
                }
                break;
            }

            case LTE_EVT_MQTT_LOST:
            case LTE_EVT_MQTT_LOST_2:
                DEBUG("[LTE] MQTT connection lost, retrying in 5s\n");
                led_red_update(true);
                current_state = LTE_ST_DISCONNECTED;
                watchdog_kick();
                mdm_close_mqtt();
                start_reconnect_timer();
                break;

            case LTE_EVT_LTE_REINIT:
                DEBUG("[LTE] LTE reinit while connected\n");
                mdm_close_mqtt();
                current_state = LTE_ST_CONNECTING_LTE;
                watchdog_kick();
                result = mdm_lte_init(MODE_4G);
                if (result == 0) {
                    send_event_to_self(LTE_EVT_LTE_CONNECTED);
                } else {
                    send_event_to_self(LTE_EVT_FAILED);
                }
                break;

            case LTE_EVT_SUSPEND:
                // state_before_suspend = current_state;
                mdm_close_mqtt();
                current_state = LTE_ST_SUSPENDED;
                watchdog_kick();
                break;

            default:
            break;
        }
        break;

    
    /* STATE 6 : PUBLISHING — one packet is being sent right now */
    case LTE_ST_PUBLISHING:
        DEBUG("[LTE] State: PUBLISHING, Event: %d\n", event);

        switch (event) {

            case LTE_EVT_SEND_OK:
                DEBUG("[LTE] Packet sent successfully\n");
                current_state = LTE_ST_MQTT_CONNECTED;
                watchdog_kick();

                /* If more packets are waiting, send the next one immediately */
                if (queue_count() > 0) {
                    send_event_to_self(LTE_EVT_DRAIN_QUEUE);
                }
                break;

            case LTE_EVT_DRAIN_QUEUE:
                /* This event can come while we're still publishing the previous packet.
                * Just ignore it — when the current publish finishes, we'll check the queue again. */
                break;

            case LTE_EVT_MQTT_LOST:
            // case LTE_EVT_MQTT_LOST_2:
                DEBUG("[LTE] Lost connection while sending, retrying in 5s\n");
                led_red_update(true);
                current_state = LTE_ST_DISCONNECTED;
                watchdog_kick();
                mdm_close_mqtt();
                start_reconnect_timer();
                break;

            case LTE_EVT_SUSPEND:
                // state_before_suspend = current_state;
                mdm_close_mqtt();
                current_state = LTE_ST_SUSPENDED;
                watchdog_kick();  
                break;

            default:
            break;
        }
        break;

    
    /* STATE 7 : DISCONNECTED — broker connection dropped, waiting for 5-second timer */
    case LTE_ST_DISCONNECTED:
        DEBUG("[LTE] State: DISCONNECTED, Event: %d\n", event);

        switch (event) {

            case LTE_EVT_MQTT_RECONNECT:
                /* 5 seconds passed — try reconnecting to broker */
                DEBUG("[LTE] Trying to reconnect to broker\n");
                current_state = LTE_ST_CONNECTING_MQTT;
                watchdog_kick();
                result = mdm_open_mqtt(&broker_settings);
                if (result == 0) {
                    send_event_to_self(LTE_EVT_MQTT_CONNECTED);
                } else { 
                    send_event_to_self(LTE_EVT_MQTT_FAILED);
                }
                break;

            case LTE_EVT_LTE_REINIT:
                DEBUG("[LTE] Full LTE reinit from disconnected state\n");
                current_state = LTE_ST_CONNECTING_LTE;
                watchdog_kick();
                result = mdm_lte_init(MODE_4G);
                if (result == 0) {
                    send_event_to_self(LTE_EVT_LTE_CONNECTED);
                } else {
                    send_event_to_self(LTE_EVT_FAILED);
                }
                break;

            case LTE_EVT_SUSPEND:
                // state_before_suspend = current_state;
                current_state = LTE_ST_SUSPENDED;
                watchdog_kick();
                break;

            default:
            break;
        }
        break;

    /* STATE 8 : SUSPENDED — waiting to be resumed */
    case LTE_ST_SUSPENDED:
        DEBUG("[LTE] State: SUSPENDED, Event: %d\n", event);

        switch (event) {

            case LTE_EVT_RESUME:
                /* Wake up — restart from LTE connection */
                DEBUG("[LTE] Waking up from suspend\n");
                current_state = LTE_ST_CONNECTING_LTE;
                watchdog_kick();
                result = mdm_lte_init(MODE_4G);
                if (result == 0) {
                    send_event_to_self(LTE_EVT_LTE_CONNECTED);
                } else {
                    send_event_to_self(LTE_EVT_FAILED);
                }
                break;

            default:
            break;
        }
        break;

    default:
        DEBUG("[LTE] Unknown state %d, ignoring event %d\n",
              current_state, event);
        break;
    }
}

/*==============================================================================
 * lte_thread_main
 * The thread loop — sleeps until an event arrives, then handles it.
 *============================================================================*/
static void lte_thread_main(void *arg1, void *arg2, void *arg3)
{
    ARG_UNUSED(arg1);
    ARG_UNUSED(arg2);
    ARG_UNUSED(arg3);

    DEBUG("[LTE] Thread started\n");

    /* Timer must be initialised inside the thread */
    k_timer_init(&reconnect_timer, reconnect_timer_fired, NULL);

    lte_event_t event;
    while (1) {
        /* Sleep until an event arrives */
        if (k_msgq_get(&lte_event_queue, &event, K_FOREVER) == 0) {
            DEBUG("[LTE] Event: %d in State: %d\n", event, current_state);
            lte_handle_event(event);
        }
    }
}

/*==============================================================================
 * lte_task_start
 * Called once by ctrl_task after GNSS reports ready.
 *============================================================================*/
void lte_task_start(void)
{
    k_thread_create(&lte_thread,
                    lte_thread_stack,
                    K_THREAD_STACK_SIZEOF(lte_thread_stack),
                    lte_thread_main,
                    NULL, NULL, NULL,
                    LTE_THREAD_PRIORITY,
                    0,
                    K_NO_WAIT);
    k_thread_name_set(&lte_thread, "lte_task");
}
