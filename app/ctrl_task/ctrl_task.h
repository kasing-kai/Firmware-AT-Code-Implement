#ifndef CTRL_TASK_H
#define CTRL_TASK_H

#include <stdint.h>
#include <stdbool.h>
#include <zephyr/kernel.h>

/*==============================================================================
 * Settings
 *============================================================================*/
#define MQTT_RETRY_WAIT_MS        5000   /* wait 5 seconds before reconnecting  */
#define QUEUE_MAX_PACKETS         1000     /* max GPS packets stored at once       */
#define GNSS_READ_EVERY_MS        20000  /* read GPS every 20 seconds             */


#define PACKET_CMD_GPS           0x89   /* this packet contains GPS data */
#define PACKET_CTRL_NONE         0x00   /* no special control flags      */


/* MQTT broker settings */
#define MQTT_BROKER_URL           "at-broker-prod.idealinkconsulting.com"
#define MQTT_BROKER_PORT          "1883"
#define MQTT_BROKER_USER          "cidiassettracker"
#define MQTT_BROKER_PASS          "cidipassword"

/* MQTT publish topic */
#define MQTT_PUBLISH_TOPIC        "AT_D2S/0101010100000013/IG"

/*==============================================================================
 * Shared event queues between tasks
 * gnss_event_queue  — ctrl_task sends START event to gnss_task
 * lte_event_queue   — ctrl_task sends START event to lte_task
 * ctrl_event_queue  — gnss_task and lte_task report back to ctrl_task
 *============================================================================*/
extern struct k_msgq gnss_event_queue;
extern struct k_msgq lte_event_queue;
extern struct k_msgq ctrl_event_queue;

/*==============================================================================
 * GNSS task — states
 *============================================================================*/
typedef enum {
    GNSS_ST_IDLE            = 1,   /* Init(1)       */
    GNSS_ST_POWER_UP        = 2,   /* Power Up(2)   */
    GNSS_ST_GNSS_INIT       = 3,   /* GNSS_INIT(3)  */
    GNSS_ST_READY           = 4,   /* GNSS_READY(4) */
    GNSS_ST_READ            = 5,   /* GNSS_READ(5)  */
    GNSS_ST_PRE_PACKET      = 6,   /* PRE_PACKET(6) */
    GNSS_ST_Q_PACKET        = 7,   /* Q_PACKET(7)   */
} gnss_state_t;

/*==============================================================================
 * GNSS task — events (things that can happen)
 *============================================================================*/
typedef enum {
    GNSS_EVT_START            = 1,  /* ctrl_task says: begin           */
    GNSS_EVT_TIMEOUT          = 2,  /* something took too long         */
    GNSS_EVT_POWER_OK         = 3,  /* modem power is on               */
    GNSS_EVT_GNSS_OK          = 4,  /* GNSS engine is ready            */
    GNSS_EVT_FAILED           = 5,  /* something went wrong            */
    GNSS_EVT_TIMER_FIRED      = 6,  /* 20s timer fired, time to read   */
    GNSS_EVT_READ_GPS         = 7,  /* send the GPS read command       */
    GNSS_EVT_READ_OK          = 8,  /* got GPS data from modem         */
    GNSS_EVT_READ_FAILED      = 9,  /* no GPS fix or modem error       */
    GNSS_EVT_GNSS_REINIT      = 10, /* restart GNSS engine             */
    GNSS_EVT_PACKET_READY     = 11, /* packet built, ready to save     */
    GNSS_EVT_SAVE_FAILED      = 12, /* could not save packet           */
    GNSS_EVT_SAVE_OK          = 13, /* try to save packet to queue     */
    GNSS_EVT_QUEUE_FULL       = 14, /* queue has no space, wait        */
    GNSS_EVT_RETRY_SAVE       = 15, /* queue had space, retry save     */
} gnss_event_t;

/*==============================================================================
 * LTE task — states
 *============================================================================*/
typedef enum {
    LTE_ST_IDLE              = 1,    /* INIT(1)     */
    LTE_ST_POWER_UP          = 2,    /* Power Up(2)      */
    LTE_ST_CONNECTING_LTE    = 3,    /* Connecting LTE(3)  */
    LTE_ST_CONNECTING_MQTT   = 4,    /* Init and Connecting MQTT(4)  */
    LTE_ST_MQTT_CONNECTED    = 5,    /* MQTT Connected(5)  */
    LTE_ST_PUBLISHING        = 6,    /* Publishing(6)    */
    LTE_ST_DISCONNECTED      = 7,    /* Disconnected(7) */
    LTE_ST_SUSPENDED         = 8,    /* Suspend(8)       */
} lte_state_t;

/*==============================================================================
 * LTE task — events
 *============================================================================*/
typedef enum {
    LTE_EVT_START             = 1,  /* ctrl_task says: begin           */
    LTE_EVT_TIMEOUT           = 2,  /* something took too long         */
    LTE_EVT_POWER_OK          = 3,  /* modem power is on               */
    LTE_EVT_LTE_REINIT        = 4,  /* restart LTE from scratch        */
    LTE_EVT_FAILED            = 5,  /* something went wrong            */
    LTE_EVT_LTE_CONNECTED     = 6,  /* registered to 4G network        */
    LTE_EVT_LTE_TIMEOUT       = 7,  /* LTE registration took too long  */
    LTE_EVT_MQTT_CONNECTED    = 8,  /* broker connection accepted       */
    LTE_EVT_MQTT_FAILED       = 9,  /* broker connection refused        */
    LTE_EVT_MQTT_TIMEOUT      = 10, /* broker did not respond          */
    LTE_EVT_SEND_PACKET       = 11, /* send one packet from queue      */
    LTE_EVT_SEND_OK           = 12, /* packet published successfully   */
    LTE_EVT_DRAIN_QUEUE       = 13, /* queue has packets, start sending */
    LTE_EVT_MQTT_LOST         = 14, /* broker connection dropped       */
    LTE_EVT_MQTT_LOST_2       = 15, /* broker connection dropped (URC) */
    LTE_EVT_MQTT_RECONNECT    = 16, /* 5s timer fired, try reconnect   */
    LTE_EVT_LTE_RECONNECT     = 17, /* restart from LTE level          */
    LTE_EVT_SUSPEND           = 18, /* suspend (power save)            */
    LTE_EVT_RESUME            = 19, /* resume (power save)             */
} lte_event_t;

/*==============================================================================
 * ctrl_task — events reported by gnss_task and lte_task
 *============================================================================*/
typedef enum {
    CTRL_EVT_GNSS_READY   = 1,  /* GNSS is working, LTE can start  */
    CTRL_EVT_GNSS_FAILED  = 2,  /* GNSS stopped working            */
    CTRL_EVT_LTE_READY    = 3,  /* MQTT connected, sending data    */
    CTRL_EVT_LTE_FAILED   = 4,  /* LTE or MQTT lost connection     */
} ctrl_event_t;

/*==============================================================================
 * GPS packet payload — 19 bytes of actual GPS data
 *============================================================================*/
typedef struct __attribute__((packed)) {
    uint8_t  move_type;
    uint32_t timestamp_unix;
    int32_t  latitude;
    int32_t  longitude;
    uint16_t speed;
    int8_t   temperature;
    uint8_t  gnss_fix_status;
    uint16_t packet_number;
} gps_payload_t;

/*==============================================================================
 * Full wire-frame packet — header (5 bytes) + payload (19 bytes) = 24 bytes
 *
 * +----------+------------+-----------+-------------+-------------+
 * | cmd (1)  | control(1) | length(2) | checksum(1) | payload(19) |
 * +----------+------------+-----------+-------------+-------------+
 *============================================================================*/
typedef struct __attribute__((packed)) {
    uint8_t       cmd;
    uint8_t       control;
    uint16_t      length;
    uint8_t       checksum;
    gps_payload_t payload;
} app_packet_t;

typedef gps_payload_t gnss_payload_t;

/*===============================================================================
 * API functions for other files to call
 *===============================================================================*/



/*
 * build_packet
 * Fill an app_packet_t from raw GPS values.
 * Calculates checksum automatically.
 */
void build_packet(app_packet_t *packet,
                  uint8_t  move_type,
                  uint32_t timestamp,
                  int32_t  latitude,
                  int32_t  longitude,
                  uint16_t speed,
                  int8_t   temperature,
                  uint8_t  fix_status,
                  uint16_t packet_number);

/*
 * serialize_packet
 * Convert an app_packet_t to raw bytes for sending over MQTT.
 * All multi-byte values are written big-endian (high byte to low byte).
 * buf must be at least 24 bytes.
 * Returns the number of bytes written (always 24).
 */
int serialize_packet(uint8_t *buf, const app_packet_t *packet);



#endif /* CTRL_TASK_H */
