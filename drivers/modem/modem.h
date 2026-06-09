#ifndef MODEM_H
#define MODEM_H

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>

/*==============================================================================
 * Constants
 *============================================================================*/
#define MDM_MAX_CGATT_WAITS      20
#define MDM_MAX_CEREG_WAITS      20
#define MDM_REGISTRATION_TIMEOUT K_SECONDS(3)
#define MDM_WAIT_FOR_RSSI_COUNT  10
#define MDM_WAIT_FOR_RSSI_DELAY  K_SECONDS(2)
#define MDM_CMD_TIMEOUT          K_SECONDS(30)

/*==============================================================================
 * Enums
 *============================================================================*/
typedef enum {
    MODE_2G = 0,
    MODE_3G = 2,
    MODE_4G = 7,
} net_mode_t;

typedef enum {
    FIRSTSTART_MODULE = 0,
    CONNECTED,
    DISCONNECTED,
} module_op_state_t;

typedef enum {
    MQTT_SERVICE = 0,
} internet_service_t;

/*==============================================================================
 * Structs
 *============================================================================*/

/* Internal modem data — registration, signal, SIM status */
struct sim7600_data {
    int  mdm_rssi;
    int  mdm_registration;
    int  mdm_cgatt;
    bool cpin_ready;
    struct k_sem sem_response;
};

/* GNSS fix data filled by NMEA parser */
struct simcom_gnss_data {
    int32_t lat;                     /* degrees × 1e7, e.g. 11.5678° = 115678000 */
    int32_t lon;                     /* degrees × 1e7 */
    int32_t speed;                   /* speed over ground in km/h × 1000       */
    uint8_t fix_status;              /* 0 = no fix, 1 = fix                       */
    int32_t temperature;             /* °C × 100, e.g. 25.34°C = 2534           */
    char    pos_status[2];           /* "A" = active fix, "V" = void              */
    char    timestamp[16];           /* dd/mm/yy hh:mm:ss */
    uint32_t timestamp_unix;        /* Unix timestamp of GPS fix, for temp logging */

};

/* MQTT connection parameters */
struct simcom_mqtt_param {
    const char *url;
    const char *port;
    const char *username;
    const char *password;
};

/* Tracks on/off state of each modem sub-system */
typedef struct {
    uint8_t power;
    uint8_t gnss;
    uint8_t mqtt;
    uint8_t network;
} module_state_t;

/* UTC time structure */
typedef struct 
{
	char hour[3];
	char min[3];
	char sec[3];
	char day[3];
	char month[3];
	char year[3];
}utc_time_t;

/* Callback type for MQTT subscribe messages */
typedef void (*mqtt_sub_handler_t)(const char *topic, const char *message);

/*==============================================================================
 * Public API
 *============================================================================*/

/* Power & modem boot */
int modem_power(void);

/* LTE network */
int mdm_lte_init(uint8_t net_mode);

/* MQTT */
int mdm_open_mqtt(const struct simcom_mqtt_param *mqtt_param);
int mdm_publish_mqtt(uint8_t qos, const char *topic, const char *message);
int mdm_subscribe_mqtt(const char *topic, uint8_t qos);
int mdm_close_mqtt(void);

/* GNSS */
int mdm_open_gnss(void);
int mdm_query_gnss_data(struct simcom_gnss_data *data);
int mdm_close_gnss(void);

#endif /* MODEM_H */
