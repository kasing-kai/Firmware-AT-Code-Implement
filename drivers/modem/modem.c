/*
 * modem.c
 * SIM7600 driver - GNSS, LTE, MQTT.
 * All three sub-systems live in this one file, just like the original.
 *
 */

#include "modem.h"
#include "debug.h"
#include "uart.h"
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/random/random.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

/*==============================================================================
 * GPIO definitions — exact pins from your hardware
 *==============================================================================
 */
static const struct gpio_dt_spec igt_gpio         = { .port = DEVICE_DT_GET(DT_NODELABEL(gpio1)), .pin = 3 };
static const struct gpio_dt_spec lte_sw_ctrl_gpio = { .port = DEVICE_DT_GET(DT_NODELABEL(gpio1)), .pin = 9 };
static const struct gpio_dt_spec lte_sw_en_gpio   = { .port = DEVICE_DT_GET(DT_NODELABEL(gpio0)), .pin = 12 };
static const struct gpio_dt_spec reset_gpio       = { .port = DEVICE_DT_GET(DT_NODELABEL(gpio1)), .pin = 1 };

/*==============================================================================
 * Internal modem sub-system states
 *==============================================================================
 */
enum simcom_state {
    SIM7600_STATE_INIT      = 0,
    SIM7600_STATE_GNSS_OFF,
    SIM7600_STATE_GNSS_ON,
    SIM7600_STATE_MQTT_OFF,
    SIM7600_STATE_MQTT_ON,
    SIM7600_STATE_OFF,
    SIM7600_STATE_ON,
};

static module_state_t module_state = {
    .power   = SIM7600_STATE_OFF,
    .gnss    = SIM7600_STATE_GNSS_OFF,
    .mqtt    = SIM7600_STATE_MQTT_OFF,
    .network = SIM7600_STATE_OFF,
};

/*==============================================================================
 * Global modem data
 *==============================================================================
 */
static struct sim7600_data mdata;
static bool                gprmc_waiting = false;
static uint8_t             simcard_cimi = 0xFF;
bool                       cmd_ok_received = false;
extern bool                cmd_success; /* set by UART callbacks, read by modem.c functions */

/* GNSS */
struct simcom_gnss_data gnss_data;

/* MQTT */
static bool               is_mqtt_pub_waiting = false;
static char               net_select[12] = "AT^SNSRAT=7"; /* default 4G */

/* AT command string buffers */
static char cmd_url[100];
static char cmd_user[50];
static char cmd_pass[50];
static char cmd_client[50];
static char cmd_pub[100];
static char cmd_pub_size[100];
static char cmd_sub[100];
static uint8_t random_str[20];

/* Semaphores */
K_SEM_DEFINE(mqtt_write_sem,   0, 1);
K_SEM_DEFINE(mqtt_ready_sem,   0, 1);
K_SEM_DEFINE(mdm_response_sem, 0, 1);

/*==============================================================================
 * HELPER — NMEA token parser
 * Works exactly like your original get_next_param.
 *==============================================================================
 */
static char *get_next_param(char *src, const char *delim, char **saveptr)
{
    char *start;

    if (src) {
        start = src;
    } else {
        if (!saveptr || !*saveptr) return NULL;
        start = *saveptr;
    }

    if (!start || *start == '\0' || *start == '\r') return NULL;

    char *del = strstr(start, delim);
    if (!del) return NULL;

    *del     = '\0';
    *saveptr = del + 1;

    if (del == start) return NULL;
    return start;
}

/* ===============================================================================
 * HALPER - Timestamp generator
 * Returns a string in the format "dd/mm/yy hh:mm:ss" for the current time.
 *================================================================================
 */
static uint8_t isLeapYear(int year) {
    return (year % 4 == 0 && year % 100 != 0) || (year % 400 == 0);
}

/*==============================================================================
 * to_timestamp
 * 
 *==============================================================================
 */
static uint32_t to_timestamp(struct tm *utc) 
{
    if (!utc) return 0;

    struct tm ts;
    memcpy(&ts, utc, sizeof(ts));

    // Adjust month and year for tm struct conventions
    const uint8_t daysInMonth[] = {0, 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    
    uint32_t timestamp = 0;
    
    /* Calculate timestamp for each year */
    for (int year = 1970; year < ts.tm_year; year++) {
        timestamp += (isLeapYear(year) ? 366 : 365) * 24 * 60 * 60; /* seconds in a year */
    }

    /* Calculate timestamp for each month of the current year */
    for (int month = 1; month < ts.tm_mon; month++) {
        timestamp += daysInMonth[month] * 24 * 60 * 60;
        if (month == 2 && isLeapYear(ts.tm_year)) {
            timestamp += 24 * 60 * 60; /* add leap day */
        }
    }

    /* Calculate timestamp for the day */
    timestamp += (ts.tm_mday - 1) * 24 * 60 * 60;

    /* Calculate timestamp for hour, min, sec */
    timestamp += ts.tm_hour * 60 * 60 + ts.tm_min * 60 + ts.tm_sec;
    
    return timestamp;

}

/*==============================================================================
 * convert_to_timestamp
 * utc_time: "HHMMSS"  e.g. "123519"
 * date:     "DDMMYY"  e.g. "010125"
 *==============================================================================
 */
static uint32_t convert_to_timestamp(char* utc_time, char* date){

    utc_time_t utc;

    memcpy(utc.hour, utc_time, 2);
    memcpy(utc.min, utc_time + 2, 2);
    memcpy(utc.sec, utc_time + 4, 2);
    memcpy(utc.day, date, 2);
    memcpy(utc.month, date + 2, 2);
    memcpy(utc.year, date + 4, 2);

    struct tm ts;
    ts.tm_hour = atoi(utc.hour);
    ts.tm_min  = atoi(utc.min);
    ts.tm_sec  = atoi(utc.sec);
    ts.tm_mday = atoi(utc.day);
    ts.tm_mon  = atoi(utc.month);
    ts.tm_year = atoi(utc.year) + 2000; // tm_year is years since 1900

    return to_timestamp(&ts);
}


/*==============================================================================
 * HELPER — Parse $GPRMC sentence
 *==============================================================================
 */
int parse_gps_data(char *input, struct simcom_gnss_data *out)
{
    if (!input || !out) return -1;

    char *saveptr;

    get_next_param(input, ",", &saveptr); /* Ignore $GPRMC */

    char *time = get_next_param(NULL, ",", &saveptr); /* HHMMSS */

    char *pos_status = get_next_param(NULL, ",", &saveptr); /* A/V */
    if (!pos_status || pos_status[0] != 'A') {
        DEBUG("GPRMC parse fail: no active fix\n");
        return -1;
    }

    /* Latitude */
    char *lat     = get_next_param(NULL, ",", &saveptr);
    char *lat_dir = get_next_param(NULL, ",", &saveptr);

    double lat_val = atof(lat);
    int deg_lat = (int)(lat_val / 100);
    double min_lat = lat_val - (deg_lat * 100);
    double final_lat = deg_lat + (min_lat / 60.0);
    if (lat_dir[0] == 'S') {
        final_lat *= -1;
    }

    /* Longitude */
    char *lon     = get_next_param(NULL, ",", &saveptr);
    char *lon_dir = get_next_param(NULL, ",", &saveptr);

    double lon_val = atof(lon);
    int deg_lon = (int)(lon_val / 100);
    double min_lon = lon_val - (deg_lon * 100);
    double final_lon = deg_lon + (min_lon / 60.0);
    if (lon_dir[0] == 'W') {
        final_lon *= -1;
    }

    /* Speed in knots */
    char *speed = get_next_param(NULL, ",", &saveptr);
    if (!lat || !lat_dir || !lon || !lon_dir || !speed || !time) {
        DEBUG("GPRMC parse fail: missing fields\n");
        return -1;
    }

    /* Track angle */
    get_next_param(NULL, ",", &saveptr); /* ignore track angle */

    /* Date */
    char *date = get_next_param(NULL, ",", &saveptr); /* DDMMYY */
    if (!date || strlen(date) < 6) {
        DEBUG("GPRMC parse fail: invalid date\n");
        return -1;
    }

    /* Magnetic variation */
    get_next_param(NULL, ",", &saveptr); /* ignore magnetic variation */
    get_next_param(NULL, ",", &saveptr); /* ignore magnetic variation direction */

    /* Convert to fixed-point */
    out->lat = (int32_t)(final_lat * 1000000);
    out->lon = (int32_t)(final_lon * 1000000);

    /*Speed:  Knots -> km/h */
    double speed_knots = atof(speed);
    out->speed = (uint16_t)((speed_knots * 1.852) *10);

    /* Raw time */
    strncpy(out->timestamp, time, sizeof(out->timestamp) - 1);
    out->timestamp[sizeof(out->timestamp) - 1] = '\0';

    /* Convert date and time to Unix timestamp */
    // out->timestamp = convert_to_timestamp(time, date);
    out->timestamp_unix = convert_to_timestamp(time, date);
    
    /* Convert temperature */
    out->temperature = 25 * 100; /* mock 25.00°C for now, extend later with actual data */

    /* Position status */
    out->pos_status[0] = 'A';
    out->pos_status[1] = '\0';
    
    /* Fix status */
    out->fix_status = 1;

    return 0;
}

/*==============================================================================
 * UART CALLBACKS — called from UART ISR when a registered prefix is matched.
 * Each one stores its data then gives a semaphore so the waiting task unblocks.
 *==============================================================================
 */

static void cmd_ok_callback(const char *cmd, const char *args)
{
    DEBUG("OK\n");
    k_sem_give(&response_sem);
    cmd_ok_received = true;
}

static void cmd_error_callback(const char *cmd, const char *args)
{
    DEBUG("ERROR\n");
    k_sem_give(&response_sem);
    cmd_ok_received = false;
}

/* $GPRMC — primary GNSS sentence used for position */
static void gprmc_callback(const char *cmd, const char *args)
{
    if (!cmd || !args) {
        return;
    }

    /* Ignore unsolicited continuous NMEA spam */
    if (!gprmc_waiting) {
        return;
    }

    gprmc_waiting = false;

    char buffer[128];

    strncpy(buffer, args, sizeof(buffer) - 1);
    buffer[sizeof(buffer) - 1] = '\0';

    int result = parse_gps_data(buffer, &gnss_data);

    if (result == 0) {

        DEBUG("GPRMC: timestamp=%s lat=%d lon=%d speed=%d\n",
              gnss_data.timestamp,
              gnss_data.lat,
              gnss_data.lon,
              gnss_data.speed);

        cmd_ok_received = true;
        k_sem_give(&mdm_response_sem);

    } else {
        DEBUG("GPRMC: no GPS fix yet\n");
    }
}

/* +CEREG — LTE network registration status */
static void cmd_cereg_callback(const char *cmd, const char *args)
{
    if (!cmd || !args) return;

    char *comma = strchr(args, ',');
    if (comma != NULL) {
        mdata.mdm_registration = atoi(comma + 1);
    }
    DEBUG("CEREG: %d\n", mdata.mdm_registration);
    k_sem_give(&response_sem);
    cmd_ok_received = true;
}

/* +CGATT — GPRS attach status */
static void cmd_cgatt_callback(const char *cmd, const char *args)
{
    if (!cmd || !args) return;

    mdata.mdm_cgatt = atoi(args);
    DEBUG("CGATT: %d\n", mdata.mdm_cgatt);
    k_sem_give(&response_sem);
    cmd_ok_received = true;
}

/* +CPIN — SIM card PIN status */
static void cmd_cpin_callback(const char *cmd, const char *args)
{
    if (!cmd || !args) return;

    mdata.cpin_ready = (strcmp(args, "READY") == 0);

    DEBUG("CPIN: %d\n", mdata.cpin_ready);
    k_sem_give(&response_sem);
    cmd_ok_received = true;
    cmd_success = true;
}

/* CIMI — first two digits identify the operator */
static void cmd_cimi_callback(const char *cmd, const char *args)
{
    if (!cmd || !args) return;

    // char cimi[2] = {0};
	// cimi[0] = args[0];
	// cimi[1] = args[1];

    char cimi[3] = {args[0], args[1], '\0'};

    simcard_cimi = atoi(cimi);
    DEBUG("CIMI : %d\n", simcard_cimi);
    k_sem_give(&response_sem);
    cmd_success = true;
    cmd_ok_received = true;
}

/* +CSQ — signal quality → convert to dBm */
static void cmd_csq_callback(const char *cmd, const char *args)
{
    if (!cmd || !args) return;

    char  buf[32];
    strncpy(buf, args, sizeof(buf));
    buf[sizeof(buf) - 1] = '\0';

    char *saveptr = NULL;
    char *rssi_str = get_next_param(buf, ",", &saveptr);
    if (!rssi_str){ 
        DEBUG("CSQ parse fail\n");
        return;
    }

    int rssi = atoi(rssi_str);
    if(rssi == 0){
        mdata.mdm_rssi = -115;
    } else if(rssi == 1){
        mdata.mdm_rssi = -111;
    } else if(rssi > 1 && rssi < 31){
        mdata.mdm_rssi = -114 + 2 * rssi;
    } else if(rssi == 31){
        mdata.mdm_rssi = -52;
    } else {
        mdata.mdm_rssi = -1000;
    }

    DEBUG("RSSI: %d dBm\n", mdata.mdm_rssi);
    k_sem_give(&response_sem);
    cmd_ok_received = true;
    cmd_success = true;
}

/* ^SIS — MQTT connection and publish status notifications */
static void cmd_mqtt_notify(const char *cmd, const char *args)
{
    if (!cmd || !args) return;

    char buffer[128];
    strncpy(buffer, args, sizeof(buffer));
    buffer[sizeof(buffer) - 1] = '\0';

    DEBUG("^SIS: %s\n", args);

    char *saveptr;
    get_next_param(buffer, ",", &saveptr);                    /* ignore srvProfileId */
    get_next_param(NULL,   ",", &saveptr);                    /* ignore urcCause     */
    char *info_code_str = get_next_param(NULL, ",", &saveptr);/* urcInfoCode  */

    if (!info_code_str) {
        k_sem_give(&response_sem);
        return;
    }

    int code = atoi(info_code_str);
    DEBUG("^SIS code: %d\n", code);

    if (code == 8800) {
        /* TCP connected — do nothing, wait for 2500 */
        DEBUG("MQTT TCP connected, waiting for MQTT handshake\n");

    } else if (code == 2500) {
        /* MQTT connection accepted by broker */
        DEBUG("MQTT connection accepted\n");
        k_sem_give(&response_sem);
        k_sem_give(&mdm_response_sem);   /* unblocks mdm_open_mqtt */

    } else if (code == 3520) {
        /* QoS1 publish acknowledged by broker */
        DEBUG("MQTT publish acknowledged\n");
        k_sem_give(&response_sem);
        k_sem_give(&mdm_response_sem);   /* unblocks mdm_publish_mqtt */

    } else {
        /* Error or unknown — do not give mdm_response_sem */
        DEBUG("^SIS error code: %d\n", code);
        k_sem_give(&response_sem);
    }
}

/*
 * ^SISW — write-ready / publish-ack notification.
 * "1,1" means modem is ready to receive the payload bytes.
 */
static void cmd_sisw_notify(const char *cmd, const char *args)
{
    if (!args) return;

    DEBUG("^SISW: %s\n", args);

    if (is_mqtt_pub_waiting) {
        k_sem_give(&mdata.sem_response);
    }

    if (strcmp(args, "1,1") == 0) {
        k_sem_give(&mqtt_write_sem);
        return;
    }

    cmd_success = true;
    k_sem_give(&mqtt_ready_sem);
    k_sem_give(&response_sem);
    k_sem_give(&mdm_response_sem);
}

/*==============================================================================
 * HELPER — query RSSI once
 *==============================================================================
 */
static void modem_rssi_query(void)
{
    uart_send_cmd("AT+CSQ", K_SECONDS(3));
}

/*==============================================================================
 * HELPER — APN + PDP context activation
 * Selects APN by CIMI prefix, waits for CGATT=1 and CEREG 1/2/4/5.
 *==============================================================================
 */
static int modem_pdp_activate(void)
{
    int ret;
    int counter;
    char apn[60] = {0};

    mdata.mdm_registration = 0;
    mdata.mdm_cgatt        = 0;

    /* Query SIM card CIMI to pick the right APN */
    ret = uart_send_cmd("AT+CIMI", K_SECONDS(2));
    if (ret < 0) {
        DEBUG("CIMI query failed\n");
        return -1;
    }

    /* APN selection by operator prefix */
    if(simcard_cimi == 6){
        strcpy(apn, "AT+CGDCONT=1,\"IP\",\"smart\"");
    } else if(simcard_cimi == 1){
        strcpy(apn, "AT+CGDCONT=1,\"IP\",\"cellcard\"");
    } else if(simcard_cimi == 8) {
        strcpy(apn, "AT+CGDCONT=1,\"IP\",\"internet\"");
    } else {
        strcpy(apn, "AT+CGDCONT=1,\"IP\",\"google.com.kh\"");
    }

    ret = uart_send_cmd(apn, K_SECONDS(2));
    if (ret < 0) {
        DEBUG("APN set failed\n");
        return -1;
    }

    k_sleep(K_SECONDS(2));

    /* Wait for GPRS attach (CGATT = 1) */
    counter = 0;
    while (counter++ < MDM_MAX_CGATT_WAITS && mdata.mdm_cgatt != 1) {
        uart_send_cmd("AT+CGATT?", K_SECONDS(2));
        k_sleep(K_SECONDS(2));
    }
    if (mdata.mdm_cgatt != 1) {
        DEBUG("GPRS attach failed\n");
        return -1;
    }
    if (!mdata.cpin_ready) {
        DEBUG("SIM not ready\n");
        return -1;
    }

    /* Wait for LTE registration (CEREG = 1, 2, 4, or 5) */
    DEBUG("Waiting for LTE registration...\n");
    counter = 0;
    while (counter++ < MDM_MAX_CEREG_WAITS &&
           mdata.mdm_registration != 1 &&
           mdata.mdm_registration != 2 &&
           mdata.mdm_registration != 4 &&
           mdata.mdm_registration != 5) {
        uart_send_cmd("AT+CEREG?", K_SECONDS(3));
        k_sleep(MDM_REGISTRATION_TIMEOUT);
    }
    if (mdata.mdm_registration != 1 &&
        mdata.mdm_registration != 2 &&
        mdata.mdm_registration != 4 &&
        mdata.mdm_registration != 5) {
        DEBUG("LTE registration failed\n");
        return -1;
    }

    DEBUG("PDP context activated\n");
    return 0;
}

/*==============================================================================
 * MODEM POWER-ON SEQUENCE
 * GPIO reset + IGT pulse, then register all UART callbacks, then handshake AT.
 *==============================================================================
 */
int modem_power(void)
{
    int ret = 0;

    /* Verify all GPIO ports are ready */
    if (!device_is_ready(igt_gpio.port)       ||
        !device_is_ready(reset_gpio.port)     ||
        !device_is_ready(lte_sw_en_gpio.port) ||
        !device_is_ready(lte_sw_ctrl_gpio.port)) {
        DEBUG("GPIO device not ready\n");
        return -1;
    }

    /* Configure all control pins as outputs (start LOW) */
    ret = gpio_pin_configure_dt(&igt_gpio,         GPIO_OUTPUT_LOW); if (ret < 0) return -1;
    ret = gpio_pin_configure_dt(&reset_gpio,        GPIO_OUTPUT_LOW); if (ret < 0) return -1;
    ret = gpio_pin_configure_dt(&lte_sw_en_gpio,    GPIO_OUTPUT_LOW); if (ret < 0) return -1;
    ret = gpio_pin_configure_dt(&lte_sw_ctrl_gpio,  GPIO_OUTPUT_LOW); if (ret < 0) return -1;

    /* Hardware reset pulse */
    gpio_pin_set_dt(&reset_gpio, 0); k_sleep(K_SECONDS(1));
    gpio_pin_set_dt(&reset_gpio, 1); k_sleep(K_SECONDS(1));
    gpio_pin_set_dt(&reset_gpio, 0);

    /* IGT power-on pulse */
    gpio_pin_set_dt(&igt_gpio, 1); k_sleep(K_SECONDS(1));
    gpio_pin_set_dt(&igt_gpio, 0); k_sleep(K_SECONDS(5));

    /* Register all UART response callbacks */
    uart_register_cmd("OK",        cmd_ok_callback);
    uart_register_cmd("ERROR",     cmd_error_callback);
    uart_register_cmd("$GPRMC",    gprmc_callback);
    uart_register_cmd("+CEREG: ",  cmd_cereg_callback);
    uart_register_cmd("+CGATT: ",  cmd_cgatt_callback);
    uart_register_cmd("+CPIN: ",   cmd_cpin_callback);
    uart_register_cmd("456",       cmd_cimi_callback);
    uart_register_cmd("+CSQ: ",    cmd_csq_callback);
    uart_register_cmd("^SIS: ",    cmd_mqtt_notify);
    uart_register_cmd("^SISW: ",   cmd_sisw_notify);

    /* Handshake — keep sending AT until the modem responds */
    int counter = 0;
    while(uart_send_cmd("AT", K_SECONDS(8)) == false){
        DEBUG("Modem not responding, retry [%d]\n", counter++);
    }

    /* Initialize internal semaphore */
    k_sem_init(&mdata.sem_response, 0, 1);

    gpio_pin_set_dt(&igt_gpio, 1);
    DEBUG("Modem power-on done\n");
    return ret;
}

/*==============================================================================
 * LTE — initialise network connection
 *==============================================================================
 */
int mdm_lte_init(uint8_t net_mode)
{
    int ret;
    int counter = 0;

    /* Pick network band */
    switch (net_mode) {
        case MODE_2G: strcpy(net_select, "AT^SNSRAT=0"); break;
        case MODE_3G: strcpy(net_select, "AT^SNSRAT=2"); break;
        case MODE_4G: strcpy(net_select, "AT^SNSRAT=7"); break;
        default: return -1;
    }

    ret = uart_send_cmd("AT+CFUN=1", K_SECONDS(2));
    if(!ret){ 
        DEBUG("CFUN=1 failed\n");
        return -1;
    }

    ret = uart_send_cmd("AT+CPIN?", K_SECONDS(5));
    if(!ret){
        DEBUG("CPIN? failed\n");
        return -1;
    }

    ret = uart_send_cmd(net_select, K_SECONDS(2));
    if(!ret){
        DEBUG("Network mode set failed\n");
        return -1;
    }

    k_sleep(K_SECONDS(2));
    DEBUG("Waiting for signal...\n");

    /* Wait until RSSI is a valid value */
    modem_rssi_query();

    k_sleep(K_SECONDS(2));
    counter = 0;
    while (counter++ < MDM_WAIT_FOR_RSSI_COUNT &&
            (mdata.mdm_rssi >= 0 || mdata.mdm_rssi <= -1000)) {
        // k_sleep(K_SECONDS(2));
        modem_rssi_query();
        k_sleep(MDM_WAIT_FOR_RSSI_DELAY);
    }
    if (mdata.mdm_rssi >= 0 || mdata.mdm_rssi <= -1000) {
        DEBUG("No signal\n");
        return -1;
    }

    /* Activate PDP context */
    ret = modem_pdp_activate();
    if (ret < 0) return ret;

    module_state.network = SIM7600_STATE_ON;
    DEBUG("LTE ready\n");
    return 0;
}

/*==============================================================================
 * MQTT — open connection to broker
 *==============================================================================
 */
int mdm_open_mqtt(const struct simcom_mqtt_param *mqtt_param)
{
    int ret;

    /* Build AT command strings */
    memset(cmd_url,    0, sizeof(cmd_url));
    memset(cmd_user,   0, sizeof(cmd_user));
    memset(cmd_pass,   0, sizeof(cmd_pass));
    memset(cmd_client, 0, sizeof(cmd_client));

    strcpy(cmd_url,    "AT^SISS=1,address,\"mqtt://");
    strcpy(cmd_user,   "AT^SISS=1,user,\"");
    strcpy(cmd_pass,   "AT^SISS=1,passwd,\"");
    strcpy(cmd_client, "AT^SISS=1,clientId,\"");

    /* Random client ID to avoid session conflicts */
    uint32_t random_val = sys_rand32_get();
    sprintf(random_str, "%.8X", random_val);

    /* Construct URL */
    strcat(cmd_url, mqtt_param->url);
    strcat(cmd_url, ":");
    strcat(cmd_url, mqtt_param->port);
    strcat(cmd_url, ";connackTimeout=30\"");

    /* Construct client ID */
    strcat(cmd_client, random_str);
    strcat(cmd_client, "\"");
    strcat(cmd_user, mqtt_param->username);
    strcat(cmd_user, "\"");
    strcat(cmd_pass, mqtt_param->password);
    strcat(cmd_pass, "\"");

    /* Configure MQTT settings */
    uart_send_cmd("AT^SICA=0,1",                  K_SECONDS(2));
    uart_send_cmd("AT^SISS=1,srvType,\"Mqtt\"",   K_SECONDS(2));
    uart_send_cmd("AT^SISS=1,conId,1",            K_SECONDS(2));
    uart_send_cmd(cmd_url,                        K_SECONDS(2));
    uart_send_cmd(cmd_user,                       K_SECONDS(2));
    uart_send_cmd(cmd_pass,                       K_SECONDS(2));
    uart_send_cmd(cmd_client,                     K_SECONDS(2));
    uart_send_cmd("AT^SISS=1,keepAlive,\"60\"",   K_SECONDS(2));
    uart_send_cmd("AT^SISS=1,cleanSession,\"1\"", K_SECONDS(2));
    uart_send_cmd("AT^SISS=1,ipVer,\"4\"",        K_SECONDS(2));

    /* Activate IP stack */
    ret = uart_send_cmd("AT^SICA=1,1", K_SECONDS(10));
    if (!ret) {
        DEBUG("IP stack activate failed\n");
        return -1;
    }

    /* Open MQTT connection — modem connects to broker */
    ret = uart_send_cmd("AT^SISO=1,2", K_SECONDS(10));
    if (!ret) {
        DEBUG("MQTT open failed\n");
        mdm_close_mqtt();
        return -1;
    }

    /* Wait for ^SIS URC confirming connection */
    ret = k_sem_take(&mdm_response_sem, MDM_CMD_TIMEOUT);
    if (ret < 0) {
        DEBUG("MQTT connect timeout\n");
        mdm_close_mqtt();
        return -1;
    }
    
    module_state.mqtt = SIM7600_STATE_MQTT_ON;
    DEBUG("MQTT connected\n");
    return 0;
}

/*==============================================================================
 * MQTT — publish one message
 *==============================================================================
 */
int mdm_publish_mqtt(uint8_t qos, const char *topic, const char *message)
{
    int ret;

    if (!topic || !message) {
        DEBUG("Null topic or message\n");
        return -EINVAL;
    }

    if (module_state.mqtt == SIM7600_STATE_MQTT_OFF) {
        DEBUG("MQTT not connected\n");
        return -1;
    }

    memset(cmd_pub, 0, sizeof(cmd_pub));
    sprintf(cmd_pub, "AT^SISU=1,\"publish\",\"%d:%s:1:0:%d\"", qos, topic, strlen(message));

    is_mqtt_pub_waiting = true;
    k_sem_reset(&mqtt_write_sem);

    ret = uart_send_cmd(cmd_pub, K_SECONDS(2));
    if (!ret) {
        is_mqtt_pub_waiting = false;
        DEBUG("Publish cmd failed\n");
        return -1;
    }

    /* Wait for the modem to signal it's ready to receive the payload */
    if (k_sem_take(&mqtt_write_sem, K_SECONDS(10)) != 0) {
        is_mqtt_pub_waiting = false;
        DEBUG("Write-ready timeout\n");
        return -1;
    }

    memset(cmd_pub_size, 0, sizeof(cmd_pub_size));
    sprintf(cmd_pub_size, "AT^SISW=1,%d", strlen(message));
    ret = uart_send_cmd(cmd_pub_size, K_SECONDS(5));
    if (!ret) {
        is_mqtt_pub_waiting = false;
        DEBUG("SISW size cmd failed\n");
        return -1;
    }

    k_sem_reset(&mdm_response_sem);

    /* Now the modem is waiting for the payload bytes. Send them.*/
    const struct device *dev = uart_get_device();
    for (int i = 0; message[i]; i++) {
        uart_poll_out(dev, message[i]);
    }
    
    /* Wait for modem to acknowledge the publish (URC or OK response) */
    if (k_sem_take(&mdm_response_sem, K_SECONDS(30)) != 0) {
        DEBUG("Publish ack timeout\n");
        is_mqtt_pub_waiting = false;
        return -1;
    }

    is_mqtt_pub_waiting = false;
    DEBUG("MQTT publish OK\n");
    return 0;
}

/*==============================================================================
 * MQTT — subscribe to a topic
 *==============================================================================
 */
int mdm_subscribe_mqtt(const char *topic, uint8_t qos)
{
    int ret;

    if (module_state.mqtt != SIM7600_STATE_MQTT_ON) {
        DEBUG("MQTT not connected\n");
        return -1;
    }

    memset(cmd_sub, 0, sizeof(cmd_sub));
    sprintf(cmd_sub, "AT^SISU=1,\"subscribe\",\"%s;%d\"", topic, qos);

    ret = uart_send_cmd(cmd_sub, K_SECONDS(5));
    if (!ret) {
        DEBUG("Subscribe failed\n");
        module_state.mqtt = SIM7600_STATE_MQTT_OFF;
        return -1;
    }

    DEBUG("Subscribed to: %s QoS=%d\n", topic, qos);
    return 0;
}

/*==============================================================================
 * MQTT — close connection
 *==============================================================================
 */
int mdm_close_mqtt(void)
{
    int ret;
    k_sleep(K_MSEC(500));
    ret = uart_send_cmd("AT^SISC=1", K_SECONDS(3));
    if (!ret) { DEBUG("SISC failed\n"); return -1; }

    module_state.mqtt = SIM7600_STATE_MQTT_OFF;
    DEBUG("MQTT disconnected\n");
    return 0;
}

/*==============================================================================
 * GNSS — enable antenna + NMEA output
 *==============================================================================
 */
int mdm_open_gnss(void)
{
    int ret;

    uart_send_cmd("AT^SGPSC=\"Engine\",\"0\"",          K_SECONDS(2));
    uart_send_cmd("AT^SGPSC=\"Power/Antenna\",\"on\"",  K_SECONDS(2));
    uart_send_cmd("AT^SGPSC=\"Nmea/GPS\",\"on\"",       K_SECONDS(2));
    uart_send_cmd("AT^SGPSC=\"Nmea/Galileo\",\"on\"",   K_SECONDS(2));
    uart_send_cmd("AT^SGPSC=\"Engine/Galileo\",\"1\"",  K_SECONDS(2));
    ret = uart_send_cmd("AT^SGPSC=\"Engine\",\"1\"",    K_SECONDS(2));

    if (!ret) {
        DEBUG("[MODEM] GNSS enable failed\n");
        return -1;
    }

    module_state.gnss = SIM7600_STATE_GNSS_ON;
    DEBUG("GNSS enabled\n");
    return 0;
}

/*==============================================================================
 * GNSS — query last fix
 * Sends "Nmea/Output=Last" then copies the globally-filled gnss_data
 * (populated by gprmc_callback) into the caller's struct.
 *==============================================================================
 */
int mdm_query_gnss_data(struct simcom_gnss_data *data)
{
    int ret;

    if (module_state.gnss != SIM7600_STATE_GNSS_ON) {
        DEBUG("GNSS not enabled\n");
        return -1;
    }

    /* Reset data so we know if we get a fresh fix */
    memset(&gnss_data, 0, sizeof(gnss_data));

    k_sem_reset(&mdm_response_sem);
    gprmc_waiting = true;

    /* Ask modem to output the latest NMEA sentence */
    ret = uart_send_cmd("AT^SGPSC=\"Nmea/Output\",\"Last\"", K_SECONDS(1));
    if (!ret) {
        DEBUG("GNSS query failed\n");
        return -1;
    }

    /* gprmc_callback fills gnss_data and gives mdm_response_sem */
    ret = k_sem_take(&mdm_response_sem, K_SECONDS(5));
    if (ret < 0) {
        DEBUG("GNSS data timeout (no fix?)\n");
        return -1;
    }

    if (data) {
        memcpy(data, &gnss_data, sizeof(gnss_data));
    }

    return 0; 
} 

/*==============================================================================
 * GNSS — disable engine
 *==============================================================================
 */
int mdm_close_gnss(void)
{
    int ret;
    ret = uart_send_cmd("AT^SGPSC=\"Engine\",\"0\"", K_SECONDS(2));
    if (!ret) {
        DEBUG("GNSS disable failed\n");
        return -1;
    }

    module_state.gnss = SIM7600_STATE_GNSS_OFF;
    DEBUG("GNSS disabled\n");
    return 0;
}
