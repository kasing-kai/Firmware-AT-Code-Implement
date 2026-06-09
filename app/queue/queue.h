/*
 * @brief   Thread-safe queue for GPS packets, using Zephyr's message queue API.
 * The GNSS task puts GPS packets in here.
 * The LTE task takes packets out and sends them over MQTT.
 * Both tasks can run at the same time safely — the queue handles this.
 *
*/


#ifndef QUEUE_H
#define QUEUE_H

#include "ctrl_task.h"
#include <zephyr/kernel.h>

/* 
 * Initializes the queue structure and gives it the raw memory to manage.
 * Call once at startup before any task uses the queue
 * 
*/
void queue_init(void);

/* 
 * Called by GNSS task after building a GPS packet.
 * K_NO_WAIT = do not block — if full, return error immediately.
 * The GNSS task will retry after 500ms if the queue is full.
 * Returns 0 if saved, -ENOMEM if queue is full.
*/
int queue_save_packet(const app_packet_t *packet);

/* 
 * Called by LTE task when it wants to send a packet.
 * how_long_to_wait — K_NO_WAIT to return immediately if empty,
 *                    K_FOREVER to wait until a packet arrives.
 * Returns 0 if a packet was taken, -EAGAIN if queue is empty.
 * If you use K_FOREVER, this will block until a packet is available
 * If you use K_NO_WAIT, check the return value before using the packet
 */
int queue_take_packet(app_packet_t *packet, k_timeout_t how_long_to_wait);


/*
 * Converts a packet to a hexadecimal string for debugging purposes.
 * packet: pointer to the packet to convert
 * hex_string: buffer to write the hex string into (must be at least 49 bytes)
 * hex_string_size: size of the hex_string buffer (should be 49)
 * Returns 0 on success, -1 if the buffer is too small.
 */
// static int packet_to_hex_string(const app_packet_t *packet, char *hex_string, size_t hex_string_size);


/* 
 * Returns the number of packets currently in the queue
 * Useful for debugging and for deciding when to start draining the queue
 */
uint32_t queue_count(void);

/* 
 * Clears all packets from the queue.
 * Use with caution — any unsent GPS data will be lost.
 * The LTE task calls this after a successful MQTT publish to ensure old data doesn't build up.
 */
void queue_clear(void);

#endif /* QUEUE_H */
   