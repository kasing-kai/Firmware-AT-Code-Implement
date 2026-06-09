#include "queue.h"
#include <zephyr/kernel.h>
#include <errno.h>

/*==============================================================================
 * Internal storage
 * packet_buffer  — raw memory, holds up to QUEUE_MAX_PACKETS packets
 * packet_queue   — Zephyr manages packet_buffer as a ring buffer
 *============================================================================*/
static app_packet_t  packet_buffer[QUEUE_MAX_PACKETS];
static struct k_msgq packet_queue;

/*==============================================================================
 * queue_init
 * Hand the raw memory to Zephyr so it can manage it as a thread-safe queue.
 * Must be called before queue_save_packet or queue_take_packet.
 *============================================================================*/
void queue_init(void)
{
    // initialize the queue structure, giving it the raw memory to manage
    k_msgq_init(&packet_queue,
                (char *)packet_buffer,
                sizeof(app_packet_t),
                QUEUE_MAX_PACKETS);
}

/*==============================================================================
 * queue_save_packet
 * Called by GNSS task after building a GPS packet.
 * K_NO_WAIT = do not block — if full, return error immediately.
 * The GNSS task will retry after 500ms if the queue is full.
 *============================================================================*/
int queue_save_packet(const app_packet_t *packet)
{
    // send a packet to the queue
    int result = k_msgq_put(&packet_queue, packet, K_NO_WAIT);
    if (result != 0) {
        return -ENOMEM;  /* queue is full */
    }
    return 0;
}

/*==============================================================================
 * queue_take_packet
 * Called by LTE task when it wants to send a packet.
 * how_long_to_wait — K_NO_WAIT to return immediately if empty,
 *                    K_FOREVER to wait until a packet arrives.
 *============================================================================*/
int queue_take_packet(app_packet_t *packet, k_timeout_t how_long_to_wait)
{
    // take a packet from the queue
    int result = k_msgq_get(&packet_queue, packet, how_long_to_wait);
    if (result != 0) {
        return -EAGAIN;  /* queue is empty */
    }
    return 0;
}

/*==============================================================================
 * queue_count
 * How many packets are waiting right now.
 *============================================================================*/
uint32_t queue_count(void)
{
    // ask Zephyr how many items are currently in the queue
    return k_msgq_num_used_get(&packet_queue);
}


/*==============================================================================
 * packet_to_hex_string
 * Converts a packet to a hexadecimal string for debugging purposes.
 *============================================================================*/
// static int packet_to_hex_string(const app_packet_t *packet, char *hex_string, size_t hex_string_size)
// {
//     for (int i = 0; i < src_len; i++) {
//         /* Writes exactly 2 hex characters per byte */
//         sprintf(&hex_string_out[i * 2], "%02X", src_bytes[i]);
//     }
//     /* Append the null-terminator to make it a proper C string */
//     hex_string_out[src_len * 2] = '\0';
//     return 0;
// }

/*==============================================================================
 * queue_clear
 * Throw away all waiting packets.
 *============================================================================*/
void queue_clear(void)
{
    // tell Zephyr to clear the queue — it just resets the pointers, does not zero the memory
    k_msgq_purge(&packet_queue);
}
