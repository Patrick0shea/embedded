/*
 * Super-lightweight remote-control link (WiFi / UDP).
 *
 * A laptop streams drive commands as fixed-size UDP datagrams; the RC task
 * decodes each one into a nav_cmd_t and pushes it onto the same command
 * queue the console `host_task` uses. The realtime control task (pinned to
 * CORE_0) is unaware of where a command came from; it just drains the queue.
 *
 * The link is deliberately loss-tolerant: a dropped packet is one missed
 * set-point, and if packets stop arriving the firmware's stale-command
 * safety (cmd_timeout_s -> SAFE_STALE_CMD) stops the car on its own. The RC
 * task therefore never blocks the control loop and never retransmits.
 *
 * Pinning: create this task on CORE_1 (APP_CPU). To keep CORE_0 free for the
 * control loop, the WiFi driver and lwIP tasks must also be moved off CORE_0
 * (see sdkconfig.defaults: CONFIG_ESP_WIFI_TASK_CORE_ID / lwIP affinity).
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"  // IWYU pragma: keep  (must precede queue.h)
#include "freertos/queue.h"

/* ---- link configuration (override with -D at build time) ----------------- */
#ifndef RC_WIFI_SSID
#define RC_WIFI_SSID "ELEGOO-E48C05F9D108" /* the camera module's own Wi-Fi (open) */
#endif
#ifndef RC_WIFI_PASS
#define RC_WIFI_PASS ""              /* the camera network has no password    */
#endif
#ifndef RC_UDP_PORT
#define RC_UDP_PORT 5005             /* laptop -> car datagrams land here     */
#endif

/* ---- wire format --------------------------------------------------------- */
/*
 * One command per UDP datagram, little-endian (ESP32 and x86 are both LE),
 * no padding. Keep this struct and tools/rc_sender.py byte-for-byte in sync;
 * the Python struct format is "<HBBB I q f f f" (29 bytes).
 *
 * `t_sent_us` is the sender's clock: only comparable to the car's clock for
 * latency if the two are synchronised, so treat it as a sender tag, not an
 * absolute time. `seq` must increase monotonically; the RC task uses it to
 * drop reordered/duplicate DRIVE packets.
 */
#define RC_MAGIC   0x4352u           /* 'CR', byte order check                */
#define RC_VERSION 1u

typedef struct __attribute__((packed)) {
    uint16_t magic;        /* RC_MAGIC                                        */
    uint8_t  version;      /* RC_VERSION                                      */
    uint8_t  type;         /* nav_cmd_type_t                                  */
    uint8_t  mode;         /* heading_mode_t (DRIVE only)                     */
    uint32_t seq;          /* sender sequence, monotonic                      */
    int64_t  t_sent_us;    /* sender timestamp (microseconds)                 */
    float    speed;        /* m/s                                             */
    float    heading_deg;  /* degrees; sign + = left, interpreted per `mode`  */
    float    value;        /* mission parameter (e.g. side length, metres)    */
} rc_packet_t;

/* Must match tools/rc_sender.py's struct.Struct("<HBBB I q f f f"). If this
 * fails, the wire format drifted and the laptop and car disagree. */
_Static_assert(sizeof(rc_packet_t) == 29, "rc_packet_t must be 29 packed bytes");

/* Start the WiFi STA, bind the UDP socket and loop forever decoding packets
 * into `command_q`. Intended as the body of a task pinned to CORE_1; `arg`
 * is the QueueHandle_t of the command queue. */
void rc_link_task(void *arg);

/* Send `buf` to whoever last sent us a valid packet (the laptop), so status
 * reaches it without the USB cable. Never blocks; a no-op until the first
 * packet arrives. Safe to call from another task. */
void rc_link_send(const char *buf, size_t len);
