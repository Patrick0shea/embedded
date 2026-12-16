/*
 * Remote-control link: WiFi STA + UDP server feeding the command queue.
 * See rc_link.h for the design and the wire format.
 */
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "lwip/sockets.h"

#include "car_types.h"
#include "rc_link.h"

static const char *TAG = "rc";

/* The rc task writes these and the telemetry task reads them. s_peer is a
 * struct, so copying it is not atomic: guard it. On ESP-IDF a critical
 * section takes a spinlock (portMUX_TYPE), so it also holds off the other
 * core, not just interrupts on this one. */
static portMUX_TYPE       s_peer_lock = portMUX_INITIALIZER_UNLOCKED;
static struct sockaddr_in s_peer;          /* last sender; sin_port 0 = none */
static int                s_sock = -1;

/* ---- WiFi bring-up ------------------------------------------------------- */

/* Keep trying to (re)associate: the link is best-effort, the car just stops
 * (SAFE_STALE_CMD) while it is down. */
static void on_wifi_event(void *arg, esp_event_base_t base,
                          int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "wifi down, reconnecting");
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = data;
        ESP_LOGI(TAG, "joined %s, ip " IPSTR ", listening udp/%d",
                 RC_WIFI_SSID, IP2STR(&e->ip_info.ip), RC_UDP_PORT);
    }
}

static void wifi_start(void)
{
    /* WiFi stores calibration data in NVS; bring it up first. */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi_event, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, on_wifi_event, NULL, NULL));

    wifi_config_t cfg = {
        .sta = {
            .ssid     = RC_WIFI_SSID,
            .password = RC_WIFI_PASS,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
}

/* ---- UDP receive loop ---------------------------------------------------- */

static int open_udp_socket(void)
{
    const int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "socket() failed: errno %d", errno);
        return -1;
    }
    const struct sockaddr_in addr = {
        .sin_family      = AF_INET,
        .sin_port        = htons(RC_UDP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(sock, (const struct sockaddr *)&addr, sizeof addr) < 0) {
        ESP_LOGE(TAG, "bind() failed: errno %d", errno);
        close(sock);
        return -1;
    }
    return sock;
}

void rc_link_task(void *arg)
{
    QueueHandle_t command_q = (QueueHandle_t)arg;

    wifi_start();

    int sock = -1;
    uint32_t last_seq = 0;   /* for dropping reordered/duplicate DRIVE packets */

    for (;;) {
        if (sock < 0) {
            sock = open_udp_socket();
            if (sock < 0) {
                vTaskDelay(pdMS_TO_TICKS(500));   /* retry; stack may not be up yet */
                continue;
            }
            s_sock = sock;
        }

        rc_packet_t p;
        struct sockaddr_in src;
        socklen_t src_len = sizeof src;
        const int n = recvfrom(sock, &p, sizeof p, 0,
                               (struct sockaddr *)&src, &src_len);
        if (n < 0) {
            ESP_LOGW(TAG, "recvfrom() errno %d, reopening socket", errno);
            s_sock = -1;
            close(sock);
            sock = -1;
            continue;
        }
        if (n != (int)sizeof p || p.magic != RC_MAGIC || p.version != RC_VERSION)
            continue;   /* not ours / truncated: ignore silently */

        /* Streamed DRIVE set-points may arrive out of order; keep only the
         * newest. One-shot commands (stop, missions) always pass through. */
        if (p.type == NAV_CMD_DRIVE && (int32_t)(p.seq - last_seq) <= 0)
            continue;
        last_seq = p.seq;

        taskENTER_CRITICAL(&s_peer_lock);
        s_peer = src;                       /* telemetry goes back here */
        taskEXIT_CRITICAL(&s_peer_lock);

        const nav_cmd_t cmd = {
            .type      = (nav_cmd_type_t)p.type,
            .mode      = (heading_mode_t)p.mode,
            .speed     = p.speed,
            .heading   = DEG2RAD(p.heading_deg),
            .value     = p.value,
            .seq       = p.seq,
            .t_sent_us = p.t_sent_us,
        };
        /* Never block the link on a full queue: drop and rely on the stream. */
        xQueueSend(command_q, &cmd, 0);
    }
}

void rc_link_send(const char *buf, size_t len)
{
    taskENTER_CRITICAL(&s_peer_lock);
    const struct sockaddr_in peer = s_peer;
    taskEXIT_CRITICAL(&s_peer_lock);

    const int sock = s_sock;
    if (sock < 0 || peer.sin_port == 0)
        return;                             /* nobody has sent to us yet */
    /* lwIP lets one task send while another blocks in recvfrom() on the
     * same socket. MSG_DONTWAIT: drop the line rather than wait. */
    sendto(sock, buf, len, MSG_DONTWAIT, (const struct sockaddr *)&peer, sizeof peer);
}
