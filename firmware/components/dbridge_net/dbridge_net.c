/**
 * @file dbridge_net.c
 * @brief microlink adapter: instance lifecycle plus an RX ring polled by Rust.
 *
 * Ported from jMosf (https://github.com/1jehuang/jcode), same MIT licence. The
 * differences are: MAVLink frames are up to 280 bytes (a jMosf command frame is
 * 21), and the local port is 14551 so that a ground station can keep 14550 for
 * its own socket.
 */

#include "dbridge_net.h"

#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"
#include "microlink.h"

static const char *TAG = "dbridge_net";

/// Serializes every raw-API `udp_sendto` in the process (the bridge task, the
/// WireGuard output path and the tcpip thread all reach lwIP through
/// `microlink_udp_send` or `wireguardif_output`).
///
/// lwIP is built with `CONFIG_LWIP_TCPIP_CORE_LOCKING` off, so its raw API must
/// not be entered from two contexts at once: `pbuf_alloc`/`pbuf_free` on the
/// shared pool interleave and corrupt the heap. That corruption is a
/// `LoadProhibited` inside `wireguardif_output` a fraction of a second later,
/// usually while a long transmit burst (a parameter replay) is running. The
/// mutex is recursive because the wrapped call can re-enter through the
/// WireGuard output callback.
static SemaphoreHandle_t s_tx_lock;

err_t dbridge_udp_sendto(struct udp_pcb *pcb, struct pbuf *p,
                         const ip_addr_t *dst_ip, u16_t dst_port)
{
    if (s_tx_lock != NULL) {
        xSemaphoreTakeRecursive(s_tx_lock, portMAX_DELAY);
    }
    err_t err = udp_sendto(pcb, p, dst_ip, dst_port);
    if (s_tx_lock != NULL) {
        xSemaphoreGiveRecursive(s_tx_lock);
    }
    return err;
}

/// Enough for a burst of ground-station traffic between two loop iterations.
#define RING_SLOTS 16
/// MAVLink 2 frames are at most 280 bytes (255-byte payload plus framing).
#define RING_MAX_PAYLOAD 512
#define MILINK_LOCAL_PORT 14551

typedef struct {
    uint32_t src_ip;
    uint16_t src_port;
    uint16_t len;
    uint8_t data[RING_MAX_PAYLOAD];
} ring_slot_t;

static ring_slot_t s_ring[RING_SLOTS];
static volatile uint32_t s_head;
static volatile uint32_t s_tail;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static microlink_t *s_ml;
static microlink_udp_socket_t *s_sock;
static uint32_t s_peer_ip;
static uint16_t s_peer_port;
static uint16_t s_local_port;
static uint32_t s_my_ip;
static bool s_socket_logged_failure;
static bool s_vpn_warned;
static bool s_ring_overflowed;

/* Tailscale auth keys are ~100 chars (tskey-auth-<id>-<secret>); 256 is
 * headroom, not a guess at the exact format. */
static char s_auth_key[256];
static char s_device_name[64];

static void rx_cb(microlink_udp_socket_t *sock, uint32_t src_ip, uint16_t src_port,
                  const uint8_t *data, size_t len, void *user_data)
{
    (void)sock;
    (void)user_data;

    if (len == 0 || len > RING_MAX_PAYLOAD) {
        ESP_LOGW(TAG, "drop %u-byte datagram (ring slot is %u)", (unsigned)len,
                 (unsigned)RING_MAX_PAYLOAD);
        return;
    }

    taskENTER_CRITICAL(&s_mux);
    uint32_t next = (s_head + 1) % RING_SLOTS;
    if (next == s_tail) {
        /* Full: drop the oldest instead of the newest. A ground station that
         * floods the link loses the least recent commands, and the counter
         * below tells the console it happened. */
        s_tail = (s_tail + 1) % RING_SLOTS;
        s_ring_overflowed = true;
    }
    ring_slot_t *slot = &s_ring[s_head];
    slot->src_ip = src_ip;
    slot->src_port = src_port;
    slot->len = (uint16_t)len;
    memcpy(slot->data, data, len);
    s_head = next;
    taskEXIT_CRITICAL(&s_mux);
}

static void state_cb(microlink_t *ml, microlink_state_t state, void *user_data)
{
    (void)ml;
    (void)user_data;
    ESP_LOGI(TAG, "microlink state -> %d", (int)state);
}

static void ensure_socket(void)
{
    if (s_sock != NULL || s_ml == NULL) {
        return;
    }
    if (!microlink_is_connected(s_ml)) {
        return;
    }

    s_my_ip = microlink_get_vpn_ip(s_ml);
    if (s_my_ip == 0) {
        /* Rate-limit: this is polled from the main loop. A tailnet node that
         * has just been created has no address until the control plane answers
         * with a MapResponse. */
        if (!s_vpn_warned) {
            ESP_LOGW(TAG, "connected but vpn_ip is 0, waiting for MapResponse");
            s_vpn_warned = true;
        }
        return;
    }
    s_vpn_warned = false;

    s_sock = microlink_udp_create(s_ml, s_local_port);
    if (s_sock == NULL) {
        if (!s_socket_logged_failure) {
            ESP_LOGE(TAG, "microlink_udp_create failed");
            s_socket_logged_failure = true;
        }
        return;
    }

    microlink_udp_set_rx_callback(s_sock, rx_cb, NULL);
    ESP_LOGI(TAG, "udp ready: local %u.%u.%u.%u:%u peer %u.%u.%u.%u:%u",
             (unsigned)((s_my_ip >> 24) & 0xFF), (unsigned)((s_my_ip >> 16) & 0xFF),
             (unsigned)((s_my_ip >> 8) & 0xFF), (unsigned)(s_my_ip & 0xFF),
             (unsigned)microlink_udp_get_local_port(s_sock),
             (unsigned)((s_peer_ip >> 24) & 0xFF), (unsigned)((s_peer_ip >> 16) & 0xFF),
             (unsigned)((s_peer_ip >> 8) & 0xFF), (unsigned)(s_peer_ip & 0xFF),
             (unsigned)s_peer_port);
}

esp_err_t dbridge_net_start(const dbridge_net_config_t *cfg)
{
    if (cfg == NULL || cfg->device_name == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_ml != NULL) {
        return ESP_OK;
    }

    strlcpy(s_auth_key, cfg->auth_key != NULL ? cfg->auth_key : "", sizeof(s_auth_key));
    strlcpy(s_device_name, cfg->device_name, sizeof(s_device_name));

    s_peer_ip = cfg->peer_ip;
    s_peer_port = cfg->peer_port;
    s_local_port = cfg->local_port != 0 ? cfg->local_port : MILINK_LOCAL_PORT;
    s_head = 0;
    s_tail = 0;
    s_socket_logged_failure = false;
    s_ring_overflowed = false;

    // Before microlink_init: it starts the tasks that will send.
    if (s_tx_lock == NULL) {
        s_tx_lock = xSemaphoreCreateRecursiveMutex();
        if (s_tx_lock == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    microlink_config_t ml_cfg = {0};
    ml_cfg.auth_key = s_auth_key;
    ml_cfg.device_name = s_device_name;
    ml_cfg.enable_derp = true;
    ml_cfg.enable_stun = true;
    ml_cfg.enable_disco = true;
    ml_cfg.max_peers = 8;
    ml_cfg.priority_peer_ip = s_peer_ip;

    s_ml = microlink_init(&ml_cfg);
    if (s_ml == NULL) {
        ESP_LOGE(TAG, "microlink_init failed");
        return ESP_FAIL;
    }

    microlink_set_state_callback(s_ml, state_cb, NULL);

    esp_err_t err = microlink_start(s_ml);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "microlink_start failed: %s", esp_err_to_name(err));
        microlink_destroy(s_ml);
        s_ml = NULL;
        return err;
    }

    ESP_LOGI(TAG, "microlink started as '%s'", s_device_name);
    return ESP_OK;
}

void dbridge_net_stop(void)
{
    if (s_sock != NULL) {
        microlink_udp_close(s_sock);
        s_sock = NULL;
    }
    if (s_ml != NULL) {
        microlink_stop(s_ml);
        microlink_destroy(s_ml);
        s_ml = NULL;
    }
    s_my_ip = 0;
}

bool dbridge_net_connected(void)
{
    ensure_socket();
    return s_ml != NULL && s_sock != NULL && microlink_is_connected(s_ml);
}

uint32_t dbridge_net_vpn_ip(void)
{
    ensure_socket();
    return s_my_ip;
}

int dbridge_net_state(void)
{
    if (s_ml == NULL) {
        return -1;
    }
    return (int)microlink_get_state(s_ml);
}

esp_err_t dbridge_net_send(const void *data, size_t len)
{
    ensure_socket();
    if (s_sock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_peer_ip == 0 || s_peer_port == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    return microlink_udp_send(s_sock, s_peer_ip, s_peer_port, data, len);
}

esp_err_t dbridge_net_send_to(const void *data, size_t len, uint32_t ip, uint16_t port)
{
    ensure_socket();
    if (s_sock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (ip == 0 || port == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    return microlink_udp_send(s_sock, ip, port, data, len);
}

int dbridge_net_poll(uint8_t *buf, size_t cap, size_t *out_len,
                     uint32_t *src_ip, uint16_t *src_port)
{
    if (buf == NULL || out_len == NULL) {
        return 0;
    }

    ensure_socket();

    int got = 0;
    bool overflowed;
    taskENTER_CRITICAL(&s_mux);
    overflowed = s_ring_overflowed;
    s_ring_overflowed = false;
    if (s_tail != s_head) {
        ring_slot_t *slot = &s_ring[s_tail];
        size_t len = slot->len;
        if (len <= cap) {
            memcpy(buf, slot->data, len);
            *out_len = len;
            if (src_ip != NULL) {
                *src_ip = slot->src_ip;
            }
            if (src_port != NULL) {
                *src_port = slot->src_port;
            }
            got = 1;
        }
        s_tail = (s_tail + 1) % RING_SLOTS;
    }
    taskEXIT_CRITICAL(&s_mux);

    if (overflowed) {
        ESP_LOGW(TAG, "rx ring overflow, oldest datagrams dropped");
    }

    return got;
}
