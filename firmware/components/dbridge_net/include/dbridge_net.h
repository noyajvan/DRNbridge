/**
 * @file dbridge_net.h
 * @brief Thin C shim over microlink for the DRNbridge firmware.
 *
 * Rust never touches microlink structs: this component owns the instance, the
 * UDP socket and a small ring of received datagrams. The firmware polls the
 * ring from its main loop, so the MAVLink bridge, the console and the LED stay
 * on one thread.
 *
 * Why a ring and not a callback into Rust: microlink delivers datagrams from
 * its own task, and `drnbridge_core::Bridge` is not Sync. Handing bytes over is
 * cheaper to reason about than locking the bridge.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "lwip/pbuf.h"
#include "lwip/udp.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief `udp_sendto` under a process-wide lock.
 *
 * lwIP is built without `CONFIG_LWIP_TCPIP_CORE_LOCKING`, so `udp_sendto` may
 * not be entered from two contexts at once. `microlink` and `wireguard_lwip`
 * are patched at build time (`scripts/build.sh`) to call this instead of lwIP's
 * raw function, because the bridge task and the WireGuard/tcpip path both send
 * and their `pbuf`s corrupt the heap when they interleave.
 */
err_t dbridge_udp_sendto(struct udp_pcb *pcb, struct pbuf *p,
                         const ip_addr_t *dst_ip, u16_t dst_port);

typedef struct {
    const char *auth_key;    /* Tailscale auth key; empty = not usable */
    const char *device_name; /* node name in the tailnet, e.g. "drnbridge" */
    uint32_t peer_ip;        /* host byte order: the ground station's 100.x */
    uint16_t peer_port;      /* 14550 by convention */
    uint16_t local_port;     /* 0 = MILINK_LOCAL_PORT (14551) */
} dbridge_net_config_t;

/** Start microlink. Wi-Fi must already be connected. */
esp_err_t dbridge_net_start(const dbridge_net_config_t *cfg);

/** Stop and destroy the instance (NULL-safe). */
void dbridge_net_stop(void);

/** True when the tailnet link is up and the UDP socket exists. */
bool dbridge_net_connected(void);

/** Assigned tailnet IP in host byte order, 0 if not assigned yet. */
uint32_t dbridge_net_vpn_ip(void);

/** Current microlink state as an integer, -1 when not started. */
int dbridge_net_state(void);

/** Send one datagram to the configured peer. */
esp_err_t dbridge_net_send(const void *data, size_t len);

/**
 * @brief Send one datagram to an explicit peer.
 *
 * The ground station may talk to us from an ephemeral port (Mission Planner's
 * "UDPCl" mode does). Replying to the configured peer port instead would send
 * telemetry to a socket nobody is reading, so the bridge learns the source of
 * the last ground-station datagram and answers there.
 */
esp_err_t dbridge_net_send_to(const void *data, size_t len, uint32_t ip, uint16_t port);

/**
 * @brief Pop one received datagram.
 * @return 1 if a datagram was copied, 0 if the ring is empty.
 */
int dbridge_net_poll(uint8_t *buf, size_t cap, size_t *out_len,
                     uint32_t *src_ip, uint16_t *src_port);

#ifdef __cplusplus
}
#endif
