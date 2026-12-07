#!/usr/bin/env bash
# Build the DRNbridge firmware.
#
# Env:
#   EXPORT_ESP        path to export-esp.sh (default: ~/export-esp.sh)
#   ESP_IDF_TOOLS_INSTALL_DIR
#                     e.g. custom:/path/to/other/firmware/.embuild/espressif to
#                     reuse an existing ESP-IDF instead of downloading one
#   DRNBRIDGE_MICROLINK_OS
#                     Hostinfo.OS reported to the Tailscale control plane
#                     (default: esp32 = upstream, no patch)
#   DRNBRIDGE_DERP_REGION
#                     home DERP relay region id (default: 22 = Warsaw, 0 = upstream)
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"

EXPORT_ESP="${EXPORT_ESP:-$HOME/export-esp.sh}"
if [ -z "${IDF_PATH:-}" ] && [ -f "$EXPORT_ESP" ]; then
    # shellcheck disable=SC1090
    source "$EXPORT_ESP" >/dev/null
fi

cd "$ROOT/firmware"

# esp-idf-sys copies extra components into its build dir, so edits to C sources
# only reach the build after its build script runs again. Force that when a C
# component changed since the last successful build.
STAMP="target/.c_components_stamp"
mkdir -p target
if [ ! -f "$STAMP" ] || [ -n "$(find components/dbridge_net -newer "$STAMP" -name '*.[ch]' -print -quit)" ]; then
    for d in target/xtensa-esp32s3-espidf/*/build/esp-idf-sys-* \
             target/xtensa-esp32s3-espidf/*/.fingerprint/esp-idf-sys-*; do
        [ -e "$d" ] && rm -rf "$d"
    done
fi

cargo +esp build --release "$@"

# ---------------------------------------------------------------------------
# Local patches over the registry component (fugo101/microlink 3.2.0).
#
# 1. ML_DERP_REGION. Upstream pins the home DERP relay to region 9 (Dallas).
#    With no direct path (symmetric NAT or carrier CGNAT on both ends) every
#    packet goes through that relay, and a wrong continent is the single largest
#    term in the round trip: 500 ms from Ukraine, ~150 ms via Warsaw (region 22).
#
# 2. Hostinfo.OS. microlink 3.2.0 hardcodes "esp32". A node that was *first*
#    registered with a different OS string gets no address from the control
#    plane ("node OS changed since last connection"), which shows up as
#    microlink_get_vpn_ip() == 0 forever. Only matters for an existing node, so
#    the default here is upstream ("esp32").
#
# 3. Vendor `printf`. wireguard_lwip prints 20 lines per handshake and per
#    received packet to stdout, which is the same USB console the operator
#    types into: it rates at ~100 packets/s once telemetry flows, and it splits
#    our own replies in half (a `STATUS` answer arrives interleaved with
#    `[WG_RX] ...`). The calls are not behind `WG_DEBUG`, so they are renamed
#    into a no-op here instead of raising a log level.
#
# 4. Serialized UDP transmit. `microlink_udp_send` (our task) and
#    `wireguardif_output` (WireGuard/tcpip path) both call lwIP's raw
#    `udp_sendto`, and this build has `CONFIG_LWIP_TCPIP_CORE_LOCKING` off, so
#    two concurrent calls corrupt the pbuf heap. The symptom is a
#    `Guru Meditation ... LoadProhibited` inside `wireguardif_output` a moment
#    after a long transmit burst - a parameter replay kills the board. The
#    vendor sources already warn about it in `ml_wg_mgr.c`. Instead of forking
#    15k lines of C, the files that send are rewritten to call
#    `dbridge_udp_sendto`, which takes a recursive mutex around lwIP.
# ---------------------------------------------------------------------------
patch_microlink() {
    local want_os="${DRNBRIDGE_MICROLINK_OS:-esp32}"
    local want_region="${DRNBRIDGE_DERP_REGION:-22}"
    local base src changed=0

    base="$(ls -d target/xtensa-esp32s3-espidf/*/build/esp-idf-sys-*/out/managed_components/fugo101__microlink 2>/dev/null | head -1)"
    [ -n "$base" ] || return 0
    src="$base/src/ml_coord.c"

    if [ "$want_os" != "esp32" ] && [ -f "$src" ] \
       && ! grep -q "hostinfo, \"OS\", \"$want_os\"" "$src"; then
        sed -i "s/hostinfo, \"OS\", \"[a-z0-9]*\"/hostinfo, \"OS\", \"$want_os\"/" "$src"
        echo "microlink: Hostinfo.OS -> '$want_os'"
        changed=1
    fi

    # The region constant lives in a header; patching the header makes CMake want
    # to reconfigure, which needs the full ESP-IDF env. Patch the three .c files
    # that use it instead: a source-only change is recompiled by ninja directly.
    if [ "$want_region" != "0" ]; then
        local f
        for f in ml_coord.c ml_derp.c ml_stun.c; do
            f="$base/src/$f"
            [ -f "$f" ] || continue
            grep -q "DRNBRIDGE_DERP_REGION" "$f" && continue
            sed -i "s/\bML_DERP_REGION\b/DRNBRIDGE_DERP_REGION/g" "$f"
            sed -i "1i #define DRNBRIDGE_DERP_REGION $want_region /* DRNbridge: nearest relay */" "$f"
            echo "microlink: home DERP region -> $want_region ($(basename "$f"))"
            changed=1
        done
    fi

    # Vendor printfs: rename the call sites to a no-op. They are not behind
    # WG_DEBUG, and the file's own WG_DEBUG definition must stay untouched, so
    # only lines that *start* with the call are rewritten.
    local wg
    wg="$(ls -d target/xtensa-esp32s3-espidf/*/build/esp-idf-sys-*/out/managed_components/fugo101__wireguard_lwip/src/wireguardif.c 2>/dev/null | head -1)"
    if [ -n "$wg" ] && ! grep -q "define drnbridge_quiet" "$wg"; then
        sed -i '1i #define drnbridge_quiet(...) ((void)0) /* DRNbridge: vendor stdout chatter */' "$wg"
        sed -i -E 's/^([[:space:]]*)printf\("/\1drnbridge_quiet("/' "$wg"
        echo "microlink: vendor printfs silenced ($(grep -c 'drnbridge_quiet(' "$wg") call sites)"
        changed=1
    fi

    # Serialized TX: every raw `udp_sendto` goes through dbridge_udp_sendto.
    # `\budp_sendto` does not match `disco_udp_sendto` or `udp_sendto_if`.
    local tx
    for tx in \
        "$base/src/ml_udp.c" \
        "$base/src/ml_wg_mgr.c" \
        "$base/src/ml_zerocopy.c" \
        "$(dirname "$wg")/wireguardif.c"; do
        [ -f "$tx" ] || continue
        grep -q "dbridge_udp_sendto" "$tx" && continue
        sed -i '1i /* DRNbridge: serialized TX, see dbridge_net.h */\n#include "lwip/udp.h"\nerr_t dbridge_udp_sendto(struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *dst_ip, u16_t dst_port);' "$tx"
        sed -i -E 's/\budp_sendto\(/dbridge_udp_sendto(/g' "$tx"
        echo "microlink: serialized udp_sendto in $(basename "$tx")"
        changed=1
    done

    # cargo does not recompile C sources on its own: esp-idf-sys copies the
    # component into its build tree and only ninja compiles it. If the patch is
    # already in place and the object files predate a fresh copy of the pristine
    # source, the archive silently keeps the old printfs (seen as [WG_RX] lines
    # on the console after a build that reported success). Touching the file
    # every time makes ninja rebuild exactly one object.
    [ -n "$wg" ] && touch "$wg"

    if [ "$changed" = 1 ]; then
        local ninja build
        ninja="$(command -v ninja || ls -d "$PWD"/.embuild/espressif/tools/ninja/*/ninja 2>/dev/null | head -1)"
        build="$(cd "$(dirname "$src")/../../../build" && pwd)"
        ( cd "$build" && "$ninja" >/dev/null )
        # Relink the Rust binary so it picks up the regenerated libespidf.a.
        touch src/main.rs
        cargo +esp build --release "$@"
    fi
}
patch_microlink "$@"

touch "$STAMP"
