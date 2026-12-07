#!/usr/bin/env bash
# DRNbridge relay hardening: the ground-station side is reachable only over the
# tailnet (Tailscale), while the board keeps using the public internet:
#
#   public internet keeps:  22/tcp (SSH, key), 14553/tcp (board TCP, token)
#   tailnet only:           14552/tcp (ground station to relay),
#                           14551/udp (ground station, tailnet mode),
#                           14550/udp (direct tailnet Mission Planner / QGC)
#   removed outright:       14650 (legacy tunnel, unauthenticated), 111 (rpcbind),
#                           14550/udp public accept (legacy drone UDP)
#
# The legacy video ports (5600, 8081, 8554, 8888, 8889, 8189) are removed too:
# DRNbridge carries MAVLink only and no video service runs on this host.
#
# Idempotent. Run as root on the relay host. Revert with:
#   netfilter-persistent save   # after restoring the old rules from backup
# or simply re-add the ACCEPT rules.
set -euo pipefail

need() { command -v "$1" >/dev/null 2>&1 || { echo "missing: $1" >&2; exit 1; }; }
need iptables
need netfilter-persistent

echo "== before =="
iptables -S INPUT | sed -n '1,40p'

# 1. Trust the tailnet interface: allow everything arriving over Tailscale.
#    Inserted at the top so it precedes the trailing REJECT.
iptables -C INPUT -i tailscale0 -j ACCEPT 2>/dev/null \
  || iptables -I INPUT 1 -i tailscale0 -j ACCEPT

# 2. Remove public ACCEPT rules for the ground-station and legacy video ports.
for p in 14552 8081 8554 8888 8889; do
  iptables -D INPUT -p tcp --dport "$p" -j ACCEPT 2>/dev/null || true
done
for p in 14551 5600 8189; do
  iptables -D INPUT -p udp --dport "$p" -j ACCEPT 2>/dev/null || true
done
# Unused / legacy: legacy tunnel, rpcbind, legacy drone UDP.
iptables -D INPUT -p tcp --dport 14650 -j ACCEPT 2>/dev/null || true
iptables -D INPUT -p tcp --dport 111   -j ACCEPT 2>/dev/null || true
iptables -D INPUT -p udp --dport 14550 -j ACCEPT 2>/dev/null || true

# 3. The GCS allowlist in the relay matches exact IPs, which the tailnet CGNAT
#    addresses are not; the firewall is the gate now, so clear it (empty = any).
: > /opt/drone-relay/allow.txt

# 4. The legacy reverse tunnel (port 14650) accepts anonymous telemetry into the
#    flight-controller path; it is unused (no connections) and disabled here.
systemctl disable --now drone-tunnel 2>/dev/null || true

# 5. Persist across reboot.
netfilter-persistent save

echo "== after =="
iptables -S INPUT | sed -n '1,40p'
echo
echo "listening now:"
ss -tlnp | grep -E ':(1455[0-9]|14650)' || true
