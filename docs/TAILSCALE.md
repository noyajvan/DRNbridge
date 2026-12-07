# Ground access over Tailscale

The relay and the ground station can be joined through Tailscale. The board
keeps using the public internet in TCP mode, or joins the tailnet itself in
tailnet mode. Tailscale gives each ground device a stable address, so a changing
ISP address does not break access.

```text
TCP mode:    board (4G, public internet) --> VPS relay 14553
             ground station (MP) ===== Tailscale =====> VPS relay 14552

Tailnet mode: board (4G) ===== Tailscale =====> ground station
```

## Public vs tailnet

| Reachable from | Ports |
|---|---|
| public internet | `22/tcp` (SSH, key auth), `14553/tcp` (drone TCP to the relay, token) |
| the tailnet only | `14552/tcp` (ground station to the relay), `14551/udp` (relay's ground-side UDP listener in tailnet mode, and the board's own tailnet MAVLink socket), `14550/udp` (direct tailnet Mission Planner / QGC) |

The relay forwards MAVLink between the drone connection on `14553` and the
ground connection on `14552`. In tailnet mode the relay is not in the telemetry
path at all: the board and the ground station exchange UDP datagrams directly.

Legacy ports removed by the firewall script: `14650/tcp` (old reverse tunnel),
`111/tcp` (rpcbind), and public `14550/udp`. The old GCS IP allowlist is cleared;
the firewall and the tailnet are the gate.

WireGuard direct connections use `41641/udp`. It is accepted by `iptables`; the
cloud security list must also allow it if a direct path is wanted.

## Ground station setup

1. Install Tailscale on the ground host and log into the same tailnet account.
   Check with `tailscale ip -4` (must return a `100.x` address) and
   `tailscale status`.
2. Choose one path:
   - Relay path: Mission Planner connects with `TCP` to the relay's tailnet
     address, port `14552`.
   - Direct tailnet path: Mission Planner uses `UDPCl` to the board's tailnet
     address, port `14551`. QGroundControl can use a UDP link on port `14550`.
     In both cases the ground station must send a heartbeat first; the board
     replies to the source of the last datagram it accepted.
3. Press Connect.

The board's tailnet address is printed by `STATUS` and by the boot log. Do not
guess it from an old note; a node that was re-registered can come back with a
different address or a `-1` suffix.

## Gotcha: a third-party VPN kill switch

Symptom on Windows: Tailscale is up and `tailscale ping` to the relay works, but
every TCP connection to a `100.x` address fails with "An attempt was made to
access a socket in a way forbidden by its access permissions" (WSAEACCES), and
`ping` says "General failure".

A third-party VPN can hold the default route and its kill switch can block
Tailscale traffic. Windows Firewall may still show outbound traffic as allowed,
so the firewall is not the cause. Disconnect the VPN while flying, or add
Tailscale to the VPN's split tunnel.

## Direct vs relayed

If `tailscale ping` reports that a direct connection was not established, the
tailnet is using a DERP relay. That works, but adds latency. To allow a direct
path:

- `iptables` accepts `udp/41641` after `vps/tailnet-firewall.sh` runs.
- The cloud provider must also allow ingress `udp/41641` from `0.0.0.0/0`.

## Optional ACL tightening

Tailscale access controls can restrict ground devices to the ports they need:

```json
{
  "acls": [
    {
      "action": "accept",
      "src": ["autogroup:member"],
      "dst": ["relay:22,14552,14553,14550,14551"]
    }
  ]
}
```

Replace `relay` with the relay's tailnet node name.

## Applying and reverting the firewall

`vps/tailnet-firewall.sh` is idempotent and is run as root on the relay host. It
trusts the `tailscale0` interface, removes public accept rules for the
ground-station ports, removes the legacy tunnel and rpcbind rules, clears the
old exact-IP allowlist, and persists the result with `netfilter-persistent`.

Before running it, copy `/etc/iptables/rules.v4` somewhere safe. To revert,
restore that file and run `netfilter-persistent reload`.

See [`../vps/README.md`](../vps/README.md) for the relay side and
[`MICROLINK.md`](MICROLINK.md) for the board's tailnet transport.

## Auth keys

The board registers with the key typed at `TSKEY=` and stores the resulting node
key in NVS. The node key survives a reflash that does not erase NVS.

- Use a reusable key for a board that is reflashed often.
- Use a one-shot key for a unit handed to a field operator.
- Never commit a key or a key id. `STATUS` prints only `set` or `none`.
- If a key is exposed, revoke it in the admin console and mint a new one.

A key rejected by the control plane produces `auth failed` on `STATUS`. The
stack retries forever, so the fix is a new `TSKEY=` followed by `SAVE`.
