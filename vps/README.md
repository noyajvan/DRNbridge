# VPS relay and tailnet firewall

This directory is the relay-host side of DRNbridge. It is telemetry only:
MAVLink between a board and a ground station. There is no video service here.

## Data path

```text
board --TCP 14553--> VPS relay --TCP 14552--> ground station (Mission Planner)
```

The relay process is `firmware/scripts/udp_relay_vps.py`. It accepts an outgoing
TCP connection from the board on `14553`, accepts ground-station TCP clients on
`14552`, and forwards MAVLink bytes in both directions. It also has a UDP
ground-station listener on `14551` for tailnet access.

The board identifies itself with a `DB <token>` line before telemetry when a
`token` file exists next to the relay. Ground stations are not asked for a
handshake.

## Ports

| Port | Proto | Who | Reachable from |
|---|---|---|---|
| `22` | TCP | SSH administration | public internet, key auth |
| `14553` | TCP | board to relay | public internet |
| `14552` | TCP | ground station to relay | tailnet only |
| `14551` | UDP | ground station to relay, tailnet mode | tailnet only |
| `41641` | UDP | Tailscale WireGuard direct path | public internet, if a direct path is wanted |

The relay host opens the drone port to the public internet because the board
uses a normal outbound TCP connection. The ground-station side is kept off the
public internet by `tailnet-firewall.sh`.

## Firewall

`tailnet-firewall.sh` is idempotent and is run as root on the relay host:

```bash
sudo vps/tailnet-firewall.sh
```

It performs these steps:

- accepts traffic arriving on the `tailscale0` interface;
- removes public accept rules for the ground-station ports `14552/tcp`,
  `14551/udp`;
- removes the legacy tunnel port `14650/tcp`, rpcbind `111/tcp` and public
  `14550/udp`;
- clears `/opt/drone-relay/allow.txt`, because the old exact-IP allowlist does
  not match tailnet addresses and the firewall is the gate now;
- disables the old `drone-tunnel` service;
- persists the rules with `netfilter-persistent`.

Copy `/etc/iptables/rules.v4` before running it. To revert, restore that file and
run `netfilter-persistent reload`.

The cloud provider's security list is a second layer. It must allow `22/tcp`,
`14553/tcp` and, for a direct tailnet path, `udp/41641`. It should not expose
`14552`, `14551` or `14550` to the public internet.

## Relay setup

1. Place the relay script and its optional token on the relay host:

   ```bash
   sudo install -m755 firmware/scripts/udp_relay_vps.py /opt/drone-relay/udp_relay_vps.py
   printf '%s\n' '<token>' | sudo tee /opt/drone-relay/token >/dev/null
   sudo chmod 600 /opt/drone-relay/token
   ```

2. Run it under the host's service manager. This directory does not ship a
   systemd unit.

3. Configure the board with the relay's public address:

   ```text
   HOST=<relay-public-ip>
   TOKEN=<token>
   NET=tcp
   SAVE
   ```

4. Configure the ground station with the relay's tailnet address and port
   `14552`.

If the token is empty, the board sends no handshake and the relay accepts the
drone without one. Do not expose a tokenless relay to an untrusted network.

## Probes

Both probes are run from the ground side and print latency samples. They need
Python 3; `mavlink_rtt.py` also needs `pymavlink`.

Measure TCP connect time to the relay's ground port:

```bash
python3 vps/tests/tcp_rtt.py <relay-tailnet-ip> 14552
```

Measure a MAVLink request and response through the relay. The probe asks for
one parameter and waits for `PARAM_VALUE`:

```bash
python3 vps/tests/mavlink_rtt.py <relay-tailnet-ip> 14552 20
```

Both probes use TCP, so they measure the relay path on `14552`. Direct tailnet
MAVLink uses UDP on `14551` and is timed with the ground-station software.

## See also

- [`../docs/TAILSCALE.md`](../docs/TAILSCALE.md): public vs tailnet ports,
  ground-station setup and the VPN kill-switch gotcha.
- [`../docs/MICROLINK.md`](../docs/MICROLINK.md): the board's tailnet transport.
- [`../docs/ARCHITECTURE.md`](../docs/ARCHITECTURE.md): transport selection and
  message flow.
