# Wi-Fi setup mode (APSTA)

A board that is not connected to its configured network raises an open access
point with a small configuration page. This lets a blank board be provisioned
from a browser without a cable. The rest of the time the access point is off.

The pure state machine is in `crates/drnbridge-core/src/wifi_setup.rs`. The
firmware drives it in `firmware/src/platform.rs` and serves the page from
`firmware/src/setup.rs`.

## States

```text
BOOT --> APSTA

APSTA   Not connected to the configured network.
        AP is up, open, with the configuration page at http://192.168.4.1/
        The station keeps trying to join the configured Wi-Fi network.
        Idle timer: 60 s since the last configuration-page request.

STA     Connected to the configured network and has an IP address.
        AP and configuration server are off.
        A later link loss stays in STA and reconnects. The AP does not reopen.

OFF     Radio off after 60 s without configuration-page activity in APSTA.
        Only WIFI ON on the console or a reset brings the radio back.
```

## APSTA rules

- Entered at boot whenever the station is not connected to the configured
  network. An empty configuration counts as not connected.
- Activity means any HTTP request to the configuration server. Every request
  resets the timer, including a page load and a form submit.
- The timer expires after 60 s with no activity. This covers both "nobody
  connected" and "a client connected but sent nothing".
- On timeout the radio turns off. It does not retry by itself.
- On a station connection with an IP address, the AP and server stop and the
  state becomes STA.
- Once in STA, a lost link does not reopen the AP.

## Configuration page

The page is served at `http://192.168.4.1/` and has fields for:

| Field | Console equivalent |
|---|---|
| `ssid` | `SSID=` |
| `pass` | `PASS=` |
| `host` | `HOST=` |
| `token` | `TOKEN=` |
| `baud` | `BAUD=` |

Submitting the form queues the same command lines the USB console accepts, then
`SAVE`. The firmware feeds them through the same command parser, so both paths
behave identically. `SAVE` persists to NVS and reboots.

The AP is open and the page has no login. The only protection is the 60 s
inactivity timeout. The window exists only while the board is unprovisioned.
Anyone in range during that window can read or rewrite the configuration.

The setup AP SSID is a compile-time constant (`SETUP_AP_SSID` in
`firmware/src/consts.rs`).

## Not in scope

- An AP password or a login for the configuration page.
- Bluetooth provisioning.
- MAVLink-based configuration.

## See also

- [`../README.md`](../README.md): console commands and quick start.
- [`MICROLINK.md`](MICROLINK.md): the tailnet transport.
- [`ARCHITECTURE.md`](ARCHITECTURE.md): how the setup page and console share
  the command parser.
