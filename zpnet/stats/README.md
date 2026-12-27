# ZPNet STATS

Start the usual STATS process, then the optional Dashboard. No new service or
CHOOSENET hook is needed. STATS already subscribes to CLOCKS and PHOTONS.
METRICS, acquisition, campaign math and the REST API are unchanged.

* `python3 -m zpnet.stats` serves the existing phone page at `/` on port 8080.
  Both it and the Dashboard read `/display.json`. Change the readout in
  `display.py`, not in JavaScript, pygame or the remote relay.
* `python3 -m zpnet.dashboard` shows only STATS, without screen rotation or
  lock/step controls. Esc exits. It polls 127.0.0.1, even without cellular
  service, and recovers if STATS restarts. For a custom STATS `--port`, match
  it with Dashboard `--stats-port`. STATS must listen on loopback or 0.0.0.0.
* Keep the existing HTTP port and 8765 **private**. The raw `/stats.json` and
  8765 `/stats` routes include the formatted `photons_panel` for the original
  React client. The old 8765 `/` mirror still receives
  header/body text from loopback 8766, now showing STATS. None of these
  routes is the public feed.

## Phone access without cell service

With the Pi and phone on the same Wi-Fi, bookmark **http://zpnet.local:8080/**.
The page reads the Pi directly, even if Mule Corpus is unreachable. It polls
again after a dropped connection and refreshes when the tab becomes visible.
The optional 3270 font comes from the Pi. Without that file the browser uses
its own monospace font.

If the hotspot does not resolve `zpnet.local`, run `ip -4 -br addr` on the Pi
and substitute its current Wi-Fi address for the hostname. Leave off the
subnet suffix. The hotspot must allow the phone to reach the Pi. Keep these
ports on trusted networks and do not forward them to the Internet.

Run `zt road_connectivity_test -v` from the Pi, then restart only these two
services and check the local listener.

```sh
sudo systemctl restart zpnet-stats.service zpnet-choosenet.service
ss -ltn 'sport = :8080'
curl -fsS http://127.0.0.1:8080/display.json
```

The default listener is `0.0.0.0:8080`. If it shows only `127.0.0.1`, inspect
`systemctl cat zpnet-stats.service` for a local override. Use `--host 0.0.0.0`
on the existing command for both Dashboard and phone access. Keep the token
file setting for the remote viewer. A custom `--port` also changes the URL.

## Wi-Fi recovery on the road

CHOOSENET leaves an associated Wi-Fi network alone when it has a default
IPv4 gateway, even if the cellular uplink is down. If that gateway disappears,
it checks local GNSS speed and confirms the route loss after 10 seconds.
Motion at either check (at least 0.5 mph, fix age at most 3 seconds) skips
`choosenet.sh` for this attempt. The next normal check is 120 seconds later.
This works without a campaign. If neither check shows motion, including
when GNSS stays unavailable, the usual unattended recovery can proceed.

To test while parked, keep the hotspot running, disable its mobile data and
open the bookmark. SYSTEM TIME should keep advancing if the instruments are
live. Restore mobile data and verify the remote viewer reconnects. Check
`journalctl -u zpnet-choosenet.service -b -g 'motion detected'` for skipped
recoveries after a drive. No log entry is expected if the gateway stayed up.

## Check locally before publishing

Run from the suite root with the Pi's Python environment:

```sh
python3 -m unittest discover -s tests -p 'test_stats*.py'
python3 tests/photons_stats_sd_test.py
python3 tests/photons_metrics_alpha_test.py
python3 tests/ten_min_population_symmetry_test.py
python3 tests/ten_min_population_symmetry_test.py --nor12
```

After restarting STATS, inspect exactly what the public projection of one
local reading would contain. This command does not contact the relay:

```sh
curl -fsS http://127.0.0.1:8080/stats.json |
  python3 -c 'import sys,json; from zpnet.stats.publisher import public_frame; print(public_frame(json.load(sys.stdin)))' |
  python3 -m json.tool
```

Altitude is in meters (feet). The phone and public readout use the same display
model. Both include current and last LANTERN and TEMPEST names, including any
place names the operator uses, and the PHOTONS movement and parking codes.
Choose names intended for public display. The relay accepts printable titles
up to 96 characters. STATS substitutes a dash for unsupported characters.
The feed omits raw coordinates, speed, distance and free-form diagnostics.

## Reading PHOTONS

The first line names the mode and its current state. The second line shows
the reason for a hold or the coefficient revision alongside the HIGH1 voltage
used by NOR14-HIGH1. The **b** row shows the applied correction in ps and
marks **CROSSOVER** when the published edge separation is inside the crossover
region. Older q revisions retain the dimensionless q readout.
During dwell the panel also shows elapsed and required seconds.

* **TRAINING** means automatic training is selected. **ACTIVE** accepts
  observations. A coefficient can take several minutes to change. **WAIT**
  means parked dwell is in progress. **HOLD** explains what prevents training,
  for example MOVING, OFF SITE, a GNSS issue, pair loss or a storage error.
  **PARTIAL** on older q revisions means HIGH1 can still learn while q lacks
  a usable reading. A missing LOW1 alone does not interrupt NOR14-HIGH1.
* **CAMPAIGN** uses the pinned coefficients through the final campaign
  second. **LIVE** means the current second has a LAP. **HOLD** means it has
  none. AUTO can learn separately in the background. Older **SCIENCE**
  observations keep the **NON-TRAINING** label.
* **FAULT** indicates a calibration failure in either mode. **NO FEED** means
  the live observation expired. **MODE UNKNOWN** means the observation did
  not specify a mode. A previous campaign never supplies the current mode.

Read NORM separately. APPLIED, INTERPOLATED, CLAMPED and FIXED all produce a
LAP. A training hold can coexist with APPLIED, and a coverage gap can show
FIXED while training is active. The mode describes NOR14 and timing.
Check restart readiness separately.

## Enable the uplink later

Publishing is **off unless configured**. The 0.1.0 Lightsail trial listens
on 127.0.0.1 only. A firewall change alone won't make that relay reachable.
No inbound Pi port is needed. Do not expose the Pi or start a second STATS.

Use Python 3.11+ with `websockets.asyncio.client` (tested with websockets 16.0
and 17.3). Provision only the relay's 64-hex-character publisher token, not
an SSH or TLS key. Use a private transfer, a directory outside the checkout
and a mode-0600 file readable by the STATS service account. Never put the
token itself in the command line, logs, web client or repository.

Set the following in the **existing STATS launch environment**, substituting
the absolute Pi path, and restart STATS:

```sh
ZPNET_STATS_TOKEN_FILE=/etc/zpnet-stats/publisher.token
```

For systemd use `Environment=ZPNET_STATS_TOKEN_FILE=/etc/zpnet-stats/publisher.token`
under `[Service]`. Alternatively add `--publish-token-file /etc/zpnet-stats/publisher.token`
to the existing command. Remove the setting and restart STATS to disable.
Replace the token file and restart STATS to force immediate reauthentication.

The worker opens one verified TLS connection to `wss://mulecorpus.org:8443/publish`,
with Bearer authentication and no browser Origin. It sends complete UTF-8 JSON
text frames, up to 32 KiB, targeting 1 Hz. It waits for a pong before the next
reading. Failure backs off from 1 to 30 seconds, rereads the token and samples
afresh on reconnect. No data is spooled while the hotspot is down.

## Viewer contract

A future web viewer connects to `wss://mulecorpus.org:8443/watch` without a
publisher credential. Replace the entire display on each message:

* Literal `NO CONNECTION` is relay state, not JSON. Clear readings on this
  message, transport loss or a silent stream. Reconnect after a disconnect.
* Version 1 JSON has ordered `sections` and a `status` string. Each section
  has a `title` (empty for the facts strip), optional `badge` and `tone`
  (green, amber, red, idle), and ordered `rows`. A row has text `label`,
  `value`, optional `unit`, and optional `emphasis` and `gap` layout hints.
  Render text, never HTML. Missing readings show `---`. An unavailable
  instrument is reported in `status` while the other readings continue.
