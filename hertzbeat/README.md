# Source Engine metrics for Apache HertzBeat

The engine has a small built-in HTTP endpoint (`engine/sv_metrics.cpp`). It serves
`GET /metrics` in Prometheus text format (`text/plain; version=0.0.4`). It works on
dedicated servers (srcds) and on listen servers. It is **off by default**.

`app-source_engine.yml` is a HertzBeat monitor template that reads that endpoint.

## Turning it on

Put these in `server.cfg`, or pass them on the command line with a leading `+`:

| ConVar | Default | Meaning |
|---|---|---|
| `sv_metrics_enable` | `0` | `1` starts the endpoint. `0` closes the socket. |
| `sv_metrics_port` | `27020` | TCP port. The socket re-binds when you change it. |
| `sv_metrics_ip` | `127.0.0.1` | IPv4 address to bind. Leave it empty to use the `ip` convar; if `ip` is `localhost`, the endpoint binds all interfaces (`0.0.0.0`). |
| `sv_metrics_allow` | `127.0.0.1` | Comma-separated IPv4 addresses or CIDRs that may scrape, for example `127.0.0.1,10.0.0.0/8`. `*` allows everyone. Empty means loopback only. |
| `sv_metrics_token` | *(empty)* | If set, a request must send `Authorization: Bearer <token>`. |

Example: HertzBeat on another host in the LAN:

```
sv_metrics_enable 1
sv_metrics_ip 0.0.0.0
sv_metrics_allow "127.0.0.1,192.168.1.0/24"
sv_metrics_token "change-me-long-random-string"
```

If the port cannot be bound, the server logs one warning, keeps running, and
tries again every 5 seconds.

## Metrics

| Metric | Type | Notes |
|---|---|---|
| `srcds_up` | gauge | Always 1 while the process answers. |
| `srcds_server_active` | gauge | 1 when a map is loaded. |
| `srcds_fps` | gauge | `1 / host_frametime` |
| `srcds_frametime_seconds` | gauge | Duration of the last host frame. |
| `srcds_cpu_usage` | gauge | A fraction from 0 to 1, the same value `stats` shows. |
| `srcds_players` / `srcds_bots` / `srcds_max_players` | gauge | `srcds_players` excludes SourceTV and includes bots. |
| `srcds_connections` | gauge | Connections since the current map started. |
| `srcds_edicts_used` | gauge | |
| `srcds_net_in_bytes_per_second` / `srcds_net_out_bytes_per_second` | gauge | |
| `srcds_memory_bytes` | gauge | The resident set on Linux and the working set on Windows. |
| `srcds_uptime_seconds` | counter | |
| `srcds_map_changes_total` | counter | Map spawn count. |
| `srcds_info{map,hostname,version}` | gauge | Always 1. The labels carry the information. |

When no map is loaded, `srcds_up` is still 1, the player and edict counts are 0,
and `map=""`.

## Security notes

- The endpoint is plain HTTP with no TLS. If you set a token, it crosses the
  network in clear text, so keep scraping on a trusted network or a VPN, or put a
  TLS reverse proxy in front.
- The defaults allow only loopback: the endpoint binds `127.0.0.1` and accepts
  only `127.0.0.1`. To open it, change `sv_metrics_ip` and `sv_metrics_allow`
  together, and keep `sv_metrics_allow` as narrow as you can.
- The endpoint is read-only. It answers only `GET /metrics` and runs no commands.
  Other paths get 404, other methods 405, addresses not on the list 403, and a
  wrong or missing token 401.
- Abuse limits: at most 8 connections at once, a 4 KB request header, a 2-second
  total lifetime per connection, and non-blocking I/O, so a slow client cannot
  stall the server frame. The response body is cached for 250 ms.
- Firewall the port anyway. The allow-list is checked after the TCP connection is
  accepted.

## Importing the template into HertzBeat

Pick one of these:

1. **In the web UI:** open *Monitor Templates* (Settings → Monitor Templates in
   newer versions), click *New* (or *Import*), paste the contents of
   `app-source_engine.yml`, and save. The type *Source Engine Server* then shows up
   in the *Service* category.
2. **As a file:** copy `app-source_engine.yml` into HertzBeat's `define/`
   directory and restart HertzBeat. That directory is
   `hertzbeat-manager/src/main/resources/define/` in a source build, or the
   mounted `define` folder in a Docker or package install.

Then create a monitor: *New Monitor* → *Source Engine Server*. Fill in the host,
the port (default 27020), and the token if you set one. The token goes out as
`Authorization: Bearer <token>`.

## Testing with curl

```sh
curl -s http://127.0.0.1:27020/metrics
curl -s -H "Authorization: Bearer change-me-long-random-string" http://127.0.0.1:27020/metrics
curl -si http://127.0.0.1:27020/            # -> 404
```

Expected output, shortened:

```
# HELP srcds_up 1 if the server process is responding.
# TYPE srcds_up gauge
srcds_up 1
...
srcds_info{map="de_dust2",hostname="My Server",version="1.0.0.0"} 1
```
