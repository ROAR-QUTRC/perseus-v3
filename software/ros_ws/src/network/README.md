# _(Basic)_ RMW Zenoh Implementation

Unlike CycloneDDS, each device must explicitly start its own Zenoh router, which acts as a gateway into the ROS2 network. A series of configuration files have been created which enable a basic multi-laptop, multi-rover-compute setup over the 2.4/5GHz link (900MHz is unused by ROS2 in this implementation).

When configured in the primary configuration, devices connect as below:

```
Base Station Laptops -> Base Station Hub (192.168.2.10) <- Primary Compute (medium-brain, 192.168.2.12) <- Autonomy Brain (192.168.2.18) + other payloads using ROS2 (e.g. PL arm)
```

In the event that the Base Station Hub fails or is unavailable, a secondary direct-to-rover configuration can be used (rover IPs remain the same):

```
Base Station Laptops -> Primary Compute <- Autonomy Brain + payloads
```

Once a connection is established, routers will automatically communicate bidirectionally (i.e. routers shouldn't look for each other as this may establish two connections). The arrows above show the direction of connection. Routers have been set to attempt reconnections indefinitely.

The order that routers are started in does not matter, but it is a good habit to start the Base Station Hub's router and [time server](#time-server) first so that neither is forgotten. 


## Start

From the repo root (`cd ~/perseus-v3`):

| Device                | Command                                                   |
| --------------------- | --------------------------------------------------------- |
| Base hub              | `devenv --profile base-hub up -d zenoh-router`            |
| Primary compute       | `devenv up -d zenoh-router`                               |
| Autonomy brain        | `devenv up -d zenoh-router`                               |
| Base laptop           | `devenv --profile base-station up -d zenoh-router`        |
| Base laptop, hub down | `devenv --profile base-station-direct up -d zenoh-router` |

- `-d` runs the router in the background. Leave it off to run in the terminal.
- The brains pick their profile from their hostname (`medium-brain`, `autonomy-brain`). On any other hostname, add `--profile primary` or `--profile payload`.
- Run only one router per device at a time.
- Routers do not start again after a reboot.

> **Use the same `--profile` for every command.** If a router was started with `--profile base-hub`, then listing, viewing logs and stopping it also need `--profile base-hub`. Otherwise devenv will throw `No process manager is running`, even though the router is still going.

### Switching a laptop to the backup

Stop the normal router, then start the direct router:
```bash
devenv --profile base-station processes down
devenv --profile base-station-direct up -d zenoh-router
```

## Stop
_The commands below use a base station laptop as an example. Swap in your device's profile, or leave --profile out on the rover computes._

```bash
devenv --profile base-station processes stop zenoh-router
```

Or more dramatically (this stops everything started with that profile):

```bash
devenv --profile base-station processes down
```

If you have lost track of the profile, stop devenv's background manager, which takes the router with it. This affects **every** devenv project running in the background on the device:

```bash
pkill -f "devenv.*daemon-processes"
```

If `pgrep -af rmw_zenohd` still shows a router after a few seconds, it was left behind without a manager:

```bash
pkill -f rmw_zenohd
```

## Router Troubleshooting
_The commands below use a base station laptop as an example. Swap in your device's profile, or leave --profile out on the rover computes._


### Investigating a router

```bash
devenv --profile base-station processes list   # zenoh router should say "ready"
ss -tn | grep 7447                             # connections to other routers
```
> Here `ready` only means that the router is running, not that it has reached another one. The hub should show a connection from the primary compute and from each laptop.

- No connections? Check that the other device's firewall allows TCP port 7447 (`sudo ufw status`).
- Connected but topics are missing? Ensure `echo $ROS_DOMAIN_ID` and `echo $RMW_IMPLEMENTATION` match.

### Lost your router?

```bash
devenv --profile base-station processes list
devenv --profile base-station processes logs zenoh-router
devenv --profile base-station processes restart zenoh-router
```

If you're unsure which profile it was started with, or if it is running at all:

```bash
pgrep -af rmw_zenohd   # is a router running?
ss -ltnp | grep 7447   # what is using the port?
```
Worst case... reboot :\(

## Time server
_(Hub only - WIP)_

Clocks need to match across devices, otherwise ROS2 may ignore data or commands for being too old. The hub runs [rs-local-time-server](https://github.com/dbreth/rs-local-time-server) (Thank you Dan) and the other devices should set their clock from it.

On the hub, check that `date` is correct, then leave this running in its own terminal:

```bash
TS=$(nix build github:dbreth/rs-local-time-server --no-link --print-out-paths)
sudo "$TS/bin/time-server"
```

On each rover compute, before launching any nodes (`get-date.sh` is in the time server repo):

```bash
./get-date.sh 192.168.2.10
```

## Files

| File                               | Used by                   | Connects to                      |
| ---------------------------------- | ------------------------- | -------------------------------- |
| `router_base_hub.json5`            | Base Station Hub          | Nothing, waits for the others    |
| `router_primary.json5`             | Primary compute           | Base hub                         |
| `router_payloads.json5`            | Autonomy brain + payloads | Primary compute                  |
| `router_base_laptops.json5`        | Base laptops              | Base hub                         |
| `router_base_laptops_direct.json5` | Base laptops, hub down    | Primary compute                  |
| `ip_register.yaml`                 | Currently unused          | -                                |

## Adding a payload

1. Give the device a fixed IP in UniFi OS and add it to `ip_register.yaml`.
2. Add its hostname to `hostname` in `nix/profiles.nix` (the same way as `autonomy-brain`).
3. Run `devenv up -d zenoh-router` on it.

## Changing an IP

IPs are hard-coded in the `connect` section of each config. If the primary compute changes (e.g. swapping to big-brain on `192.168.2.11`), `router_payloads.json5` and `router_base_laptops_direct.json5` need to be updated, along with its hostname in `nix/profiles.nix`. 

If the hub changes, update `router_primary.json5` and `router_base_laptops.json5`.

