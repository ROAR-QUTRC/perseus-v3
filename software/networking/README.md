# Zenoh networking

ROS 2 on Perseus runs on `rmw_zenoh_cpp`. Each site (the base station and the rover) has
one **gateway**, a standalone Zenoh router (`zenohd` >= 1.9). The two gateways are the
only Zenoh nodes that talk across the radio link.

```
          base station                                    rover

  base compute   base compute                  rover compute   rover compute
    (peer) <------> (peer)                       (client)        (client)
        \            /                                \            /
         \          /                                  \          /
       [ base_computer ] <==== 2.4 GHz  or  900 MHz ====> [ rover_compute ]
         gateway router                                  gateway router
```

- **Base station computes** run ROS in **peer** mode. They talk to each other directly
  (P2P) and reach the rover through the base gateway.
- **Rover computes** run ROS in **client** mode. The rover gateway brokers all of their
  traffic.
- The gateways dial each other on **both** radio subnets: 2.4 GHz is `192.168.2.0/24` and
  900 MHz is a placeholder, `192.168.3.0/24`. Only one radio is up at a time, and whichever
  is up carries the link. When it dies, Zenoh's retry loop reconnects over the other one.

This page describes the design. For the current test bench, results, open problems and
troubleshooting, see [TEST.md](TEST.md).

## Quick start

On a base station machine:

```sh
devenv --profile zenoh-base shell
```

On a rover machine:

```sh
devenv --profile zenoh-rover shell
```

On the site's gateway machine, entering the shell also starts the gateway router in the
background. Run ROS as normal in the shell:

```sh
ros2 run demo_nodes_cpp talker     # one site
ros2 run demo_nodes_cpp listener   # the other
```

The banner shows what is going on:

```
Zenoh rover: gateway raspberrypi, nodes in client mode
  router:  started on :7447 (pid 12345, stop with zenoh-router-stop)
  far gw:  cookie on ["tcp/192.168.2.119:7447","tcp/192.168.3.50:7447"]
  log:     .devenv/profiles/zenoh-rover/state/zenoh-router.log
  nodes:   ZENOH_CONFIG_OVERRIDE=mode="client";connect/endpoints=["tcp/127.0.0.1:7447"];...
```

## Commands

| Command             | What it does                                                       |
| ------------------- | ------------------------------------------------------------------ |
| `zenoh-router`      | Run this site's gateway router in the foreground. Ctrl-C stops it. |
| `zenoh-router-stop` | Stop the background router the shell started.                      |
| `zenoh-links`       | List the established Zenoh TCP links on this machine.              |

## The host file

Machines are listed in `zenoh_hosts.nix`, keyed by hostname:

| Field                | Who      | Meaning                                               |
| -------------------- | -------- | ----------------------------------------------------- |
| `site`               | all      | `"base"` or `"rover"`                                 |
| `role`               | all      | `"gateway"` (exactly one per site) or `"compute"`     |
| `local`              | gateways | Address this site's computes dial                     |
| `wifi24`, `radio900` | gateways | Address on each radio subnet (listed in `links`)      |
| `ip`                 | computes | Informational only. Nothing dials a compute directly. |

The shell refuses to start if a site has no gateway or more than one. Restart both
gateways after changing a gateway's addresses.

## Reference

### Files

| File                                  | Purpose                                                                           |
| ------------------------------------- | --------------------------------------------------------------------------------- |
| `zenoh_hosts.nix`                     | Site, role and addresses of every machine. Edit this one.                         |
| `zenoh_gateway_config.json5`          | Gateway router config for zenohd 1.9. Per-machine values are passed with `--cfg`. |
| `zenoh_session_config.json5`          | Base config for every ROS node. The profile overrides mode and endpoints.         |
| `../../nix/profiles/zenoh-common.nix` | The `zenoh-base` and `zenoh-rover` profiles.                                      |

### Environment variables

| Variable                | Effect                                                                                   |
| ----------------------- | ---------------------------------------------------------------------------------------- |
| `ZENOH_CONFIG_OVERRIDE` | Set by the shell for ROS nodes (mode and gateway endpoint). The router script unsets it. |
| `ZENOH_HOST`            | Act as another listed host. `netns.sh` uses it.                                          |
| `ZENOH_ROUTER_LOG`      | Router log level, default `zenoh=info`.                                                  |
| `RUST_LOG`              | Log level for ROS nodes, default `zenoh=warn`.                                           |

### Versions

- The pinned rmw_zenoh is 0.2.10, which bundles zenoh 1.8.0 and has no regions.
- nixpkgs' `zenoh` is 1.9.0, which does have regions, so the gateways use it.
- 1.8 nodes work with 1.9 gateways.
