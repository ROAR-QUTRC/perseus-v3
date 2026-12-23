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
  far gw:  cookie on ["tcp/192.168.2.50:7447","tcp/192.168.3.50:7447"]
  log:     .devenv/profiles/zenoh-rover/state/zenoh-router.log
  nodes:   ZENOH_CONFIG_OVERRIDE=mode="client";connect/endpoints=["tcp/127.0.0.1:7447"];...
```

## Commands

| Command             | What it does                                                                     |
| ------------------- | -------------------------------------------------------------------------------- |
| `zenoh-router`      | Run this site's gateway router in the foreground. Ctrl-C stops it.               |
| `zenoh-router-stop` | Stop the background router the shell started.                                    |
| `zenoh-links`       | List the established Zenoh TCP links on this machine.                            |
| `zenoh-radio`       | Bench only: simulate the radios (`up`, `use 24`, `use 900`, `both`, `cut`, `down`). |

## The host file

Machines are listed in `zenoh_hosts.nix`, keyed by hostname:

| Field              | Who      | Meaning                                                    |
| ------------------ | -------- | ---------------------------------------------------------- |
| `site`             | all      | `"base"` or `"rover"`                                      |
| `role`             | all      | `"gateway"` (exactly one per site) or `"compute"`          |
| `local`            | gateways | Address this site's computes dial                          |
| `wifi24`, `radio900` | gateways | Address on each radio subnet (listed in `links`)         |
| `ip`               | computes | Informational only. Nothing dials a compute directly.      |

The shell refuses to start if a site has no gateway or more than one. Restart both
gateways after changing a gateway's addresses.

## Test bench: Pi + laptop

Today's bench uses Dan's Raspberry Pi (`raspberrypi`) as the rover gateway and Dan's
laptop (`cookie`) as the base gateway. Build it up one stage at a time and test each stage
before moving on.

1. **Versions.** The ROS nodes use zenoh 1.8 (bundled in rmw_zenoh 0.2.10) and the
   gateways use zenoh 1.9 (`pkgs.zenoh`). On one machine, start the router and run a
   talker and a listener against it.
2. **Two gateways.** Open `zenoh-rover` on the Pi and `zenoh-base` on the laptop. Run a
   talker on one and a listener on the other, then swap them. Also try a service:
   `ros2 run demo_nodes_cpp add_two_ints_server` and `add_two_ints_client`.
3. **Session modes.** Run two nodes on the laptop and check with `zenoh-links` that they
   link to each other directly. On the Pi each node has exactly one link, to the router.
4. **Regions.** Restart both routers with regions on:
   `zenoh-router-stop; ZENOH_REGIONS=1 zenoh-router`. Each gateway joins region `base` or
   `rover`, with the default south side (peers and clients sit south of routers). Repeat
   stages 2 and 3.
5. **Dual radio.**
   - Run `zenoh-radio up` on both gateways. This adds the 900 MHz alias address.
   - Run `ros2 topic hz /chatter` across the link.
   - Then run `zenoh-radio use 900` on one gateway, which drops the 2.4 GHz link to the
     far gateway.
   - Time the gap until messages flow again. Then `zenoh-radio use 24`, then
     `zenoh-radio both`.
   - Undo everything with `zenoh-radio down`.
   - The lease and retry settings that decide failover time are in
     `zenoh_gateway_config.json5`.
6. **More rover computes.** On the Pi:

   ```sh
   bash software/networking/sim/netns.sh up 2         # rover-c1, rover-c2 on 10.77.0.0/24
   bash software/networking/sim/netns.sh shell rover-c1
   ros2 run demo_nodes_cpp talker                      # reaches the laptop through the Pi
   bash software/networking/sim/netns.sh down
   ```

`zenoh-radio` only blocks traffic between the two gateways. The rest of the network is
untouched. Nothing the bench sets up survives a reboot.

## Troubleshooting

**A rover node waits forever at startup.** It is a client waiting for the rover gateway.
Check that the router is running on the gateway machine: `ss -Hltnp 'sport = :7447'`.

**Nothing crosses between sites.** Run `zenoh-links` on a gateway. It should show a link to
the other gateway's address. If it doesn't, ping that address, run `zenoh-radio status`,
and read the router log.

**`router: already listening` but nothing works.** Something else holds port 7447, often a
stray `rmw_zenohd` or `zenohd`. Find it with `ss -Hltnp 'sport = :7447'` and stop it.

**More log output.** Set `ZENOH_ROUTER_LOG=zenoh=debug zenoh-router` for the router, or
`RUST_LOG=zenoh=debug ros2 run ...` for a node.

## Reference

### Files

| File                              | Purpose                                                                                 |
| --------------------------------- | --------------------------------------------------------------------------------------- |
| `zenoh_hosts.nix`                 | Site, role and addresses of every machine. Edit this one.                               |
| `zenoh_gateway_config.json5`      | Gateway router config for zenohd 1.9. Per-machine values are passed with `--cfg`.       |
| `zenoh_session_config.json5`      | Base config for every ROS node. The profile overrides mode and endpoints.               |
| `zenoh_router_config.json5`       | Old per-compute router config (zenoh 1.8). Not used any more; to be removed.            |
| `sim/radio-sim.sh`, `sim/netns.sh` | Bench simulation of the radios and of extra rover computes.                            |
| `../../nix/profiles/zenoh-common.nix` | The `zenoh-base` and `zenoh-rover` profiles.                                        |

### Environment variables

| Variable                | Effect                                                                                             |
| ----------------------- | -------------------------------------------------------------------------------------------------- |
| `ZENOH_CONFIG_OVERRIDE` | Set by the shell for ROS nodes (mode and gateway endpoint). The router script unsets it.            |
| `ZENOH_HOST`            | Act as another listed host. `netns.sh` uses it.                                                    |
| `ZENOH_REGIONS=1`       | Start the router with `region_name` set to the site and `gateway: { south: "auto" }`.              |
| `ZENOH_ROUTER_LOG`      | Router log level, default `zenoh=info`.                                                            |
| `RUST_LOG`              | Log level for ROS nodes, default `zenoh=warn`.                                                     |

### Versions

- The pinned rmw_zenoh is 0.2.10, which bundles zenoh 1.8.0 and has no regions.
- nixpkgs' `zenoh` is 1.9.0, which does have regions, so the gateways use it.
- If 1.8 nodes and 1.9 gateways turn out not to work together, override rmw_zenoh to
  0.2.12 (zenoh 1.10.x) in `nix/extra-packages`, and run its `rmw_zenohd` as the gateway.
