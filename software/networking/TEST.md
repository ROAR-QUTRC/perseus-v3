# Zenoh test bench

What we are currently testing, what works so far, and how to troubleshoot it. The
architecture is in [README.md](README.md).

Dan's Raspberry Pi (`raspberrypi`) stands in for the rover gateway and Dan's laptop
(`cookie`) for the base gateway. On the real rover, `big-brain` becomes the gateway.

## Status

Last tested 2026-12-24. The Pi cannot run ROS yet, so in the cross-gateway tests the "rover"
nodes ran on the laptop as clients of the Pi's gateway.

| Stage                  | Status      | Result                                                                                                   |
| ---------------------- | ----------- | -------------------------------------------------------------------------------------------------------- |
| 1. Versions            | Pass        | 21/21 messages in each mode mix (peer-peer, peer-client, client-client). Services work.                  |
| 2. Two gateways        | Pass        | 21/21 messages in both directions. Services work in both directions.                                     |
| 3. Session modes       | Partial     | Laptop peers link directly. Nodes on the Pi not tested.                                                  |
| 4. Regions             | Pass        | Same results as stages 1 and 2.                                                                          |
| 5. Dual radio          | Partial     | A 15 s cut of 2.4 GHz gave an 18 s gap, then recovery without a restart. Failover to 900 MHz not tested. |
| 6. More rover computes | Not started | Needs ROS on the Pi.                                                                                     |

## Open problems

- **The ROS shell does not build on the Pi.** Compiling `zenoh-c` (in
  `zenoh-cpp-vendor` 0.2.10) needs about 7 GB of RAM and gets OOM-killed. There is no aarch64
  build in the binary caches. Plan: temporary zram swap and `devenv --max-jobs 1`.
- **The Pi's clock is wrong.** It was 148.6 s behind the laptop. Its NTP server
  (`192.168.0.1`) does not reply. The Pi's gateway replaces message timestamps because of
  this, and TF will break between machines.
- **Both routers log `Unknown interest` errors.** Cause unknown. No messages were lost in the
  uncut tests.
- **Bench addresses are DHCP leases.** If one changes, update `zenoh_hosts.nix`.
- **The 900 MHz subnet is a placeholder.** `192.168.3.0/24` until the real one is fixed.
- **Old config to remove.** Nothing uses `zenoh_router_config.json5` or the
  `ZENOH_ROUTER_CONFIG_URI` export in `nix/networking.nix`.

## Stages

Build the bench up one stage at a time and test each stage before moving on.

1. **Versions.** The ROS nodes use zenoh 1.8 (bundled in rmw_zenoh 0.2.10) and the
   gateways use zenoh 1.9 (`pkgs.zenoh`). On one machine, start the router and run a
   talker and a listener against it.
2. **Two gateways.** Open `zenoh-rover` on the Pi and `zenoh-base` on the laptop. Run a
   talker on one and a listener on the other, then swap them. Also try a service:
   `ros2 run demo_nodes_cpp add_two_ints_server` and `add_two_ints_client`.
3. **Session modes.** Run a talker and a listener on the laptop and check that they link to
   each other directly: `ss -Htnp state established | grep -E 'talker|listener'`.
   (`zenoh-links` only shows port 7447, so it misses links between peers.) On the Pi each
   node has exactly one link, to the router.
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

### Bench tools

| Tool                               | What it does                                                                                  |
| ---------------------------------- | --------------------------------------------------------------------------------------------- |
| `zenoh-radio` (`sim/radio-sim.sh`) | Simulate the radios on a gateway: `up`, `use 24`, `use 900`, `both`, `cut`, `status`, `down`. |
| `sim/netns.sh`                     | Simulate extra rover computes on the Pi.                                                      |
| `ZENOH_REGIONS=1`                  | Start the router with `region_name` set to the site and `gateway: { south: "auto" }`.         |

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

**`Error treating timestamp ... exceeding delta 500ms` in the router log.** The clocks of the
two machines differ. Check `timedatectl` on both.
