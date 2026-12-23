# Every machine on the Zenoh network, keyed by its hostname (what `hostname` prints).
#
# Topology (see software/networking/README.md):
#   - Each site ("base", "rover") has exactly one gateway: a standalone zenohd router.
#   - The two gateways are the only nodes that talk across the radio link. They dial each
#     other on every radio subnet in `links`. Only one radio is up at a time.
#   - Base station computes run ROS in peer mode: P2P with each other, plus a link to the
#     base gateway.
#   - Rover computes run ROS in client mode: the rover gateway brokers all their traffic.
#   - A ROS node on the gateway machine itself connects to localhost.
#
# Fields:
#   site   - "base" or "rover". Later this becomes the Zenoh region_name.
#   role   - "gateway" or "compute". One gateway per site.
#   local  - gateways only: the address that this site's computes dial.
#   <link> - gateways only: the address on each radio subnet named in `links`.
#   ip     - computes, optional: informational; nothing dials a compute directly.
{
  # Radio subnets between the gateways, in the order the routers list them.
  #   wifi24   - 2.4 GHz, 192.168.2.0/24
  #   radio900 - 900 MHz, placeholder 192.168.3.0/24 until the real subnet is fixed
  links = [
    "wifi24"
    "radio900"
  ];

  # Port every gateway listens on.
  port = 7447;

  hosts = {
    # --- Test bench (Dan's Pi stands in for the rover, Dan's laptop for the base) ---
    raspberrypi = {
      site = "rover";
      role = "gateway";
      # bridge of the simulated rover computes (software/networking/sim/netns.sh)
      local = "10.77.0.1";
      # real DHCP address on wlan0 (2.4 GHz network); update if the lease changes
      wifi24 = "192.168.2.68";
      radio900 = "192.168.3.118";
    };
    cookie = {
      site = "base";
      role = "gateway";
      # real DHCP address on wlp3s0 (2.4 GHz network); update if the lease changes
      local = "192.168.2.119";
      wifi24 = "192.168.2.119";
      radio900 = "192.168.3.50";
    };

    # Simulated rover computes, network namespaces on the Pi (sim/netns.sh).
    rover-c1 = {
      site = "rover";
      role = "compute";
      ip = "10.77.0.11";
    };
    rover-c2 = {
      site = "rover";
      role = "compute";
      ip = "10.77.0.12";
    };

    # --- Rover ---
    # big-brain becomes the rover gateway on the real rover. While the bench uses
    # raspberrypi as the rover gateway it stays a compute.
    "big-brain" = {
      site = "rover";
      role = "compute";
      ip = "192.168.2.11";
    };
    "medium-brain" = {
      site = "rover";
      role = "compute";
      ip = "192.168.2.12";
    };
    "small-brain" = {
      site = "rover";
      role = "compute";
      ip = "192.168.2.15";
    };

    # --- Base station ---
    # Kelvin's laptop, on wifi (wlp18s0). When docked it is enp12s0 on 192.168.2.21 instead.
    BoMachine = {
      site = "base";
      role = "compute";
      ip = "192.168.2.13";
    };
  };
}
