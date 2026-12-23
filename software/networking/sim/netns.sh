#!/usr/bin/env bash
# Simulated rover computes as network namespaces on the rover gateway machine (the Pi).
#
#   netns.sh up [N]          create rover-c1..rover-cN on bridge zbr0 (10.77.0.0/24)
#   netns.sh down            remove every rover-c* namespace and the bridge
#   netns.sh shell <ns>      zenoh-rover devenv shell inside <ns>, as the calling user
#   netns.sh exec <ns> cmd   run a command inside <ns> as the calling user
#
# The gateway machine is 10.77.0.1 on zbr0 (the `local` address of the rover gateway in
# zenoh_hosts.nix); rover-cK is 10.77.0.(10+K). Namespaces share the host filesystem and
# Nix store, so devenv works inside them unchanged. Nothing persists across a reboot.
# Needs sudo.
set -euo pipefail

bridge=zbr0
gw=10.77.0.1
repo=$(cd "$(dirname "$0")/../../.." && pwd)
user=${SUDO_USER:-$(id -un)}

as_user() { # as_user <ns> <cmd...>
  local ns=$1
  shift
  sudo ip netns exec "$ns" sudo -u "$user" --preserve-env=PATH,HOME,TERM \
    env ZENOH_HOST="$ns" "$@"
}

case "${1:-}" in
  up)
    n=${2:-2}
    if ! ip link show "$bridge" &>/dev/null; then
      sudo ip link add "$bridge" type bridge
      sudo ip addr add "$gw/24" dev "$bridge"
      sudo ip link set "$bridge" up
    fi
    for k in $(seq 1 "$n"); do
      ns=rover-c$k
      if ip netns list | grep -qw "$ns"; then continue; fi
      sudo ip netns add "$ns"
      sudo ip link add "veth-c$k" type veth peer name eth0 netns "$ns"
      sudo ip link set "veth-c$k" master "$bridge" up
      sudo ip -n "$ns" addr add "10.77.0.$((10 + k))/24" dev eth0
      sudo ip -n "$ns" link set eth0 up
      sudo ip -n "$ns" link set lo up
      sudo ip -n "$ns" route add default via "$gw"
      echo "netns: $ns on 10.77.0.$((10 + k))"
    done
    ;;
  down)
    for ns in $(ip netns list | awk '/^rover-c/ {print $1}'); do
      sudo ip netns del "$ns" && echo "netns: removed $ns"
    done
    if ip link show "$bridge" &>/dev/null; then sudo ip link del "$bridge"; fi
    ;;
  shell)
    as_user "${2:?namespace}" bash -c "cd '$repo' && exec devenv --profile zenoh-rover shell"
    ;;
  exec)
    ns=${2:?namespace}
    shift 2
    as_user "$ns" "$@"
    ;;
  *)
    sed -n '2,13p' "$0"
    exit 2
    ;;
esac
