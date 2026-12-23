#!/usr/bin/env bash
# Simulate the two radio links between the Zenoh gateways on a bench (no real radios).
#
# Usually run through the `zenoh-radio` devenv script, which fills in this machine's and the
# far gateway's addresses from software/networking/zenoh_hosts.nix.
#
#   radio-sim.sh <iface> <my900/24> <far24> <far900> up      add the 900 MHz alias address
#   radio-sim.sh <iface> <my900/24> <far24> <far900> down    remove alias and all blocks
#   radio-sim.sh ... use 24 | use 900 | both | cut           pick which "radio" works
#   radio-sim.sh ... status
#
# The 2.4 GHz link uses each machine's real address on that network; the 900 MHz link is an
# extra alias address on the same NIC. A "dead radio" is an iptables DROP of traffic to and
# from the far gateway's address on that link, so only the gateway-to-gateway link is hit,
# never the rest of the network. Nothing persists across a reboot. Needs sudo.
set -euo pipefail

if [ $# -lt 5 ]; then
  sed -n '2,15p' "$0"
  exit 2
fi

iface=$1 my900=$2 far24=$3 far900=$4 cmd=$5
shift 5
chain=ZRADIO

ensure_chain() {
  sudo iptables -N "$chain" 2>/dev/null || true
  for hook in INPUT OUTPUT; do
    sudo iptables -C "$hook" -j "$chain" 2>/dev/null || sudo iptables -I "$hook" -j "$chain"
  done
}

block() { # block <ip>
  sudo iptables -A "$chain" -s "$1" -j DROP
  sudo iptables -A "$chain" -d "$1" -j DROP
}

case "$cmd" in
  up)
    sudo ip addr replace "$my900" dev "$iface"
    ensure_chain
    echo "radio-sim: 900 MHz alias $my900 on $iface, both links up"
    ;;
  down)
    sudo ip addr del "$my900" dev "$iface" 2>/dev/null || true
    for hook in INPUT OUTPUT; do
      sudo iptables -D "$hook" -j "$chain" 2>/dev/null || true
    done
    sudo iptables -F "$chain" 2>/dev/null || true
    sudo iptables -X "$chain" 2>/dev/null || true
    echo "radio-sim: removed alias and blocks"
    ;;
  use | both | cut)
    ensure_chain
    sudo iptables -F "$chain"
    case "$cmd ${1:-}" in
      "use 24") block "$far900" ;;
      "use 900") block "$far24" ;;
      "both ") ;;
      "cut ")
        block "$far24"
        block "$far900"
        ;;
      *)
        echo "usage: ... use 24|use 900|both|cut" >&2
        exit 2
        ;;
    esac
    echo "radio-sim: $cmd ${1:-}"
    ;;
  status)
    ip -br addr show dev "$iface"
    sudo iptables -S "$chain" 2>/dev/null || echo "no $chain chain (run up)"
    ;;
  *)
    echo "unknown command: $cmd" >&2
    exit 2
    ;;
esac
