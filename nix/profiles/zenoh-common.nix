# Shared body of the zenoh-base and zenoh-rover profiles. `site` picks which one.
#
# Topology (software/networking/zenoh_hosts.nix, README.md):
#   - One gateway per site, a standalone zenohd >= 1.9 (pkgs.zenoh) with
#     zenoh_gateway_config.json5. The two gateways dial each other on every radio subnet;
#     nothing else crosses the radio link.
#   - Base station ROS nodes run in peer mode (P2P), rover ROS nodes in client mode
#     (brokered by the rover gateway). Both dial their own site's gateway.
#
# ROS nodes get their mode and gateway from ZENOH_CONFIG_OVERRIDE (read by rmw_zenoh), on top
# of zenoh_session_config.json5. The router never reads that variable: zenohd takes its
# per-machine settings as --cfg arguments.
#
# Entering the profile on the site's gateway machine starts the router in the background if
# nothing already listens on the gateway port. `devenv shell` never starts `processes`
# entries (only `devenv up` does), hence the explicit start in enterShell.
{
  pkgs,
  config,
  lib,
  site,
  ...
}:
let
  file = import ../../software/networking/zenoh_hosts.nix;
  inherit (file) links port hosts;

  sites = [
    "base"
    "rover"
  ];

  checkHost =
    name: host:
    if !(lib.elem (host.site or null) sites) then
      throw "zenoh_hosts.nix: ${name} needs `site` set to one of ${toString sites}"
    else if
      !(lib.elem (host.role or null) [
        "gateway"
        "compute"
      ])
    then
      throw "zenoh_hosts.nix: ${name} needs `role` set to \"gateway\" or \"compute\""
    else if host.role == "gateway" && !(lib.all (k: host ? ${k}) ([ "local" ] ++ links)) then
      throw "zenoh_hosts.nix: gateway ${name} needs `local` and an address for each link (${toString links})"
    else
      host;

  checkedHosts = lib.mapAttrs checkHost hosts;

  gatewayOf =
    s:
    let
      names = lib.attrNames (lib.filterAttrs (_: h: h.site == s && h.role == "gateway") checkedHosts);
    in
    if lib.length names != 1 then
      throw "zenoh_hosts.nix: site ${s} needs exactly one gateway, found: ${
        if names == [ ] then "none" else lib.concatStringsSep ", " names
      }"
    else
      {
        name = lib.head names;
        host = checkedHosts.${lib.head names};
      };

  me = gatewayOf site;
  far = gatewayOf (if site == "base" then "rover" else "base");

  endpoint = ip: "tcp/${ip}:${toString port}";

  # The far gateway on every radio subnet. zenohd keeps retrying all of them, so whichever
  # radio is up carries the link.
  routerPeers = builtins.toJSON (map (link: endpoint far.host.${link}) links);

  # Per-mode overrides for ROS nodes. `@ENDPOINT@` is replaced at shell entry: localhost on
  # the gateway itself, the gateway's `local` address everywhere else.
  nodeOverride =
    if site == "base" then
      # P2P: listen on every interface so other base peers can dial in directly.
      ''mode="peer";connect/endpoints=["@ENDPOINT@"];listen/endpoints=["tcp/[::]:0"]''
    else
      # Brokered: one link to the rover gateway, and wait for it instead of exiting.
      ''mode="client";connect/endpoints=["@ENDPOINT@"];connect/timeout_ms=-1;connect/exit_on_failure=false'';

  state = config.env.DEVENV_STATE;
  logFile = "${state}/zenoh-router.log";
  pidFile = "${state}/zenoh-router.pid";
  gatewayConfig = ../../software/networking/zenoh_gateway_config.json5;
in
{
  packages = [
    pkgs.zenoh
    pkgs.iproute2
    pkgs.util-linux
  ];

  scripts.zenoh-router = {
    description = "Run this site's Zenoh gateway router (zenohd) in the foreground";
    exec = ''
      # ROS node settings must never reach the router.
      unset ZENOH_CONFIG_OVERRIDE
      export RUST_LOG=''${ZENOH_ROUTER_LOG:-zenoh=info}

      args=(
        -c ${gatewayConfig}
        --cfg 'connect/endpoints:${routerPeers}'
      )
      # Stage 4: ZENOH_REGIONS=1 puts each gateway in its own region with the default
      # south side (peers and clients south of routers).
      if [ "''${ZENOH_REGIONS:-0}" = 1 ]; then
        args+=(--cfg 'region_name:"${site}"' --cfg 'gateway:{south:"auto"}')
      fi

      echo "zenoh-router: ${site} gateway (${me.name}), dialling ${routerPeers}, regions=''${ZENOH_REGIONS:-0}"
      exec zenohd "''${args[@]}" "$@"
    '';
  };

  scripts.zenoh-router-stop = {
    description = "Stop the background Zenoh gateway router started by this profile";
    exec = ''
      if [ -f ${pidFile} ] && pid=$(cat ${pidFile}) && kill -0 "$pid" 2>/dev/null; then
        kill "$pid" && rm -f ${pidFile} && echo "zenoh-router: stopped (pid $pid)"
      else
        rm -f ${pidFile}
        echo "zenoh-router: no background router from this profile is running"
      fi
    '';
  };

  scripts.zenoh-radio = {
    description = "Bench only: simulate the radio links (up|down|use 24|use 900|both|cut|status)";
    exec = ''
      # The NIC that holds this gateway's real 2.4 GHz address carries the 900 MHz alias too.
      iface=$(ip -br -4 addr | awk -v ip=${me.host.wifi24} '{ for (i = 3; i <= NF; i++) if ($i ~ "^" ip "/") print $1 }')
      if [ -z "$iface" ]; then
        echo "zenoh-radio: no interface holds ${me.host.wifi24} (${me.name}'s wifi24 address)" >&2
        exit 1
      fi
      exec bash ${../../software/networking/sim/radio-sim.sh} "$iface" \
        ${me.host.radio900}/24 ${far.host.wifi24} ${far.host.radio900} "$@"
    '';
  };

  scripts.zenoh-links = {
    description = "Show established Zenoh TCP links on this machine";
    exec = ''
      ss -Htnp state established '( sport = :${toString port} or dport = :${toString port} )'
    '';
  };

  enterShell = ''
    zenoh_host=''${ZENOH_HOST:-$(hostname)}
    echo -e "\e[38;5;208mZenoh ${site}: gateway ${me.name}, nodes in ${
      if site == "base" then "peer" else "client"
    } mode\e[0m"

    case "$zenoh_host" in
    ${lib.concatStrings (
      lib.mapAttrsToList (n: h: ''
        ${lib.escapeShellArg n}) zenoh_listed_site=${h.site} ;;
      '') checkedHosts
    )}
      *) zenoh_listed_site="" ;;
    esac
    if [ -z "$zenoh_listed_site" ]; then
      echo -e "\e[33m  WARNING: $zenoh_host is not in software/networking/zenoh_hosts.nix.\e[0m"
    elif [ "$zenoh_listed_site" != ${site} ]; then
      echo -e "\e[33m  WARNING: $zenoh_host is listed in site $zenoh_listed_site, not ${site}.\e[0m"
    fi

    if [ "$zenoh_host" = ${lib.escapeShellArg me.name} ]; then
      zenoh_endpoint="tcp/127.0.0.1:${toString port}"
      if ss -Hltn "sport = :${toString port}" | grep -q .; then
        echo    "  router:  already listening on :${toString port}"
      else
        mkdir -p ${lib.escapeShellArg state}
        setsid zenoh-router >${logFile} 2>&1 </dev/null &
        echo $! >${pidFile}
        disown
        echo    "  router:  started on :${toString port} (pid $(cat ${pidFile}), stop with zenoh-router-stop)"
      fi
      echo      "  far gw:  ${far.name} on "${lib.escapeShellArg routerPeers}
      echo      "  log:     ${logFile}"
    else
      zenoh_endpoint=${lib.escapeShellArg (endpoint me.host.local)}
    fi

    zenoh_override=${lib.escapeShellArg nodeOverride}
    export ZENOH_CONFIG_OVERRIDE="''${zenoh_override//@ENDPOINT@/$zenoh_endpoint}"
    echo    "  nodes:   ZENOH_CONFIG_OVERRIDE=$ZENOH_CONFIG_OVERRIDE"

    unset zenoh_host zenoh_listed_site zenoh_endpoint zenoh_override
  '';
}
