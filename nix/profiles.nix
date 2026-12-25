{
  pkgs,
  config,
  lib,
  inputs,
  ...
}:
let
  zenohRouter = routerConfig: {
    module = import ./profiles/zenoh-router.nix {
      inherit pkgs config routerConfig;
    };
  };
in
{
  profiles = {
    # Computes activated automatically by hostname
    hostname = {
      "medium-brain".extends = [ "primary" ];
      "autonomy-brain".extends = [ "payload" ];
    };

    # Zenoh router for each role
    primary = zenohRouter "router_primary.json5";
    payload = zenohRouter "router_payloads.json5";
    base-hub = zenohRouter "router_base_hub.json5";
    base-station = zenohRouter "router_base_laptops.json5";
    # Backup for when the hub is down
    base-station-direct = zenohRouter "router_base_laptops_direct.json5";

    dev.module = import ./profiles/dev.nix {
      inherit pkgs config lib;
    };

    prod = {
      extends = [ "webui" ]; # give production access to web-ui profile
      module = import ./profiles/prod.nix {
        inherit pkgs config lib;
      };
    };

    webui.module = import ./profiles/webui.nix {
      inherit pkgs config lib;
    };

    cicd = import ./profiles/cicd.nix {
      inherit pkgs config;
    };

    firmware.module = import ./profiles/firmware.nix {
      inherit pkgs config;
    };

    autonomy = {
      extends = [ "dev" ];
      module = import ./profiles/autonomy.nix {
        inherit pkgs config;
      };
    };

    simulation = {
      extends = [ "dev" ];
      module = {

      };
    };

    docs.module = import ./profiles/docs.nix {
      inherit pkgs inputs;
    };
  };
}
