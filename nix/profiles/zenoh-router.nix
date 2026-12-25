# Runs this machine's Zenoh router under `devenv up`.
# routerConfig is a file name in software/ros_ws/src/network
{
  pkgs,
  config,
  routerConfig,
  ...
}:
{
  processes.zenoh-router = {
    exec = ''
      # rmw_zenohd needs this to start, and only the dev and prod shells set it
      export AMENT_PREFIX_PATH="${pkgs.ros.rmw-zenoh-cpp}''${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
      export ZENOH_ROUTER_CONFIG_URI="${config.env.DEVENV_ROOT}/software/ros_ws/src/network/${routerConfig}"
      exec ${pkgs.ros.rmw-zenoh-cpp}/lib/rmw_zenoh_cpp/rmw_zenohd
    '';
    restart = {
      on = "always";
      max = 1000; # the default of 5 would eventually leave the machine without a router
    };
    ready.exec = "${pkgs.bash}/bin/bash -c '</dev/tcp/127.0.0.1/7447'";
  };
}
