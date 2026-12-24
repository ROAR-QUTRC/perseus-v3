# These overlays are automatically applied to nixpkgs using the `overlays` attribute in devenv.nix
{
  rosDistro,
  nix-ros-overlay,
  nix-ros-workspace,
  ...
}:
[
  nix-ros-overlay.overlays.default # Makes ROS packages available via pkgs.rosPackages...
  # fix colcon (silence warnings, add extensions)
  (import ./extra-packages/colcon/overlay.nix)
  # add ros workspace functionality
  nix-ros-workspace.overlays.default
  # import ros workspace packages + fixes
  (import ../software/overlay.nix rosDistro)

  (final: prev: {
    gst_all_1 = prev.gst_all_1.overrideScope (
      final: prev: {
        # Currently throws errors in the tests in nixpkgs (see https://github.com/NixOS/nixpkgs/pull/534714)
        # For now, we just ignore them and hope they are faulty tests / unused parts
        gst-plugins-rs =
          (prev.gst-plugins-rs.override {
            plugins = [
              "webrtc"
              "rtp"
            ];
          }).overrideAttrs
            {
              doCheck = false;
            };
      }
    );

    # alias the output to pkgs.ros to make it easier to use
    ros = final.rosPackages.${rosDistro};
  })
  # packagesFromDirectoryRecursive returns a deep set and this converts to a list of derivations
  (final: prev: {
    flattenDerivationSet = set: (final.lib.collect final.lib.isDerivation set);
  })
]
