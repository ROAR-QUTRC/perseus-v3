"""
ROAR-ACT-36: Perseus CLI

A Python command called perseus (also per and p) that wraps ros2 run and ros2 launch and handles sourcing.
Subcommands:
clean
build <ros2|webui>
setup <member|machine|simulation>
run
launch
It has to run both as a binary and as a standalone Python script, with full tab completion.
Extra settings go after --.
"""

import argparse
import subprocess
from pathlib import Path


def clean():
    filePath = Path(__file__).resolve().parent.parent / "clean.bash"
    print(filePath)
    subprocess.run(
        [filePath],  # executable and command ?
        check=True,  # Raises a subprocess.CalledProcessError exception if the command exits with a non-zero status code.
    )


def build(target):
    #should this assume that you're already in the dev shell or should the cli enter it for you ? 
    if target == "ros2":
        filePath = Path(__file__).resolve().parent.parent.parent/"ros_ws"
        subprocess.run(
            ["colcon", "build"],
            cwd=filePath,
            check=True,
        )


def main():
    parser = argparse.ArgumentParser(
        description="Build, run and set up the Perseus rover software."
    )

    # adds menu options in the CLI
    subparsers = parser.add_subparsers(dest="command")

    build_parser = subparsers.add_parser(
        "build",
        help="Build the rover software (ROS 2 workspace or web UI)",
    )

    clean_parser = subparsers.add_parser(
        "clean",
        help="run clean.bash, which deletes the build folders",
    )

    setup_parser = subparsers.add_parser(
        "setup",
        help="Set up a computer for Perseus development",
    )

    run_parser = subparsers.add_parser(
        "run",
        help="Run one ROS 2 node (wraps ros2 run)",
    )

    launch_parser = subparsers.add_parser(
        "launch",
        help="Start a ROS 2 launch file (wraps ros2 launch)",
    )

    # add arguments for parser output
    build_parser.add_argument(
        "target",
        choices=["ros2", "webui"],
        help="ros2: colcon build in software/ros_ws | webui: vite build in software/web_ui",
    )

    setup_parser.add_argument(
        "target",
        choices=["member", "machine", "simulation"],
        help="member: a club member's computer | machine: a rover machine | simulation: the simulator",
    )

    launch_parser.add_argument(
        "package",
        help="ROS 2 package the launch file is in",
    )

    launch_parser.add_argument(
        "launch_file",
        help="Launch file to start",
    )

    run_parser.add_argument(
        "package",
        help="ROS 2 package the node is in",
    )

    run_parser.add_argument(
        "executable",
        help="Node to run from that package",
    )

    args = parser.parse_args()
    print(args)

    if args.command == "clean":
        clean()
    elif args.command == "build":
        build(args.target)

    return 0


if __name__ == "__main__":
    exit(main())
