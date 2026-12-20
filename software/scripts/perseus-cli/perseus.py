"""
ROAR-ACT-36: Perseus CLI

A Python command called perseus (also per and p) that wraps ros2 run and ros2 launch and handles sourcing.
Subcommands:
clean
build <ros2|webui>
run
launch
It has to run both as a binary and as a standalone Python script, with full tab completion.
Extra settings go after --.
"""

import argparse
import subprocess
from pathlib import Path
import sys


def clean():
    filePath = Path(__file__).resolve().parent.parent / "clean.bash"
    print(filePath)
    subprocess.run(
        [filePath],  # executable and command ?
        check=True,  # Raises a subprocess.CalledProcessError exception if the command exits with a non-zero status code.
    )


def build(target):
    # should this assume that you're already in the dev shell or should the cli enter it for you ?
    if target == "ros2":
        filePath = Path(__file__).resolve().parent.parent.parent / "ros_ws"
        subprocess.run(
            ["colcon", "build"],
            cwd=filePath,
            check=True,
        )

    elif target == "webui":
        filePath = Path(__file__).resolve().parent.parent.parent / "web_ui"
        subprocess.run(
            ["vite", "build"],
            cwd=filePath,
            check=True,
        )


def setup(target):
    repo_root = Path(__file__).resolve().parents[3]

    if target == "member":
        # The steps from member-setup.sh after it clones the repo.
        # skip the clone because anyone running perseus already has it.
        subprocess.run(
            [repo_root / "software" / "scripts" / "nix-setup.sh"],
            check=True,
        )
        subprocess.run(
            ["devenv", "--profile", "dev", "allow"],
            cwd=repo_root,
            check=True,
        )
        print(
            "Setup complete! cd out and back into perseus-v3 to load the environment."
        )
    else:
        # No script exists for these yet; do we want to include the option for them later ?
        print(f"perseus setup {target}: not available yet")


def run(package, executable, extra_args):
    #extra_args is for all code after -- 
    print(f"args is {extra_args}")
    repo_root = Path(__file__).resolve().parents[3]
    setup_file = repo_root / "software" / "ros_ws" / "install" / "setup.bash"
    extra_text = " ".join(extra_args)
    command = f"source {setup_file} && ros2 run {package} {executable} {extra_text}"
    print(f"The command is {command}")

    subprocess.run(
        ["bash", "-c", command],
        check=True,
    )


def launch(package, launch_file):
    repo_root = Path(__file__).resolve().parents[3]
    setup_file = repo_root / "software" / "ros_ws" / "install" / "setup.bash"

    command = f"source {setup_file} && ros2 launch {package} {launch_file}"

    subprocess.run(
        ["bash", "-c", command],
        check=True,
    )


def main():

    print(sys.argv)
    if "--" in sys.argv:
        position = sys.argv.index("--")
        print(f"-- is present at position : {position}")
        before = sys.argv[1:position]
        print(before)
        after =  sys.argv[position+1:]
        print(after)
    else :
        print("No -- present")
        before = sys.argv[1:]
        print(before)
        after = [] 
    

    parser = argparse.ArgumentParser(
        description="Build, run and set up the Perseus rover software."
    )

    # adds menu options in the CLI
    subparsers = parser.add_subparsers(dest="command")

    build_parser = subparsers.add_parser(
        "build",
        help="Build the rover software (ROS 2 workspace or web UI)",
    )

    subparsers.add_parser(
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

    args = parser.parse_args(before)
    print(args)

    match args.command:
        case "clean":
            clean()
        case "build":
            build(args.target)
        case "setup":
            setup(args.target)
        case "run":
            run(args.package, args.executable, after)
        case "launch":
            launch(args.package, args.launch_file)

    return 0


if __name__ == "__main__":
    exit(main())
