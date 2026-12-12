# Teleop - Generic Controller

`generic_controller` turns `/joy` into any ROS message, driven entirely by YAML. The node has no hardcoded controller layouts or output messages. A pad file says what the controller's buttons and sticks mean, a task file says what message to publish, and the node joins the two at startup.

The goal of the rewrite was simple parsing and easy config creation. Adding a new controller or a new output (drive, arm, bucket, anything with float fields) should only need a YAML file, not a code change.

## Quick start

```bash
ros2 launch teleop controller.launch.py type:=dualsense outputs:=drive
ros2 launch teleop controller.launch.py type:=dualsense outputs:=drive,arm
```

| Argument  | Default     | Meaning                                                        |
| --------- | ----------- | -------------------------------------------------------------- |
| `type`    | `dualsense` | Pad file in `config/inputs/`, without `.yaml`                  |
| `config`  | `""`        | Full path to a pad file, overrides `type`                      |
| `outputs` | `drive`     | Comma-separated task files in `config/outputs/`, or full paths |
| `debug`   | `true`      | Sets the node's log level to DEBUG                             |

The launch file starts `joy_node` with the pad file and `generic_controller` with the pad file plus every output file. One node can run several tasks at once, so `outputs:=drive,arm` publishes both from the same controller.

## How it works

```
config/inputs/dualsense.yaml ─┐
                              ├─> generic_controller ─> joy_vel                       (drive)
config/outputs/drive.yaml ────┤          ^           ─> /servo_node/delta_twist_cmds  (arm)
config/outputs/arm.yaml ──────┘          │
                                    joy_node (/joy)
```

### Startup

1. **Parse the pad.** Reads `device.name`, the `deadman`, every entry under `device.enables`, and the bindings under `device.<task>`.
2. **Parse the tasks.** Every entry under `task.` is one task. The `message:` block is walked down to its leaves, and each leaf becomes a field path (`twist.linear.x`) paired with a control name (`forward`).
3. **Bind.** Each control in a task is matched to the pad's binding for that task. A missing binding, a missing `scaling.default` or an enable the pad doesn't define stops the node with an error.
4. **Load the message type at runtime.** The node only knows the type as a string from YAML (`geometry_msgs/msg/TwistStamped`), so it loads the type's libraries by name:
   - `rosidl_typesupport_introspection_cpp` describes the message: every field's name, type, byte offset and the total size. The node walks this tree to find the byte offset of each field path, and checks the field exists and is a `float` or `double`.
   - `rosidl_typesupport_cpp` is what the middleware uses to serialize the message.

   Both libraries are kept loaded for the life of the node, since the type pointers live inside them.

5. **Allocate one message buffer per task**, filled with defaults by the type's own init function. If the type has `header.stamp`, its offset is remembered.
6. **Create a `GenericPublisher`** per task. It takes a type name instead of a C++ type and publishes serialized bytes.

All the type lookup happens once. A typo in a field path or type name fails here, at startup, not at runtime.

### Runtime

On every `/joy` message the node loops over the tasks one after another and publishes each one:

1. If the deadman isn't held, send the stop burst (see below) and stop.
2. Read each binding: raw axis or button, normalise with `rest`/`pressed`, apply the deadband, invert if set.
3. Multiply by the scaling. `scaling.default` normally, or the scaling for the first held enable listed in the task's `enables`.
4. Write each value into the buffer at its offset, write `header.stamp`, serialize, publish.

The subscriber gets a normal typed message. Serialization is what every publisher does anyway, so MoveIt Servo or the drive node can't tell this came from a generic publisher.

Publishing follows the `/joy` rate, so `joy_node`'s `autorepeat_rate` in the pad file sets the output rate. Each task also has a timer at `frequency` that only acts when `/joy` goes stale (older than `timeout_ns`), so a dropped controller still sends the stop burst.

### Stop burst

When the deadman is released, or `/joy` stops arriving while it's held, each task publishes `stop_burst` all-zero messages and then goes silent. The burst makes sure the stop gets through even if a message is dropped.

## Writing a pad (input) file

A pad file lives in `config/inputs/` and describes one controller. Bindings are grouped by task, so the same stick can mean different things in different tasks and each controller has its own tuning.

```yaml
joy_node:
  ros__parameters:
    autorepeat_rate: 50.0 # /joy rate, which is the output rate
    deadzone: 0.0 # let the controller node do the deadband

generic_controller:
  ros__parameters:
    device:
      name: "Dualsense"
      deadman: # must be held for anything to publish
        axis: 2
        rest: 1.0
        pressed: -1.0
        threshold: 0.75
      enables: # modifiers a task can opt into
        turbo:
          axis: 5
          rest: 1.0
          pressed: -1.0
          threshold: 0.75
      drive: # bindings for the task called "drive"
        forward:
          axis: 1
          deadband: 0.08
          scaling:
            default: 0.7
            turbo: 2.5
```

Binding keys:

| Key         | Default | Meaning                                                                              |
| ----------- | ------- | ------------------------------------------------------------------------------------ |
| `axis`      |         | Index into `/joy` axes. Use `axis` or `button`                                       |
| `button`    |         | Index into `/joy` buttons                                                            |
| `rest`      |         | Raw value when released. With `pressed`, rescales to 0 at rest, 1 pressed (triggers) |
| `pressed`   |         | Raw value when fully pressed                                                         |
| `deadband`  | `0.0`   | Values smaller than this read as 0                                                   |
| `invert`    | `false` | Flip the sign                                                                        |
| `threshold` | `0.5`   | For the deadman and enables: counts as held at or above this                         |
| `scaling`   |         | `default` is required. Extra keys are enable names, e.g. `turbo`                     |

Run `ros2 run joy joy_node` and `ros2 topic echo /joy` to find the axis and button numbers for a new controller.

## Writing a task (output) file

A task file lives in `config/outputs/` and describes one output. The `message:` block mirrors the ROS message, and each leaf is a control name that the pad file binds.

```yaml
generic_controller:
  ros__parameters:
    task:
      arm:
        interface_type: geometry_msgs/msg/TwistStamped
        topic: /servo_node/delta_twist_cmds
        frequency: 50.0 # timer rate for the stop burst after a /joy timeout
        timeout_ns: 500000000 # /joy older than this counts as lost
        stop_burst: 5 # zero messages sent on release or timeout
        enables: [turbo] # pad enables this task responds to
        message:
          twist:
            linear:
              x: forward
              y: left
              z: up
            angular:
              x: roll
              y: pitch
              z: yaw
```

Rules:

- `interface_type` can be any installed message type.
- Leaf fields must be `float` or `double`. Strings and ints are rejected at startup.
- Array fields take a list, one control per element: `velocity: [lift, tilt, jaws, rotate]`. Dynamic arrays are sized once at startup to fit the list, and fixed-size arrays reject a list that's too long. Arrays of messages are not supported.
- Fields left out of `message:` keep their default value (usually 0).
- `header.stamp` is filled in automatically when the type has one.
- Write numbers as floats where ROS expects a double (`20.0`, not `20`), or the parameter is read as the wrong type.

To add a new task, write the task file, add a `device.<task>` block to each pad that should drive it, then launch with `outputs:=<task>`.

### Several tasks in one file

One output file can hold more than one task. `config/outputs/excavation.yaml` has drive and the bucket together:

```yaml
generic_controller:
  ros__parameters:
    task:
      drive:
        ...                      # same as drive.yaml
      bucket:
        interface_type: actuator_msgs/msg/Actuators
        topic: bucket_actuators
        frequency: 20.0
        timeout_ns: 500000000
        stop_burst: 5
        message:
          velocity: [lift, tilt, jaws, rotate]
          normalized: [magnet]
```

```bash
ros2 launch teleop controller.launch.py type:=dualsense outputs:=excavation
```

`bucket_driver` only accepts exactly 4 velocities and 1 normalized value, which this message always has, including in the stop burst. On the Dualsense the bucket uses the right stick (lift, tilt), the d-pad (jaws, rotate) and cross for the magnet. The magnet is on unless cross is pressed, the same as the old `bucket_controller`. Like everything else, the bucket only moves while the deadman is held.

## Takeover and arming

A task can own the takeover block, which lets autonomy and the operator hand control back and forth. Only one task may have it.

```yaml
takeover:
  lock_topic: /teleop/navigation_lock
  arm_service: /teleop/arm_autonomy
  take_control_service: /teleop/take_control
```

The services and topic names come from the config, so they're only created when a task declares them.

| Interface                | Type               | Behaviour                                                   |
| ------------------------ | ------------------ | ----------------------------------------------------------- |
| `/teleop/autonomy_armed` | `std_msgs/Bool`    | Latched. `true` in AUTONOMY, `false` in MANUAL              |
| `lock_topic`             | `std_msgs/Bool`    | Republished at 10 Hz. `true` in MANUAL locks navigation out |
| `arm_service`            | `std_srvs/Trigger` | Switch to AUTONOMY. Refused while the deadman is held       |
| `take_control_service`   | `std_srvs/Trigger` | Switch to MANUAL and send the stop burst                    |

In AUTONOMY the controller stays silent. Holding the deadman takes control back to MANUAL straight away.

Arming was carried over from the old node to keep behaviour the same. How it should work long term (and whether it belongs in this node) is still undecided. The old bucket handover (`/bucket/*`) was not ported.

## Testing

Tested locally with a real Dualsense and with a launch test that drives the node through fake `/joy` messages.

## Not done yet

- Pads other than the Dualsense (xbox, 8bitdo, logitech, taranis) are not ported. `teleop_console` still defaults to `taranis`, so it fails to launch until that pad exists.
- Bucket handover.
