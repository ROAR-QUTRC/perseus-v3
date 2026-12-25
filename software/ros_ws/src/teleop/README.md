# Teleop - Generic Controller

`generic_controller` turns `/joy` into any ROS message or service call, driven entirely by YAML. The node has no hardcoded controller layouts or output messages. A pad file says what the controller's buttons and sticks mean, a task file says what message to publish or service to call, and the node joins the two at startup.

The goal of the rewrite was easy config creation. Adding a new controller or a new output (drive, arm, bucket, anything with float or bool fields) should only need a YAML file, not a code change.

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

### Source files

Each `.cpp` in `src/generic_controller/` has a matching header in `include/generic_controller/`.

| File                 | What it does                                                                          |
| -------------------- | ------------------------------------------------------------------------------------- |
| `controller_config`  | Reads the YAML, applies `follows` and checks everything                               |
| `runtime_message`    | Loads a type by name and writes values into it                                        |
| `generic_controller` | The node: works out what's held and what each input is worth, then publishes or calls |

### Startup

1. **Parse the pad.** Reads `device.name`, every entry under `device.enables` and every entry under `device.inputs`.
2. **Parse the tasks.** Every entry under `task.` is one task. The `message:` block is walked down to its leaves, and each leaf becomes a field path (`twist.linear.x`) paired with the name of an input or enable (`drive_forward`).
3. **Check the names.** Every input, enable and deadman a task uses has to exist in the pad. A missing one stops the node with an error, and so does an unknown key, so typos don't get silently ignored.
4. **Load the message type at runtime.** The node only knows the type as a string from YAML (`geometry_msgs/msg/TwistStamped`), so it loads the type's libraries by name:
   - `rosidl_typesupport_introspection_cpp` describes the message: every field's name, type, byte offset and the total size. The node walks this tree to find the byte offset of each field path, and checks the field exists and is a `float`, `double` or `bool`.
   - `rosidl_typesupport_cpp` is what the middleware uses to serialize the message.

   Both libraries are kept loaded for the life of the node, since the type pointers live inside them.

5. **Allocate one message buffer per task** (the request, for a service), filled with defaults by the type's own init function. If the type has `header.stamp`, its offset is remembered.
6. **Create a `GenericPublisher`** per topic task, or a `GenericClient` per service task. They take a type name instead of a C++ type.

All the type lookup happens once. A typo in a field path or type name fails here, at startup, not at runtime.

### Runtime

On every `/joy` message the node loops over the tasks one after another. For a topic task:

1. If none of the task's deadmans are held, send the stop burst (see below) and stop. An input whose own deadman isn't held is sent as 0.
2. Read each input: raw axis or button, normalise with `rest`/`pressed`, apply the deadband, invert if set.
3. Multiply by the scaling. `scaling.default` normally, or the scaling for the held enable with the lowest `priority`.
4. Write each value into the buffer at its offset, write `header.stamp`, serialize, publish.

A service task only fires when its trigger goes from released to held, see [Calling a service](#calling-a-service).

The subscriber gets a normal typed message. Serialization is what every publisher does anyway, so MoveIt Servo or the drive node can't tell this came from a generic publisher.

Publishing follows the `/joy` rate, so `joy_node`'s `autorepeat_rate` in the pad file sets the output rate. Each task also has a timer at `frequency` that only acts when `/joy` goes stale (older than `timeout_ns`), so a dropped controller still sends the stop burst.

### Stop burst

When all of a task's deadmans are released, or `/joy` stops arriving while one is held, the task publishes `stop_burst` all-zero messages and then goes silent. The burst makes sure the stop gets through even if a message is dropped.

## Writing a pad (input) file

A pad file lives in `config/inputs/` and describes one controller. It's a flat list of names and knows nothing about the tasks, so any task can use any input. Group them with comments. If the same stick needs different scaling, just define it twice under two names, like `drive_forward` and `arm_forward`.

```yaml
joy_node:
  ros__parameters:
    autorepeat_rate: 50.0 # /joy rate, which is the output rate
    deadzone: 0.0 # let the controller node do the deadband

generic_controller:
  ros__parameters:
    device:
      name: "Dualsense"
      enables: # things you hold: deadmans and scaling modifiers
        deadman:
          axis: 2
          rest: 1.0
          pressed: -1.0
          condition:
            threshold: 0.75
        turbo:
          priority: 0
          axis: 5
          rest: 1.0
          pressed: -1.0
          condition:
            threshold: 0.75
      inputs: # values a task can put in its message
        # drive
        drive_forward:
          axis: 1
          deadband: 0.08
          scaling:
            default: 0.7
            turbo: 2.5
```

Keys for both inputs and enables:

| Key        | Default | Meaning                                                                              |
| ---------- | ------- | ------------------------------------------------------------------------------------ |
| `axis`     |         | Index into `/joy` axes. Use `axis` or `button`, not both                             |
| `button`   |         | Index into `/joy` buttons                                                            |
| `rest`     |         | Raw value when released. With `pressed`, rescales to 0 at rest, 1 pressed (triggers) |
| `pressed`  |         | Raw value when fully pressed. Set both or neither, and they can't be the same        |
| `deadband` | `0.0`   | Values smaller than this read as 0                                                   |
| `invert`   | `false` | Flip the sign                                                                        |
| `follows`  |         | Copy any keys not set here from another entry, e.g. `inputs.drive_forward`           |

If the axis or button isn't in `/joy`, or its value is NaN or infinite, inputs read 0 and enables count as not held.

Inputs only:

| Key       | Default | Meaning                                                            |
| --------- | ------- | ------------------------------------------------------------------ |
| `scaling` |         | `default` is required. Extra keys are enable names, e.g. `turbo`   |
| `deadman` |         | Enable that must be held for this input, instead of the task's one |

Enables only:

| Key                    | Default | Meaning                                |
| ---------------------- | ------- | -------------------------------------- |
| `condition.comparison` | `gt`    | When it counts as held, see below      |
| `condition.threshold`  | `0.5`   | Value to compare against               |
| `condition.tolerance`  | `0.0`   | How far off the threshold still counts |
| `priority`             | `0`     | Lowest wins when several are held      |
| `dependent`            |         | Another enable that has to be held too |

`comparison` is `gt`, `lt`, `eq` or `ne`. You can also pair one of the first two with one of the last two, so `[gt, eq]` is >=. Anything else stops the node.

Run `ros2 run joy joy_node` and `ros2 topic echo /joy` to find the axis and button numbers for a new controller.

### Adding an enable

An enable is anything you hold. It can swap the scaling, be a deadman, trigger a service or fill a `bool` field. Adding one, like a slow fine mode, is just config. No code changes.

1. Bind it in the pad under `device.enables`. Grab the index from `ros2 topic echo /joy`:

```yaml
enables:
  fine:
    button: 4
    priority: 1
```

2. Give each input a scaling for it:

```yaml
drive_forward:
  axis: 1
  scaling:
    default: 0.3
    fine: 0.1
```

An input with no scaling for a held enable just ignores it. The deadman still has to be held for anything to publish.

### Priority

If more than one enable is held, the one with the lowest `priority` picks the scaling:

```yaml
enables:
  turbo:
    priority: 0 # wins if both are held
    axis: 5
  fine:
    priority: 1
    button: 4
```

It's 0 if you leave it out. Two enables scaling the same input can't share a priority, the node won't start. It's set once per enable, so it's the same for every input, and it only affects scaling, not deadmans, services or bools.

### Deadmans

A deadman is just an enable. The task's `deadman` covers all of its inputs, and any input can have its own instead:

```yaml
enables:
  jaws_deadman:
    button: 4
inputs:
  bucket_jaws:
    axis: 7
    deadman: jaws_deadman
    scaling:
      default: 0.1
```

The task publishes while any of its deadmans is held. Inputs whose deadman isn't held go out as 0, and so do enables while the task's `deadman` isn't held.

### Copying another entry

`follows` fills in whatever you leave out. It also works on just `scaling` or `condition`:

```yaml
slow_forward:
  follows: inputs.drive_forward
  scaling:
    default: 0.2 # turbo still comes from drive_forward
other_turn:
  axis: 3
  scaling:
    follows: inputs.drive_turn.scaling
```

If you swap an axis for a button (or the other way), `rest` and `pressed` don't carry over.

## Writing a task (output) file

A task file lives in `config/outputs/` and describes one output. The `message:` block mirrors the ROS message, and each leaf is the name of an input or enable in the pad file.

```yaml
generic_controller:
  ros__parameters:
    task:
      arm:
        interface_type: geometry_msgs/msg/TwistStamped
        topic: /servo_node/delta_twist_cmds
        deadman: deadman # pad enable that must be held to publish
        frequency: 50.0 # timer rate for the stop burst after a /joy timeout
        timeout_ns: 500000000 # /joy older than this counts as lost
        stop_burst: 5 # zero messages sent on release or timeout
        message:
          twist:
            linear:
              x: arm_forward
              y: arm_left
              z: arm_up
            angular:
              x: arm_roll
              y: arm_pitch
              z: arm_yaw
```

Rules:

- Everything in a topic's `message:` needs a deadman. Inputs can have their own, enables always use the task's.
- `interface_type` can be any installed message type.
- `frequency`, `timeout_ns` and `stop_burst` have to be above 0. They default to 20 Hz, 0.5 s and 5 messages.
- Inputs fill `float` and `double` fields, enables fill `bool` fields. Strings and ints are rejected at startup.
- Array fields take a list, one name per element: `velocity: [bucket_lift, bucket_tilt, bucket_jaws, bucket_rotate]`. Dynamic arrays are sized once at startup to fit the list, and fixed-size arrays reject a list that's too long. Arrays of messages are not supported.
- Fields left out of `message:` keep their default value (usually 0).
- `header.stamp` is filled in automatically when the type has one.
- Write numbers as floats where ROS expects a double (`20.0`, not `20`), or the parameter is read as the wrong type.

To add a new task, write the task file using the pad's input names, add any inputs the pad is missing, then launch with `outputs:=<task>`.

### Calling a service

Give a task a `service` and a `trigger` instead of a `topic`. It calls the service once each time the trigger enable is pressed:

```yaml
lights:
  interface_type: std_srvs/srv/SetBool
  service: /lights/set
  trigger: lights
  message: # the request, leave it out if it's empty
    data: turbo
```

`deadman` is optional here. If it's set, it has to be held already when you press the trigger. If the service isn't up, the press is ignored with a warning. The response isn't checked.

### Several tasks in one file

One output file can hold more than one task. `config/outputs/excavation.yaml` has drive and the bucket together:

```yaml
generic_controller:
  ros__parameters:
    task:
      drive: ... # same as drive.yaml
      bucket:
        interface_type: actuator_msgs/msg/Actuators
        topic: bucket_actuators
        deadman: deadman
        frequency: 20.0
        timeout_ns: 500000000
        stop_burst: 5
        message:
          velocity: [bucket_lift, bucket_tilt, bucket_jaws, bucket_rotate]
          normalized: [bucket_magnet]
```

```bash
ros2 launch teleop controller.launch.py type:=dualsense outputs:=excavation
```

`bucket_driver` only accepts exactly 4 velocities and 1 normalized value, which this message always has, including in the stop burst. On the Dualsense the bucket uses the right stick (lift, tilt), the d-pad (jaws, rotate) and cross for the magnet. The bucket uses the same deadman as drive for now. While it's held, the magnet is on unless cross is pressed. Letting go of the deadman turns the magnet off too, so it drops whatever it's holding.

## Autonomy and manual control

The node doesn't do arming or takeover. Picking between the gamepad and autonomy is the twist mux's job, and the rest belongs to the auto stack. It just publishes while a deadman is held and goes quiet after the stop burst.

## Testing

| File in `test/`                     | What it tests                                                 |
| ----------------------------------- | ------------------------------------------------------------- |
| `test_controller_config.cpp`        | Reading and checking the config, no node needed               |
| `test_runtime_message.cpp`          | Writing values into message and service types, no node needed |
| `test_generic_controller.launch.py` | The whole node, driven with fake `/joy` messages              |

Run all of them:

```bash
colcon test --packages-select teleop
colcon test-result --test-result-base build/teleop --verbose
```

Or just one part, after building:

```bash
./build/teleop/test_controller_config
./build/teleop/test_runtime_message
```

An earlier version was tested on a real Dualsense. The flat layout and everything added with it has only been through the launch test so far.

## Troubleshooting

If it stops at `Starting generic controller node` and nothing else happens, the config is probably wrong. The error only prints once the node has shut down, and that can hang on some networks. Limit it to localhost to see the error:

```bash
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 launch teleop controller.launch.py outputs:=drive
```

## Not done yet

- Pads other than the Dualsense (xbox, 8bitdo, logitech, taranis) are not ported. `teleop_console` still defaults to `taranis`, so it fails to launch until that pad exists.
- `teleop_console`'s arm and take control buttons call `/teleop/arm_autonomy` and `/teleop/take_control`, which this node no longer provides.

## Differences from the Notion spec

Everything in the spec works, a few things are just laid out differently:

- Outputs are a map, ROS params squash a list of maps into one flat string array.
- Enables and inputs have their own sections instead of a `type` key.
- `priority` and `dependent` are on the enable, not repeated in every input's scaling.
- An output is either a topic or a service, not both.
- With no `condition`, an enable is held above 0.5, not 0. Triggers and drifting sticks don't rest at exactly 0.
- `timeout_ns` is per task since it's about the output stopping.
- `type` is called `interface_type`.
