# LAB 7: is this number prime? Ask from ROS 2

In LAB 5 the question came from Python over MAVLink. Now it comes from ROS 2.

PX4 talks to ROS 2 through the uXRCE-DDS bridge: the `uxrce_dds_client` module on PX4 and the Micro XRCE-DDS Agent on the companion computer.
The file `src/modules/uxrce_dds_client/dds_topics.yaml` lists which uORB topics cross the bridge:

- `publications`: uORB topics that PX4 sends to ROS 2. Their ROS 2 names start with `/fmu/out/`.
- `subscriptions`: ROS 2 topics that PX4 receives and publishes into uORB. Their names start with `/fmu/in/`.

You add the two topics of the prime app to this list. The app does not change: it still answers every `ubicoders_prime_request` on `ubicoders_prime`, no matter where the request comes from. MAVLink from LAB 5 keeps working too.

- Start branch: `ubicoders_v1.17.0_lab7_start` (the finished LAB 5 plus this file).
- Finished lab: `ubicoders_v1.17.0_lab7_solution`. Compare with it if you get stuck.

## What you will change

| Step | File | What you do |
|---|---|---|
| 7.1 | `src/modules/uxrce_dds_client/dds_topics.yaml` | send `ubicoders_prime` to ROS 2 |
| 7.2 | `src/modules/uxrce_dds_client/dds_topics.yaml` | receive `ubicoders_prime_request` from ROS 2 |
| 7.3 | | build, flash and check |

All paths are relative to your `PX4-Autopilot` folder. Keep Unix line endings (LF). The file is YAML: indent with spaces, never with tabs.

## Step 0: get the start branch

```bash
# go to your PX4 folder
cd PX4-Autopilot
# download the lab branches from GitHub
git fetch origin
# switch to the start branch of this lab
git checkout ubicoders_v1.17.0_lab7_start
```

## Step 7.1: send the answer to ROS 2

Open `src/modules/uxrce_dds_client/dds_topics.yaml`.
Go to the end of the `publications:` list, right before the line `# Create uORB::Publication` and `subscriptions:`.
Add an empty line and the new entry after the last publication (`gimbal_device_attitude_status`):

```yaml
  - topic: /fmu/out/gimbal_device_attitude_status
    type: px4_msgs::msg::GimbalDeviceAttitudeStatus
    rate_limit: 20.

  - topic: /fmu/out/ubicoders_prime
    type: px4_msgs::msg::UbicodersPrime

# Create uORB::Publication
subscriptions:
```

- `topic` is the ROS 2 topic name. The part after `/fmu/out/` is the uORB topic name.
- `type` is the ROS 2 message type. It must match the `.msg` file name: `msg/UbicodersPrime.msg` becomes `px4_msgs::msg::UbicodersPrime`.
- There is no `rate_limit`, so every answer is sent.

## Step 7.2: receive the request from ROS 2

In the same file, add the new entry as the first one under `subscriptions:`:

```yaml
subscriptions:
  - topic: /fmu/in/ubicoders_prime_request
    type: px4_msgs::msg::UbicodersPrimeRequest

  - topic: /fmu/in/register_ext_component_request
```

PX4 publishes every message it receives on `/fmu/in/ubicoders_prime_request` into the uORB topic `ubicoders_prime_request`. That wakes the app, as in LAB 5.

## Step 7.3: build, flash and check

Use the target of your own board: `px4_fmu-v5_default`, `px4_fmu-v6c_default` or `px4_fmu-v6x_default`.

```bash
# compile the firmware and flash it to the board on USB
docker compose run --rm px4 make px4_fmu-v6c_default upload
```

The build makes the bridge code from `dds_topics.yaml`. A typo in a topic or type name stops the build here.

In the PX4 shell (QGroundControl, Analyze Tools, MAVLink Console):

```sh
# is the bridge client running, and is it connected to the agent?
uxrce_dds_client status
# the last request, from ROS 2 or from MAVLink
listener ubicoders_prime_request
# the last answer of the app
listener ubicoders_prime
```

The ROS 2 side lives in the `ros2` branch of `ips_onboard_px4`: the `px4_msgs` package needs the two message files `UbicodersPrime.msg` and `UbicodersPrimeRequest.msg`, and a node publishes the request and prints the answer.

TODO: ROS 2 steps (agent start, `px4_msgs` with the two messages, the node, and the `ros2 topic` commands to check).
