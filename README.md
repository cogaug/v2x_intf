# v2x_intf_pkg

ROS 2 bridge between `v2x_intf_msg/Recognition` topics and a UDP V2X endpoint.

## Architecture

The project is split into a reusable Python library and a ROS adapter:

- [`v2x_core`](v2x_core/README.md): ROS-independent J2735/J3224 protocol
  codecs and UDP transport. See that package's README for its API, standalone
  Python usage, and SAE ASN.1 setup instructions.
- `v2x_intf_pkg/ros/`: ROS message adapter and bridge node

Outgoing messages flow from `v2x/recognition` through `RecognitionCodec` into a
UPER-encoded J3224 SDSM (J2735 message ID 41). The MessageFrame is wrapped in an
IFM 0.7 envelope and sent over UDP. Incoming raw J2735 MessageFrames are decoded
and published on `v2x/r_recognition`.

ITT custom messages (DSRCmsgID 254, PSID `016792`) are carried as raw bytes in
`std_msgs/UInt8MultiArray`: publish to `v2x/custom_msg` to send, and received
ones are published on `v2x/r_custom_msg`. See `doc/ITT_CUSTOM_MESSAGE.md`.

The ROS bridge has no knowledge of ASN.1 at all; `v2x_core` locates and
compiles the official SAE ASN.1 module collection on its own.

## Build with colcon

This repository is a ROS 2 package and should be placed in the `src` directory
of a colcon workspace. The `v2x_intf_msg` package must also be installed or
available in the same workspace.

Open Bash and source your ROS 2 installation. Replace `<distro>` with the ROS 2
distribution installed on the computer, for example `humble` or `jazzy`.

```bash
source /opt/ros/<distro>/setup.bash
python3 -m pip install 'pycrate>=0.8'
```

Copy the licensed SAE ASN.1 modules into `v2x_core/asn1/` first (they are not
in git; see [`v2x_core/asn1/README.md`](v2x_core/asn1/README.md)). The build installs
them together with `v2x_core/asn1_itt/ITT-V2V.asn`.

From the workspace root (the directory containing `src`), install dependencies
and build the message package and this package:

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select v2x_intf_msg v2x_intf_pkg
```

`--symlink-install` is useful during Python development because many source
changes become available without copying the package again. Rebuild after
changing package metadata, entry points, or installed resources (including
the `.asn` files when building without `--symlink-install`).

After a successful build, source the workspace overlay:

```bash
source install/setup.bash
```

The overlay must be sourced in every new Bash terminal. To source it
automatically, add it to `~/.bashrc`:

```bash
echo 'source ~/ros2_ws/install/setup.bash' >> ~/.bashrc
source ~/.bashrc
```

## Run from Bash

Start the bridge with its default configuration:

```bash
ros2 run v2x_intf_pkg v2x_intf_node
```

To select the UDP endpoints explicitly:

```bash
ros2 run v2x_intf_pkg v2x_intf_node \
  --obu-ip 127.0.0.1 \
  --obu-port 1516 \
  --local-port 5398
```

The arguments mean:

- `--obu-ip`: destination OBU or V2X service IP address
- `--obu-port`: destination UDP port used for outgoing packets
- `--local-port`: local UDP port on which incoming packets are received

The defaults are defined in `v2x_intf_pkg/config.py`. Stop the node with
`Ctrl+C`. See [`v2x_core/README.md`](v2x_core/README.md) for how the SAE
ASN.1 module collection is located when the node starts.

## Verify the ROS topics

In another Bash terminal, source the same ROS installation and workspace, then
inspect the topics:

```bash
source /opt/ros/<distro>/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 topic list
ros2 topic echo /v2x/r_recognition
```

Outgoing `v2x_intf_msg/Recognition` messages should be published to
`/v2x/recognition`. Valid incoming UDP packets are decoded and published on
`/v2x/r_recognition`.

## Test the V2V topics without an OBU

`v2x_core.tools.fake_obu` echoes every message the bridge sends back to the
bridge, as an OBU does for a received message. `v2v_msg_test` publishes
RecognitionEx, Situation and Negotiation messages and checks the ones
received on `/v2v/r_recognition_ex`, `/v2v/r_situation` and
`/v2v/r_negotiation` field by field. Run each in its
own terminal with the workspace sourced:

```bash
python3 -m v2x_core.tools.fake_obu
ros2 run v2x_intf_pkg v2x_intf_node
ros2 run v2x_intf_pkg v2v_msg_test
```

Each received message is logged as `match` or `MISMATCH: ...` with the
round-trip time. Parameters such as `-p period:=0.5 -p objects:=20
-p other_vehicles:=7
-p required_actions:=9 -p path_points:=20` change the load, and
`-p send:=false` only receives (for a test between two OBUs).

If the node reports that the local address is already in use, stop the process
using that UDP port or run the bridge with a different `--local-port` value.
