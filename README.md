# DuckieBot Lane Follower

Follows lane markings on a Duckiebot DB21J using the robot's camera. The default Docker launcher runs the ROS lane follower on the robot in a container built on `dt-core`.

---

## Prerequisites

- Windows with WSL2 (Ubuntu recommended)
- `dts` (Duckietown Shell) installed inside WSL
- Docker Desktop with WSL2 backend enabled
- Robot hostname (e.g. `nasavpns`) on the same WiFi as your machine

---

## Setup

### 1. Install dts (if not already done)

Open a WSL terminal and run:

```bash
pip3 install --no-cache-dir --user -U duckietown-shell
dts --set-version daffy
dts update
```

### 2. Clone the repo

```bash
git clone https://github.com/aarushpawar/DuckieBot.git
cd DuckieBot
```

---

## Build and run

### Build on the robot

```bash
dts devel build -f -H HOSTNAME
```

Replace `HOSTNAME` with your robot's name (e.g. `nasavpns`).

### Run on the robot

```bash
dts devel run -H HOSTNAME
```

This runs `launchers/default.sh`, which starts `lane_follower_backup/lane_follower_node.launch` with `veh:="$VEHICLE_NAME"`. The node subscribes to `/{veh}/camera_node/image/compressed` and publishes velocity commands to `/{veh}/car_cmd_switch_node/cmd`. Lane following starts enabled.

### Run the standalone lane follower

From the repository root in a ROS environment, pass the short robot hostname without `.local`:

```bash
python3 code/simple_lane_follow.py --hostname myduckie
```

You can also set the hostname through the environment:

```bash
DUCKIE_HOSTNAME=myduckie python3 code/simple_lane_follow.py
```

`--hostname` takes precedence over `DUCKIE_HOSTNAME`. Omitting the flag with the variable unset or empty uses `nasavpns`. The script uses the selected name for the camera and wheel ROS topics, the kinematics YAML file, and the dashboard URL (`http://HOSTNAME.local:8765/`).

---

## Enable or disable lane following over ROS

Once the default container is running, open the robot's ROS environment from a separate WSL terminal:

```bash
dts start_gui_tools HOSTNAME
```

Then publish `false` to disable lane following or `true` to enable it again:

```bash
rostopic pub -1 /HOSTNAME/lane_follower_node/enable std_msgs/Bool "data: false"
rostopic pub -1 /HOSTNAME/lane_follower_node/enable std_msgs/Bool "data: true"
```

---

## WSL-specific notes

- Run all `dts` and `git` commands inside WSL, not PowerShell or CMD
- Docker Desktop must be running on Windows with the WSL2 integration enabled for your distro (Docker Desktop > Settings > Resources > WSL Integration)
- If `dts fleet discover` doesn't find the robot, make sure your WSL network adapter and Windows are on the same WiFi network. Bridged networking works best; if using NAT (default), mDNS may not resolve — use the robot's IP address directly instead

---

## Robot access

```bash
ssh duckie@HOSTNAME.local   # password: quackquack
dts fleet discover          # find robots on the network
```
