# Husky A200: ROS 2 Jazzy over Netgear Wi-Fi

## Working setup

Robot: Clearpath Husky A200, `cpr-a200-0305`, serial `a200-0305`.
ROS distribution: Jazzy. Middleware: Fast DDS (`rmw_fastrtps_cpp`).
ROS domain: `0`. Robot namespace: `/a200_0305`.

Connection path:

```text
Laptop Wi-Fi -> Netgear WNR2000v5 -> LAN4 Ethernet -> Husky
```

The Husky connects to a router LAN port, not the Internet/WAN port.
The router provides local Wi-Fi communication even without an internet uplink.
Internet access for the laptop/chat is separate from local robot access.

Observed addresses during setup:

| Device/interface | Address or purpose |
| --- | --- |
| Netgear LAN | 192.168.1.1 |
| Husky router-network address | 192.168.1.2/24, assigned by DHCP |
| Laptop Wi-Fi | 192.168.1.3, interface wlp0s20f3 |
| Husky maintenance address | 192.168.131.1/24 |
| Laptop wired maintenance address | 192.168.131.100 |
| Husky enp3s0 | Direct laptop Ethernet connection, observed 1 Gbps |
| Husky eno1 | Netgear Ethernet connection, observed 100 Mbps |
| Husky br0 | Existing bridge containing both Ethernet interfaces |

The port mapping was confirmed using neighbor MAC addresses and the bridge forwarding table.
Earlier, the Husky received 10.42.0.233 from laptop connection sharing at 10.42.0.1;
that was not its final Netgear address. A disconnected router cable also caused
`eno1` to report `NO-CARRIER`; after reconnection, the Husky received 192.168.1.2.

The Husky also has a USB Ralink RT2870/RT3070 Wi-Fi adapter using `rt2800usb`,
interface `wlx00e04d9facea`. It was disconnected and was not used for this setup.

## Robot changes made

The existing Ethernet bridge configuration was retained. No new robot Wi-Fi
connection was configured.

Clearpath's existing Fast DDS discovery service was enabled through
`/etc/clearpath/robot.yaml`, by adding the following under `system.ros2`:

```yaml
middleware:
  implementation: rmw_fastrtps_cpp
  discovery: server
  servers:
    - hostname: cpr-a200-0305
      ip: 192.168.131.1
      port: 11811
      server_id: 0
      enabled: true
```

The existing namespace and other robot configuration were preserved. The
configuration was validated with the installed Clearpath configuration library
before being applied.

The server entry retains the robot's maintenance IP. Clearpath recognizes the
local hostname and generates a loopback target for robot processes:

```bash
ROS_DISCOVERY_SERVER="127.0.0.1:11811;"
```

The generated discovery launch command is:

```bash
fastdds discovery -i 0 -p 11811
```

Its listener was verified on `0.0.0.0:11811` (UDP), so laptop clients can use
`192.168.1.2:11811`.

Clearpath's configuration watcher detected the YAML change, regenerated files,
and automatically restarted robot ROS services. This change restarted the ROS
services; it did not issue a computer reboot command.

Relevant files and services:

- `/etc/clearpath/robot.yaml`: persistent source configuration.
- `/etc/clearpath/setup.bash`: generated robot ROS environment.
- `/etc/clearpath/discovery-server-start`: generated discovery launcher.
- `clearpath-robot.service`: Clearpath generation and bringup.
- `clearpath-platform.service`: platform ROS nodes.
- `clearpath-discovery.service`: discovery server; verified enabled and active.

The discovery service starts with Clearpath robot bringup at boot. Do not run a
second manual discovery server on port 11811. Edit the source YAML rather than
generated files, which Clearpath can overwrite.

Helper files:

- `/home/robot/ros2-network-setup/laptop-ros2.bash`

(The pre-discovery `robot.yaml` backups were removed on 2026-12-10 after the
sensor configuration was deployed; the live config is `/etc/clearpath/robot.yaml`.)

## Laptop firewall fix

SSH and ping worked, but ROS topic discovery/data initially failed. Laptop UFW
was active and allowed 192.168.0.0/24, while the actual robot was on
192.168.1.0/24.

This rule was added on the laptop and resolved the failure:

```bash
sudo ufw allow in on wlp0s20f3 from 192.168.1.2 to any proto udp
```

It permits incoming DDS UDP traffic from this robot through the laptop Wi-Fi
interface. The firewall remains enabled, and the rule persists across reboots.
If the robot IP or laptop interface name changes, update the rule accordingly.
The discovery server handles discovery; topic data still travels between ROS
participants, so allowing only server port 11811 on the laptop is insufficient.

## Every fresh laptop terminal

Connect the laptop to the Netgear main Wi-Fi network, then run these commands
in a LOCAL laptop terminal, not inside an SSH session:

```bash
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
export ROS_DISCOVERY_SERVER=192.168.1.2:11811
export ROS_SUPER_CLIENT=TRUE
unset ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS

ros2 daemon stop
ros2 daemon start
sleep 5
ros2 topic list
```

`ROS_SUPER_CLIENT=TRUE` gives CLI introspection access to the full discovery
graph. Restarting the ROS daemon ensures it uses the current settings. Repeated
restarts are unnecessary once the daemon is running with the correct settings.

Important: use `export ROS_DISCOVERY_SERVER=...`, with a space after `export`.
The earlier typo `export_DISCOVERY_SERVER=...` did not set the required variable.

View live odometry:

```bash
ros2 topic echo /a200_0305/platform/odom nav_msgs/msg/Odometry
```

Press Ctrl+C to stop. For a bounded single-sample test:

```bash
ros2 topic echo /a200_0305/platform/odom nav_msgs/msg/Odometry --once --timeout 10
```

The user confirmed successful topic listing and odometry from the laptop after
the firewall fix. Remote motion commands were not tested as part of this setup.
The command input `/a200_0305/cmd_vel` was inspected and uses
`geometry_msgs/msg/TwistStamped`, rather than an unstamped Twist.

## Verify connectivity and automatic startup

On the laptop:

```bash
ip route get 192.168.1.2
ping -c 3 192.168.1.2
ssh robot@192.168.1.2
```

During the successful network check, the route used `wlp0s20f3` with source
192.168.1.3. Keep the direct Ethernet cable attached until Wi-Fi works, then
disconnect it and repeat the odometry test to confirm independent operation.

On the Husky, through SSH:

```bash
systemctl is-enabled clearpath-discovery
systemctl is-active clearpath-discovery
systemctl status clearpath-discovery --no-pager
ss -uln | grep 11811
ip -br address
```

Expected service results: `enabled` and `active`.

## Keep the robot address stable

192.168.1.2 was assigned by DHCP. A DHCP reservation was recommended but was NOT
configured during this session. In the Netgear administration interface at
http://192.168.1.1, reserve 192.168.1.2 for the Husky's bridge MAC address:

```text
b6:b0:5d:2c:bb:47
```

Confirm the current bridge MAC with `ip link show br0` before making the
reservation. Ensure the address belongs to the Husky and is not assigned to
another device. If the robot IP changes, update both the laptop discovery
variable and its UFW rule.

## Troubleshooting

- Ethernet `NO-CARRIER`: check router power, cable seating, LAN link light,
  cable, and LAN port before changing software settings.
- SSH works but topics do not: check laptop UFW, discovery-server address,
  RMW implementation, domain ID, and restart the CLI daemon after environment
  changes.
- Only `/parameter_events` and `/rosout`: verify the discovery variable spelling,
  `ROS_SUPER_CLIENT=TRUE`, and UDP firewall access.
- Topic name appears but echo cannot determine its type: wait for discovery or
  provide the explicit message type as in the odometry command above.
- A warning about `ROS_LOCALHOST_ONLY` being deprecated is avoided by unsetting
  it; that warning was not the cause of the firewall failure.
- Use the router's main Wi-Fi; guest/client isolation can prevent local access.

Laptop diagnostic commands:

```bash
ip route get 192.168.1.2
printenv | grep -E 'ROS|RMW|DDS|FAST'
sudo ufw status
```

## Copy this guide to the laptop

Run in a local laptop terminal while connected to Netgear Wi-Fi:

```bash
scp robot@192.168.1.2:/home/robot/ros2-network-setup/HUSKY_ROS2_WIFI_SETUP.md "$HOME/Downloads/"
```

This creates a standalone laptop copy; opening it does not require the robot.
The same file can be downloaded with an SFTP client using the robot SSH login.

Optional: copy the laptop environment helper too:

```bash
scp robot@192.168.1.2:/home/robot/ros2-network-setup/laptop-ros2.bash "$HOME/"
source "$HOME/laptop-ros2.bash"
ros2 daemon stop
ros2 daemon start
```

## Reference documentation

- Netgear WNR2000v5 manual:
  https://www.downloads.netgear.com/files/GDC/WNR2000V5/WNR2000v5_UM_10Oct2014.pdf
- ROS 2 discovery server documentation:
  https://github.com/ros2/ros2_documentation/blob/rolling/source/Developer-Tools/Introspection-and-analysis/Discovery-Server/Discovery-Server.rst

The installed Jazzy Clearpath configuration and generators were used to verify
the robot-specific schema and startup behavior.
