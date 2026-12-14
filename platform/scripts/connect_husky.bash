#!/usr/bin/env bash
# Run in a local laptop Bash terminal connected to the Netgear main Wi-Fi:
#   source platform/scripts/connect_husky.bash
# If DHCP changes the robot address:
#   export HUSKY_IP=192.168.1.2
#   source platform/scripts/connect_husky.bash
# Returns 0 only after receiving live odometry; returns 1 on failure.
# Environment settings remain in your shell even if the connection check fails.

if [ -z "${BASH_VERSION:-}" ]; then
    printf '%s\n' 'Use this script from Bash: source platform/scripts/connect_husky.bash' >&2
    return 1
fi
if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    printf '%s\n' 'Source this script so its settings persist: source platform/scripts/connect_husky.bash' >&2
    exit 1
fi

_husky_connect_main() {
    local robot_ip="${HUSKY_IP:-192.168.1.2}"
    local setup=/opt/ros/jazzy/setup.bash

    if [[ ! -r $setup ]]; then
        printf 'ROS 2 Jazzy setup is missing or unreadable: %s\n' "$setup" >&2
        return 1
    fi
    if ! source "$setup"; then
        printf '%s\n' 'Failed to load ROS 2 Jazzy.' >&2
        return 1
    fi
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export ROS_DOMAIN_ID=0
    export ROS_DISCOVERY_SERVER="${robot_ip}:11811"
    export ROS_SUPER_CLIENT=TRUE
    unset ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS

    if ! command -v ros2 >/dev/null 2>&1 || ! command -v timeout >/dev/null 2>&1; then
        printf '%s\n' 'Connection checks require ros2 and the timeout command.' >&2
        return 1
    fi

    printf 'Using Husky discovery server %s\n' "$ROS_DISCOVERY_SERVER"
    if command -v ping >/dev/null 2>&1; then
        if ! ping -c 1 -W 2 "$robot_ip" >/dev/null 2>&1; then
            printf '%s\n' 'Ping failed; trying ROS anyway (ICMP may be blocked).' >&2
        fi
    fi

    if ! timeout 15s ros2 daemon stop || ! timeout 15s ros2 daemon start; then
        printf '%s\n' 'Could not restart the ROS 2 daemon within 15 seconds per command.' >&2
        return 1
    fi

    printf '%s\n' 'Waiting for discovery and live /a200_0305/platform/odom (up to 20 seconds)...'
    if timeout 20s ros2 topic echo /a200_0305/platform/odom nav_msgs/msg/Odometry --once --timeout 15 >/dev/null; then
        printf '%s\n' 'Husky connection verified: received live odometry.'
        printf '%s\n' 'View topics: ros2 topic list'
        return 0
    fi

    printf '%s\n' \
        'No live odometry received. ROS settings are loaded, but the connection is unverified.' \
        "Check Netgear main Wi-Fi, the robot IP (${robot_ip}), and clearpath-discovery on the robot." \
        'Check laptop UFW: allow incoming UDP from the robot on the active Wi-Fi interface.' \
        'See platform/docs/HUSKY_ROS2_WIFI_SETUP.md for network and firewall troubleshooting.' >&2
    return 1
}

if _husky_connect_main; then
    unset -f _husky_connect_main
    return 0
else
    unset -f _husky_connect_main
    return 1
fi
