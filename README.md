# bamboo_bot

Autonomous Clearpath Husky A200 for navigating to and inspecting bamboo culms in a commercial *D. asper* planting (Frostproof, FL). Platform: ROS 2 Jazzy, Ubuntu 24.04 / DGX OS 7.

## Repository layout
| Folder | Contents |
|---|---|
| [`simulation/`](simulation/README.md) | Procedural bamboo grove generator (USD) and the Isaac Sim 6.2 environment the robot is tuned against |
| *(coming)* | Physical robot software: ROS 2 packages, sensor drivers, localization, planning, mission |

The sim and the robot share one repo so that the ROS 2 packages and parameters tuned in simulation are the same ones deployed on the robot.
