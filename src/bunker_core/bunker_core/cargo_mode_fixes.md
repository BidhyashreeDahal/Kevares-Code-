# Cargo Mode and Migration Fixes

## 1. Workspace Path Correction
**Files Modified:**
- `discord_status_test_node.py`
- `discord_zigzag_test_node.py`

**Issue:** The Discord bot scripts were still pointing to the old workspace `abd_ws_2` for saving perimeter and path data. This caused a "silent success" bug in lawn mode (where waypoints were saved to the new workspace but the bot checked the old one), and outright failures in cargo mode path validation.
**Fix:** Updated `self.WORKSPACE_DIR`, `self.perimeter_dir`, and `self.path_dir` to point to `/home/user/bunker_ws` and `src/bunker_core/bunker_core/`.

## 2. Launch File Node Activation
**Files Modified:**
- `start_robot_launch.py`

**Issue:** Cargo mode navigation was not working because the node responsible for it was commented out in the launch file.
**Fix:** Uncommented `cargohauling_navigation_node` in `start_robot_launch.py` so it boots up alongside the other robot controllers.

## 3. Decoupling Lawn and Cargo Navigation Signals
**Files Modified:**
- `cargohauling_navigation_node.py`
- `discord_status_test_node.py`
- `discord_zigzag_test_node.py`

**Issue:** Both the Lawn navigation node (`stanlynavigation_node.py`) and the Cargo navigation node (`cargohauling_navigation_node.py`) were listening to the exact same ROS2 topic (`/stanley_start_cmd`) to begin navigation. If both nodes accidentally had waypoints loaded, they would fight over the `/movement_commands` topic and cause the robot to oscillate wildly.
**Fix:** 
- Created a separate ROS2 publisher in the Discord scripts: `/cargo_start_cmd`.
- Updated the `!cargo_nav` and `!cargo_stop` commands to publish to `/cargo_start_cmd`.
- Updated `cargohauling_navigation_node.py` to listen only to `/cargo_start_cmd`.
- Now, Lawn and Cargo modes are completely isolated and cannot trigger each other's navigation loops.
