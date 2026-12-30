# Lesson 06 — Pick & Place Pipeline

> **Branch:** `humble` | ROS 2 Humble Hawksbill

---

## Launch & Execute Pick & Place

### Option A — Single Command (Starts Demo + Waits for Controllers + Runs Pick & Place)

```bash
cd ~/panda_moveit_humble_ws
source /opt/ros/humble/setup.bash
source ~/panda_moveit_humble_ws/install/setup.bash
ros2 launch panda_moveit2_tutorials pick_and_place.launch.py
```

### Option B — Two Terminals (Keep RViz Open Across Multiple Runs)

```bash
# Terminal 1: Start Panda MoveIt demo
cd ~/panda_moveit_humble_ws
source /opt/ros/humble/setup.bash
source ~/panda_moveit_humble_ws/install/setup.bash
ros2 launch panda_moveit2_tutorials panda_demo.launch.py
```

```bash
# Terminal 2: Run Pick & Place
cd ~/panda_moveit_humble_ws
source /opt/ros/humble/setup.bash
source ~/panda_moveit_humble_ws/install/setup.bash
ros2 launch panda_moveit2_tutorials pick_and_place.launch.py start_demo:=false
```

### Sideways Joint Control (Code + Direct Controller CLI)

To swing the Panda arm sideways via `panda_joint1` (`[-2.8973, +2.8973] rad`), either launch [`sideways_joint_control.py`](../src/panda_moveit2_tutorials/panda_moveit2_tutorials/sideways_joint_control.py):

```bash
cd ~/panda_moveit_humble_ws
source /opt/ros/humble/setup.bash
source ~/panda_moveit_humble_ws/install/setup.bash

# Sweep LEFT (+45 deg) -> RIGHT (-45 deg) -> CENTER (0 deg) against running demo:
ros2 launch panda_moveit2_tutorials sideways_joint_control.launch.py start_demo:=false direction:=sweep angle_rad:=0.7854

# Or single direction via CLI flags:
ros2 run panda_moveit2_tutorials sideways_joint_control --direction left --angle 0.7854
ros2 run panda_moveit2_tutorials sideways_joint_control --direction right --angle 0.7854
```

Or send direct joint-trajectory / gripper goals to `ros2_control`:

```bash
source /opt/ros/humble/setup.bash
source ~/panda_moveit_humble_ws/install/setup.bash

# Sideways LEFT (+0.7854 rad)
ros2 action send_goal /panda_arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{
  trajectory: {
    joint_names: [panda_joint1, panda_joint2, panda_joint3, panda_joint4, panda_joint5, panda_joint6, panda_joint7],
    points: [
      {positions: [0.7854, -0.7854, 0.0, -2.3562, 0.0, 1.5708, 0.7854], time_from_start: {sec: 2, nanosec: 0}}
    ]
  }
}"

# Sideways RIGHT (-0.7854 rad)
ros2 action send_goal /panda_arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{
  trajectory: {
    joint_names: [panda_joint1, panda_joint2, panda_joint3, panda_joint4, panda_joint5, panda_joint6, panda_joint7],
    points: [
      {positions: [-0.7854, -0.7854, 0.0, -2.3562, 0.0, 1.5708, 0.7854], time_from_start: {sec: 3, nanosec: 0}}
    ]
  }
}"

# Return CENTER (0.0 rad)
ros2 action send_goal /panda_arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{
  trajectory: {
    joint_names: [panda_joint1, panda_joint2, panda_joint3, panda_joint4, panda_joint5, panda_joint6, panda_joint7],
    points: [
      {positions: [0.0, -0.7854, 0.0, -2.3562, 0.0, 1.5708, 0.7854], time_from_start: {sec: 2, nanosec: 0}}
    ]
  }
}"

# Gripper Open (0.035 m) and Close (0.0 m)
ros2 action send_goal /panda_hand_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.035, max_effort: 10.0}}"
ros2 action send_goal /panda_hand_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.0, max_effort: 10.0}}"
```

---

## Overview

A complete pick and place task consists of 8 stages:

```mermaid
flowchart TD
    A["1️⃣ Move to Pre-Grasp\n(above object)"]
    B["2️⃣ Open Gripper"]
    C["3️⃣ Approach Object\n(move down to grasp pose)"]
    D["4️⃣ Close Gripper\n(grasp object)"]
    E["5️⃣ Lift Object\n(move up with object)"]
    F["6️⃣ Move to Pre-Place\n(above drop zone)"]
    G["7️⃣ Place Object\n(move down to place pose)"]
    H["8️⃣ Open Gripper\n(release object)"]
    I["9️⃣ Retreat\n(move away from object)"]

    A --> B --> C --> D --> E --> F --> G --> H --> I
```

---

## Scene Setup

First, add a table surface and a target object:

```python
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

def add_scene_objects(planning_scene_monitor):
    """Add table and cylindrical object to the planning scene."""
    
    with planning_scene_monitor.read_write() as scene:
        
        # ─── Table surface ──────────────────────────────────────
        table = CollisionObject()
        table.header.frame_id = "panda_link0"
        table.id = "table"
        
        table_shape = SolidPrimitive()
        table_shape.type = SolidPrimitive.BOX
        table_shape.dimensions = [0.6, 1.0, 0.05]  # 60cm x 100cm x 5cm
        
        table_pose = Pose()
        table_pose.position.x = 0.4
        table_pose.position.y = 0.0
        table_pose.position.z = -0.025   # surface at z=0
        table_pose.orientation.w = 1.0
        
        table.primitives = [table_shape]
        table.primitive_poses = [table_pose]
        table.operation = CollisionObject.ADD
        
        # ─── Target cylinder ────────────────────────────────────
        cylinder = CollisionObject()
        cylinder.header.frame_id = "panda_link0"
        cylinder.id = "target_cylinder"
        
        cyl_shape = SolidPrimitive()
        cyl_shape.type = SolidPrimitive.CYLINDER
        cyl_shape.dimensions = [0.12, 0.025]  # height=12cm, radius=2.5cm
        
        cyl_pose = Pose()
        cyl_pose.position.x = 0.4
        cyl_pose.position.y = 0.1
        cyl_pose.position.z = 0.06    # sits on table
        cyl_pose.orientation.w = 1.0
        
        cylinder.primitives = [cyl_shape]
        cylinder.primitive_poses = [cyl_pose]
        cylinder.operation = CollisionObject.ADD
        
        scene.apply_collision_object(table)
        scene.apply_collision_object(cylinder)
        scene.current_state.update()
    
    print("[INFO] Scene objects added: table, target_cylinder")
```

---

## Full Pick & Place Python Implementation

**File:** [`src/panda_moveit2_tutorials/panda_moveit2_tutorials/pick_and_place.py`](../src/panda_moveit2_tutorials/panda_moveit2_tutorials/pick_and_place.py)

```python
#!/usr/bin/env python3
"""
Lesson 06 — Pick and Place Pipeline
Full pick-and-place with the Panda arm and gripper.
"""

import rclpy
import time
import math
from moveit.planning import MoveItPy
from geometry_msgs.msg import PoseStamped


class PandaPickPlace:
    """Pick and place pipeline for the Franka Panda."""

    OBJECT_X = 0.40
    OBJECT_Y = 0.10
    OBJECT_Z = 0.06   # object center height
    
    PLACE_X = 0.40
    PLACE_Y = -0.20
    PLACE_Z = 0.06
    
    APPROACH_DISTANCE = 0.12  # 12cm above grasp point

    def __init__(self):
        self.moveit = MoveItPy(node_name="pick_and_place_node")
        self.arm = self.moveit.get_planning_component("panda_arm")
        self.gripper = self.moveit.get_planning_component("hand")
        print("[INFO] PandaPickPlace ready.")

    def _move_to_pose(self, x, y, z, qx=1.0, qy=0.0, qz=0.0, qw=0.0) -> bool:
        """Move end-effector to a Cartesian pose."""
        target = PoseStamped()
        target.header.frame_id = "panda_link0"
        target.pose.position.x = x
        target.pose.position.y = y
        target.pose.position.z = z
        target.pose.orientation.x = qx
        target.pose.orientation.y = qy
        target.pose.orientation.z = qz
        target.pose.orientation.w = qw

        self.arm.set_start_state_to_current_state()
        self.arm.set_goal_state(
            pose_stamped_msg=target,
            pose_link="panda_link8"
        )
        result = self.arm.plan()
        if result:
            self.moveit.execute("panda_arm", result.trajectory)
            time.sleep(0.5)
            return True
        print("[WARN] Arm planning failed!")
        return False

    def open_gripper(self):
        """Open the Panda gripper fully."""
        self.gripper.set_start_state_to_current_state()
        self.gripper.set_goal_state(configuration_name="open")
        result = self.gripper.plan()
        if result:
            self.moveit.execute("hand", result.trajectory)
            time.sleep(0.8)

    def close_gripper(self):
        """Close the Panda gripper to grasp."""
        self.gripper.set_start_state_to_current_state()
        self.gripper.set_goal_state(configuration_name="close")
        result = self.gripper.plan()
        if result:
            self.moveit.execute("hand", result.trajectory)
            time.sleep(0.8)

    def pick(self) -> bool:
        """Execute the pick sequence."""
        print("\n=== PICK SEQUENCE ===")
        
        # 1. Move to pre-grasp (above object)
        print("[1/5] Moving to pre-grasp position...")
        if not self._move_to_pose(
            self.OBJECT_X, self.OBJECT_Y,
            self.OBJECT_Z + self.APPROACH_DISTANCE
        ):
            return False
        
        # 2. Open gripper
        print("[2/5] Opening gripper...")
        self.open_gripper()
        
        # 3. Approach (move down to grasp)
        print("[3/5] Approaching object...")
        if not self._move_to_pose(
            self.OBJECT_X, self.OBJECT_Y,
            self.OBJECT_Z
        ):
            return False
        
        # 4. Close gripper (grasp)
        print("[4/5] Closing gripper (grasping)...")
        self.close_gripper()
        
        # 5. Lift object
        print("[5/5] Lifting object...")
        if not self._move_to_pose(
            self.OBJECT_X, self.OBJECT_Y,
            self.OBJECT_Z + self.APPROACH_DISTANCE + 0.05
        ):
            return False
        
        print("[INFO] Pick complete ✅")
        return True

    def place(self) -> bool:
        """Execute the place sequence."""
        print("\n=== PLACE SEQUENCE ===")
        
        # 6. Move to pre-place (above drop zone)
        print("[1/4] Moving to pre-place position...")
        if not self._move_to_pose(
            self.PLACE_X, self.PLACE_Y,
            self.PLACE_Z + self.APPROACH_DISTANCE
        ):
            return False
        
        # 7. Lower to place pose
        print("[2/4] Lowering to place position...")
        if not self._move_to_pose(
            self.PLACE_X, self.PLACE_Y,
            self.PLACE_Z
        ):
            return False
        
        # 8. Open gripper (release)
        print("[3/4] Opening gripper (releasing)...")
        self.open_gripper()
        
        # 9. Retreat
        print("[4/4] Retreating...")
        if not self._move_to_pose(
            self.PLACE_X, self.PLACE_Y,
            self.PLACE_Z + self.APPROACH_DISTANCE
        ):
            return False
        
        print("[INFO] Place complete ✅")
        return True

    def home(self):
        """Return to ready position."""
        self.arm.set_start_state_to_current_state()
        self.arm.set_goal_state(configuration_name="ready")
        result = self.arm.plan()
        if result:
            self.moveit.execute("panda_arm", result.trajectory)


def main():
    rclpy.init()
    
    robot = PandaPickPlace()
    
    # Go home first
    print("[INFO] Moving to home position...")
    robot.home()
    time.sleep(1.0)
    
    # Execute pick and place
    if robot.pick():
        if robot.place():
            print("\n🎉 Pick and Place COMPLETE!")
        else:
            print("\n❌ Place failed!")
    else:
        print("\n❌ Pick failed!")
    
    # Return home
    robot.home()
    
    rclpy.shutdown()


if __name__ == "__main__":
    main()
```

---

## Attaching & Detaching Objects (Kinematic Collision Model)

In MoveIt 2 simulation, attach the object to `panda_hand` using `AttachedCollisionObject` with `touch_links` so MoveIt's Allowed Collision Matrix (ACM) permits the gripper fingers to close around the cylinder without FCL collision aborts (note: see the full [`pick_and_place.py`](../src/panda_moveit2_tutorials/panda_moveit2_tutorials/pick_and_place.py) script for complete details; this kinematic attachment does not simulate physical grasp forces):

```python
from moveit_msgs.msg import CollisionObject, AttachedCollisionObject

# Attach cylinder to panda_hand in PlanningScene
att = AttachedCollisionObject()
att.link_name = "panda_hand"
att.object.header.frame_id = "panda_hand"
att.object.id = "target_can"
att.touch_links = ["panda_leftfinger", "panda_rightfinger", "panda_hand"]
att.object.operation = CollisionObject.ADD

with planning_scene_monitor.read_write() as scene:
    scene.process_attached_collision_object(att)

# After releasing — detach the object
att.object.operation = CollisionObject.REMOVE
with planning_scene_monitor.read_write() as scene:
    scene.process_attached_collision_object(att)
```

---

## Exercise 06-A: Multi-Object Sort

**Goal:** Extend the pick & place pipeline to:
1. Pick 3 red cylinders from position `(0.4, -0.1, 0.06)`, `(0.4, 0.0, 0.06)`, `(0.4, 0.1, 0.06)`
2. Place them all at `(0.5, -0.2, 0.06)`, `(0.5, 0.0, 0.06)`, `(0.5, 0.2, 0.06)`

---

## Next Steps

👉 Proceed to [Lesson 07 — Custom Planners](07_custom_planners.md)
