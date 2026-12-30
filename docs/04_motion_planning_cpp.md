# Lesson 04 — C++ Motion Planning with MoveIt 2

> **Branch:** `humble` | ROS 2 Humble Hawksbill

---

## Overview

This lesson covers MoveIt 2 motion planning via the **C++ MoveGroupInterface** API. C++ gives you:
- Lower latency
- Direct access to the MoveIt 2 internal APIs
- Better integration with `rclcpp` lifecycle nodes

## Setup & C++ Tasks Quick Reference

Make sure RViz is running:

```bash
# Terminal 1: Source environment and launch Panda in RViz
cd ~/panda_moveit_humble_ws
source /opt/ros/humble/setup.bash
source ~/panda_moveit_humble_ws/install/setup.bash
ros2 launch panda_moveit2_tutorials panda_demo.launch.py
```

Build and source in Terminal 2:

```bash
cd ~/panda_moveit_humble_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select panda_moveit2_cpp --symlink-install
source ~/panda_moveit_humble_ws/install/setup.bash
```

> **Note on ROS 2 Humble Parameters:** Upstream `moveit_resources_panda_moveit_config` sets `publish_robot_description_semantic: False` on `/move_group` by default in Humble. Each C++ example uses [`moveit_param_helper.hpp`](../src/panda_moveit2_cpp/include/panda_moveit2_cpp/moveit_param_helper.hpp) to pull `robot_description`, `robot_description_semantic`, and kinematics parameters from `/move_group` before starting, or you can launch via `ros2 launch panda_moveit2_tutorials run_tutorial.launch.py tutorial_package:=panda_moveit2_cpp tutorial_node:=<target>`.

### 📋 C++ Tasks Quick Reference

| Command | Task Description | Key C++ Classes Used |
|---|---|---|
| `ros2 run panda_moveit2_cpp basic_motion_planner_cpp` | Joint Target Planning | `MoveGroupInterface::setNamedTarget()`, `setJointValueTarget()` |
| `ros2 run panda_moveit2_cpp pose_planner_cpp` | Cartesian Pose Planning | `MoveGroupInterface::setPoseTarget()`, `geometry_msgs::msg::Pose` |
| `ros2 run panda_moveit2_cpp cartesian_planner_cpp` | Cartesian Waypoint Interpolation | `MoveGroupInterface::computeCartesianPath()` |
| `ros2 run panda_moveit2_cpp scene_manager_cpp` | Collision Objects in Scene | `PlanningSceneInterface::applyCollisionObject()` |

---

**File:** [`src/panda_moveit2_cpp/src/basic_motion_planner.cpp`](../src/panda_moveit2_cpp/src/basic_motion_planner.cpp)

```cpp
/**
 * basic_motion_planner.cpp
 * Lesson 04 — Basic joint-space motion planning in C++
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include "panda_moveit2_cpp/moveit_param_helper.hpp"
#include <cmath>
#include <thread>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("panda_cpp_planner");
static const std::string PLANNING_GROUP = "panda_arm";

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
        "panda_motion_planner_cpp",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
    );

    if (!panda_moveit2_cpp::loadMoveItParameters(node, LOGGER))
    {
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    auto spin_thread = std::thread([&executor]() { executor.spin(); });

    // ── Create MoveGroupInterface ─────────────────────────────────────
    moveit::planning_interface::MoveGroupInterface move_group(node, PLANNING_GROUP);

    move_group.setMaxVelocityScalingFactor(0.5);
    move_group.setMaxAccelerationScalingFactor(0.1);
    move_group.setPlanningTime(5.0);

    RCLCPP_INFO(LOGGER, "Planning frame: %s", move_group.getPlanningFrame().c_str());
    RCLCPP_INFO(LOGGER, "EEF link: %s", move_group.getEndEffectorLink().c_str());

    bool all_ok = true;

    // ── Plan to named state 'ready' ───────────────────────────────────
    move_group.setNamedTarget("ready");
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    bool success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
    RCLCPP_INFO(LOGGER, "Plan to 'ready': %s", success ? "SUCCESS" : "FAILED");
    if (success)
    {
        bool exec_ok = (move_group.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS);
        RCLCPP_INFO(LOGGER, "Execute 'ready': %s", exec_ok ? "SUCCESS" : "FAILED");
        all_ok = all_ok && exec_ok;
    }
    else
    {
        all_ok = false;
    }

    // ── Plan to custom joint values ───────────────────────────────────
    if (all_ok)
    {
        std::vector<double> joints = {
            0.0,
            -M_PI / 4.0,
            0.0,
            -M_PI / 2.0,
            0.0,
            M_PI / 3.0,
            M_PI / 4.0
        };
        move_group.setJointValueTarget(joints);
        success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
        RCLCPP_INFO(LOGGER, "Custom joint plan: %s", success ? "SUCCESS" : "FAILED");
        if (success)
        {
            bool exec_ok = (move_group.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS);
            RCLCPP_INFO(LOGGER, "Execute custom joint plan: %s", exec_ok ? "SUCCESS" : "FAILED");
            all_ok = all_ok && exec_ok;
        }
        else
        {
            all_ok = false;
        }
    }

    rclcpp::shutdown();
    spin_thread.join();
    return all_ok ? 0 : 1;
}
```

---

## Example 2: Cartesian Pose Goal (C++)

**File:** [`src/panda_moveit2_cpp/src/pose_planner.cpp`](../src/panda_moveit2_cpp/src/pose_planner.cpp)

```cpp
/**
 * pose_planner.cpp
 * Lesson 04 — Cartesian Pose Goal Planning in C++
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include "panda_moveit2_cpp/moveit_param_helper.hpp"
#include <geometry_msgs/msg/pose.hpp>
#include <thread>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("panda_pose_planner_cpp");
static const std::string PLANNING_GROUP = "panda_arm";

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
        "panda_pose_planner_cpp",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
    );

    if (!panda_moveit2_cpp::loadMoveItParameters(node, LOGGER))
    {
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    auto spin_thread = std::thread([&executor]() { executor.spin(); });

    moveit::planning_interface::MoveGroupInterface move_group(node, PLANNING_GROUP);

    move_group.setMaxVelocityScalingFactor(0.5);
    move_group.setMaxAccelerationScalingFactor(0.1);
    move_group.setPlanningTime(5.0);

    // Target Cartesian Pose
    geometry_msgs::msg::Pose target_pose;
    target_pose.position.x = 0.307;
    target_pose.position.y = 0.0;
    target_pose.position.z = 0.590;
    target_pose.orientation.x = 0.924;
    target_pose.orientation.y = -0.383;
    target_pose.orientation.z = 0.0;
    target_pose.orientation.w = 0.0;

    move_group.setPoseTarget(target_pose);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    bool success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

    RCLCPP_INFO(LOGGER, "Planning to target Cartesian pose: %s", success ? "SUCCESS" : "FAILED");

    bool exec_ok = false;
    if (success)
    {
        RCLCPP_INFO(LOGGER, "Executing planned trajectory...");
        exec_ok = (move_group.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS);
        RCLCPP_INFO(LOGGER, "Execution result: %s", exec_ok ? "SUCCESS" : "FAILED");
    }

    move_group.clearPoseTargets();
    rclcpp::shutdown();
    spin_thread.join();
    return (success && exec_ok) ? 0 : 1;
}
```

---

## Example 3: Cartesian Path in C++

**File:** [`src/panda_moveit2_cpp/src/cartesian_planner.cpp`](../src/panda_moveit2_cpp/src/cartesian_planner.cpp)

```cpp
/**
 * cartesian_planner.cpp
 * Lesson 04 — Cartesian Waypoint Path in C++
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include "panda_moveit2_cpp/moveit_param_helper.hpp"
#include <geometry_msgs/msg/pose.hpp>
#include <thread>
#include <vector>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("panda_cartesian_planner_cpp");
static const std::string PLANNING_GROUP = "panda_arm";

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
        "panda_cartesian_planner_cpp",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
    );

    if (!panda_moveit2_cpp::loadMoveItParameters(node, LOGGER))
    {
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    auto spin_thread = std::thread([&executor]() { executor.spin(); });

    moveit::planning_interface::MoveGroupInterface move_group(node, PLANNING_GROUP);

    if (!move_group.getCurrentState(5.0))
    {
        RCLCPP_ERROR(LOGGER, "Failed to receive current robot state within 5 seconds.");
        rclcpp::shutdown();
        spin_thread.join();
        return 1;
    }

    // Move to known 'ready' pose first so the Cartesian box lies cleanly inside workspace
    move_group.setNamedTarget("ready");
    moveit::planning_interface::MoveGroupInterface::Plan ready_plan;
    if (move_group.plan(ready_plan) == moveit::core::MoveItErrorCode::SUCCESS)
    {
        move_group.execute(ready_plan);
    }

    geometry_msgs::msg::Pose start_pose = move_group.getCurrentPose().pose;

    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.push_back(start_pose);

    // Waypoint 1: 15cm in X
    geometry_msgs::msg::Pose p1 = start_pose;
    p1.position.x += 0.15;
    waypoints.push_back(p1);

    // Waypoint 2: 10cm up in Z
    geometry_msgs::msg::Pose p2 = p1;
    p2.position.z += 0.10;
    waypoints.push_back(p2);

    // Waypoint 3: 15cm back in X
    geometry_msgs::msg::Pose p3 = p2;
    p3.position.x -= 0.15;
    waypoints.push_back(p3);

    moveit_msgs::msg::RobotTrajectory trajectory;
    const double eef_step = 0.01;        // 1cm step resolution
    const double jump_threshold = 0.0;   // 0 disables jump detection

    double fraction = move_group.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);

    RCLCPP_INFO(LOGGER, "Cartesian path computed: %.1f%% achievable", fraction * 100.0);

    bool exec_ok = false;
    if (fraction > 0.90)
    {
        moveit::planning_interface::MoveGroupInterface::Plan plan;
        plan.trajectory_ = trajectory;
        exec_ok = (move_group.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS);
        RCLCPP_INFO(LOGGER, "Cartesian trajectory execution: %s", exec_ok ? "SUCCESS" : "FAILED");
    }
    else
    {
        RCLCPP_WARN(LOGGER, "Path coverage too low (%.1f%%) to execute safely.", fraction * 100.0);
    }

    rclcpp::shutdown();
    spin_thread.join();
    return (fraction > 0.90 && exec_ok) ? 0 : 1;
}
```

---

## Example 4: Collision Objects in C++

**File:** [`src/panda_moveit2_cpp/src/scene_manager.cpp`](../src/panda_moveit2_cpp/src/scene_manager.cpp)

```cpp
/**
 * scene_manager.cpp
 * Lesson 04 — Collision Objects & Planning Scene in C++
 */

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include "panda_moveit2_cpp/moveit_param_helper.hpp"
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <thread>
#include <chrono>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("panda_scene_manager_cpp");
static const std::string PLANNING_GROUP = "panda_arm";

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
        "panda_scene_manager_cpp",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
    );

    if (!panda_moveit2_cpp::loadMoveItParameters(node, LOGGER))
    {
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    auto spin_thread = std::thread([&executor]() { executor.spin(); });

    moveit::planning_interface::MoveGroupInterface move_group(node, PLANNING_GROUP);
    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

    // ── Create and add a box obstacle ──────────────────────────────
    moveit_msgs::msg::CollisionObject collision_object;
    collision_object.header.frame_id = move_group.getPlanningFrame();
    collision_object.id = "obstacle_box";

    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions = {0.1, 0.4, 0.4};

    geometry_msgs::msg::Pose box_pose;
    box_pose.position.x = 0.4;
    box_pose.position.y = 0.0;
    box_pose.position.z = 0.2;
    box_pose.orientation.w = 1.0;

    collision_object.primitives.push_back(box);
    collision_object.primitive_poses.push_back(box_pose);
    collision_object.operation = moveit_msgs::msg::CollisionObject::ADD;

    planning_scene_interface.applyCollisionObject(collision_object);
    RCLCPP_INFO(LOGGER, "Collision box 'obstacle_box' published to planning scene.");

    // Allow time for RViz and move_group to ingest the scene update
    std::this_thread::sleep_for(std::chrono::seconds(2));

    // Plan around the obstacle to named pose 'extended'
    move_group.setNamedTarget("extended");
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    bool success = (move_group.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

    RCLCPP_INFO(LOGGER, "Planning around obstacle: %s", success ? "SUCCESS" : "FAILED");
    bool exec_ok = false;
    if (success)
    {
        exec_ok = (move_group.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS);
        RCLCPP_INFO(LOGGER, "Execution around obstacle: %s", exec_ok ? "SUCCESS" : "FAILED");
    }

    // Clean up obstacle from the planning scene
    std::this_thread::sleep_for(std::chrono::seconds(1));
    std::vector<std::string> object_ids = {"obstacle_box"};
    planning_scene_interface.removeCollisionObjects(object_ids);
    RCLCPP_INFO(LOGGER, "Removed obstacle from planning scene.");

    rclcpp::shutdown();
    spin_thread.join();
    return (success && exec_ok) ? 0 : 1;
}
```

---

## CMakeLists.txt for C++ Package

```cmake
cmake_minimum_required(VERSION 3.8)
project(panda_moveit2_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_visual_tools REQUIRED)
find_package(moveit_core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)

set(MOVEIT_DEPS
  rclcpp
  moveit_ros_planning_interface
  moveit_visual_tools
  moveit_core
  geometry_msgs
  moveit_msgs
  shape_msgs
)

# ── Executables ──────────────────────────────────────────────────────
add_executable(basic_motion_planner_cpp src/basic_motion_planner.cpp)
add_executable(pose_planner_cpp src/pose_planner.cpp)
add_executable(cartesian_planner_cpp src/cartesian_planner.cpp)
add_executable(scene_manager_cpp src/scene_manager.cpp)

set(CPP_TARGETS
  basic_motion_planner_cpp
  pose_planner_cpp
  cartesian_planner_cpp
  scene_manager_cpp
)

foreach(target_name ${CPP_TARGETS})
  ament_target_dependencies(${target_name} ${MOVEIT_DEPS})
  target_include_directories(${target_name} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
endforeach()

# ── Install ──────────────────────────────────────────────────────────
install(TARGETS
  ${CPP_TARGETS}
  DESTINATION lib/${PROJECT_NAME}
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/include")
  install(DIRECTORY include/
    DESTINATION include
  )
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
```

---

## Build & Run

```bash
cd ~/panda_moveit_humble_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select panda_moveit2_cpp --symlink-install
source ~/panda_moveit_humble_ws/install/setup.bash

# Run any example directly via ros2 run:
ros2 run panda_moveit2_cpp basic_motion_planner_cpp
ros2 run panda_moveit2_cpp pose_planner_cpp
ros2 run panda_moveit2_cpp cartesian_planner_cpp
ros2 run panda_moveit2_cpp scene_manager_cpp

# Or via run_tutorial.launch.py:
ros2 launch panda_moveit2_tutorials run_tutorial.launch.py tutorial_package:=panda_moveit2_cpp tutorial_node:=basic_motion_planner_cpp
```

---

## Python vs C++ Comparison

| Aspect | Python | C++ |
|--------|--------|-----|
| Ease of use | ✅ Easier | ❌ More verbose |
| Runtime performance | ❌ Slower startup | ✅ Faster |
| IDE support | ✅ Great | ✅ Great |
| MoveIt API completeness | ✅ Full bindings | ✅ Full native |
| Real-time control | ❌ Not suitable | ✅ Suitable |
| Rapid prototyping | ✅ Best | ❌ Slower iteration |

---

## Next Steps

👉 Proceed to [Lesson 05 — Constraints](05_constraints.md)
