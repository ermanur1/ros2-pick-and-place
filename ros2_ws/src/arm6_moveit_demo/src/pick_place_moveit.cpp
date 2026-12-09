// pick_place_moveit.cpp  -  Version B: the SAME pick and place, planned by MoveIt.
//
// Compare with arm6_pick_place/pick_place_own_ik.py (Version A, our own math):
//   * IK is solved by MoveIt's KDL plugin (numerical) instead of our closed form
//   * free moves are planned by OMPL (collision-free, random sampling)
//   * straight-line moves use computeCartesianPath (like our linear_segment)
//   * MoveIt knows about the stands and the cube (planning scene) and avoids them
//
// Run (simulation + MoveIt must already be running):
//   ros2 launch arm6_moveit_demo pick_place_moveit.launch.py

#include <rclcpp/rclcpp.hpp>
#include <thread>

#if __has_include(<moveit/move_group_interface/move_group_interface.hpp>)
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#else
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#endif

#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>

using moveit::planning_interface::MoveGroupInterface;
using moveit::planning_interface::PlanningSceneInterface;

// ---- the task (same numbers as arm_model.py) ----
constexpr double PICK_X = 0.30, PICK_Y = -0.15;
constexpr double PLACE_X = 0.30, PLACE_Y = 0.15;
constexpr double STAND_H = 0.10, CUBE = 0.04;
constexpr double GRASP_Z = STAND_H + 0.035;   // finger tips 5 mm above the stand
constexpr double APPROACH = 0.10;

// Gripper pointing down, same orientation as the home pose (180 deg about y)
geometry_msgs::msg::Pose down_pose(double x, double y, double z)
{
  geometry_msgs::msg::Pose p;
  p.position.x = x;
  p.position.y = y;
  p.position.z = z;
  p.orientation.x = 0.0;
  p.orientation.y = 1.0;
  p.orientation.z = 0.0;
  p.orientation.w = 0.0;
  return p;
}

moveit_msgs::msg::CollisionObject box(const std::string& id, double x, double y, double z,
                                      double sx, double sy, double sz)
{
  moveit_msgs::msg::CollisionObject obj;
  obj.header.frame_id = "world";
  obj.id = id;
  shape_msgs::msg::SolidPrimitive prim;
  prim.type = prim.BOX;
  prim.dimensions = {sx, sy, sz};
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  pose.orientation.w = 1.0;
  obj.primitives.push_back(prim);
  obj.primitive_poses.push_back(pose);
  obj.operation = obj.ADD;
  return obj;
}

class PickPlace
{
public:
  explicit PickPlace(const rclcpp::Node::SharedPtr& node)
    : node_(node), log_(node->get_logger()), arm_(node, "arm"), gripper_(node, "gripper")
  {
    arm_.setEndEffectorLink("tcp");
    arm_.setPoseReferenceFrame("world");
    arm_.setPlanningTime(5.0);
    arm_.setNumPlanningAttempts(5);
    arm_.setMaxVelocityScalingFactor(0.3);
    arm_.setMaxAccelerationScalingFactor(0.3);
  }

  bool run()
  {
    add_scene();
    return step("home", named(arm_, "home")) &&
           step("open gripper", named(gripper_, "open")) &&
           step("above pick (OMPL)", to_pose(down_pose(PICK_X, PICK_Y, GRASP_Z + APPROACH))) &&
           step("down to cube (line)", line(down_pose(PICK_X, PICK_Y, GRASP_Z), true)) &&
           step("attach cube", attach()) &&
           step("close gripper", fingers(0.012)) &&
           step("lift (line)", line(down_pose(PICK_X, PICK_Y, GRASP_Z + APPROACH), false)) &&
           step("carry (line)", line(down_pose(PLACE_X, PLACE_Y, GRASP_Z + APPROACH), true)) &&
           step("lower (line)", line(down_pose(PLACE_X, PLACE_Y, GRASP_Z + 0.002), false)) &&
           step("open gripper", named(gripper_, "open")) &&
           step("detach cube", detach()) &&
           step("retreat (line)", line(down_pose(PLACE_X, PLACE_Y, GRASP_Z + APPROACH), true)) &&
           step("home", named(arm_, "home"));
  }

private:
  bool step(const std::string& name, bool ok)
  {
    RCLCPP_INFO(log_, "%-22s %s", name.c_str(), ok ? "OK" : "FAILED");
    return ok;
  }

  void add_scene()
  {
    scene_.applyCollisionObjects({
        box("pick_stand", PICK_X, PICK_Y, STAND_H / 2, 0.08, 0.08, STAND_H),
        box("place_stand", PLACE_X, PLACE_Y, STAND_H / 2, 0.08, 0.08, STAND_H),
        box("cube", PICK_X, PICK_Y, STAND_H + CUBE / 2, CUBE, CUBE, CUBE),
    });
  }

  bool plan_and_execute(MoveGroupInterface& g)
  {
    MoveGroupInterface::Plan plan;
    if (g.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS)
      return false;
    return g.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
  }

  bool named(MoveGroupInterface& g, const std::string& target)
  {
    g.setStartStateToCurrentState();
    g.setNamedTarget(target);
    return plan_and_execute(g);
  }

  bool fingers(double opening)
  {
    gripper_.setStartStateToCurrentState();
    gripper_.setJointValueTarget(std::vector<double>{opening, opening});
    return plan_and_execute(gripper_);
  }

  bool to_pose(const geometry_msgs::msg::Pose& p)
  {
    arm_.setStartStateToCurrentState();
    arm_.setPoseTarget(p, "tcp");
    return plan_and_execute(arm_);
  }

  // Straight line from the current pose to p.
  // avoid_collisions = false only for the short moves where the cube touches a stand.
  bool line(const geometry_msgs::msg::Pose& p, bool avoid_collisions)
  {
    arm_.setStartStateToCurrentState();
    moveit_msgs::msg::RobotTrajectory traj;
    const double eef_step = 0.005;     // one IK point every 5 mm
    const double jump_threshold = 0.0;  // 0 = no joint-jump check
    double fraction = arm_.computeCartesianPath({ p }, eef_step, jump_threshold, traj, avoid_collisions);
    RCLCPP_INFO(log_, "  cartesian path: %.0f %% of the line was solved", fraction * 100.0);
    if (fraction < 0.99)
      return false;
    return arm_.execute(traj) == moveit::core::MoveItErrorCode::SUCCESS;
  }

  bool attach()
  {
    // The fingers and the palm may touch the cube once it is attached
    return arm_.attachObject("cube", "gripper_base", { "gripper_base", "left_finger", "right_finger" });
  }

  bool detach()
  {
    return arm_.detachObject("cube");
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger log_;
  MoveGroupInterface arm_;
  MoveGroupInterface gripper_;
  PlanningSceneInterface scene_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared(
      "pick_place_moveit", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  // MoveGroupInterface needs the node to be spinning in the background
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::thread spinner([&exec]() { exec.spin(); });

  {
    PickPlace task(node);
    bool ok = task.run();
    RCLCPP_INFO(node->get_logger(), ok ? "Pick and place finished!" : "Pick and place stopped (see FAILED above)");
  }

  exec.cancel();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
