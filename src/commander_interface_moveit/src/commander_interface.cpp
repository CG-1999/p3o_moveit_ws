#include <chrono>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <example_interfaces/msg/bool.hpp>
#include <example_interfaces/msg/float64_multi_array.hpp>
#include <robot_interfaces/msg/pose_command.hpp>

using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
using Bool = example_interfaces::msg::Bool;
using FloatArray = example_interfaces::msg::Float64MultiArray;
using PoseCmd = robot_interfaces::msg::PoseCommand;
using namespace std::placeholders;

class Commander
{
public:
    Commander(std::shared_ptr<rclcpp::Node> node)
    {
        node_ = node;
        arm_ = std::make_shared<MoveGroupInterface>(node_, "arm");
        arm_->setEndEffectorLink("tool_link");  // all poses refer to tool_link
        arm_->setMaxVelocityScalingFactor(1.0);
        arm_->setMaxAccelerationScalingFactor(1.0);
        arm_->setPlanningTime(10.0);
        gripper_ = std::make_shared<MoveGroupInterface>(node_, "gripper");

        open_gripper_sub_ = node_->create_subscription<Bool>(
            "open_gripper", 10, std::bind(&Commander::openGripperCallback, this, _1));

        joint_cmd_sub_ = node_->create_subscription<FloatArray>(
            "joint_command", 10, std::bind(&Commander::jointCmdCallback, this, _1));

        pose_cmd_sub_ = node_->create_subscription<PoseCmd>(
            "pose_command", 10, std::bind(&Commander::poseCmdCallback, this, _1));

        pick_cmd_sub_ = node_->create_subscription<PoseCmd>(
            "pick_command", 10, std::bind(&Commander::pickCmdCallback, this, _1));

        place_cmd_sub_ = node_->create_subscription<PoseCmd>(
            "place_command", 10, std::bind(&Commander::placeCmdCallback, this, _1));
    }

    bool goToNamedTarget(const std::string &name)
    {
        arm_->setStartStateToCurrentState();
        arm_->setNamedTarget(name);
        return planAndExecute(arm_);
    }

    bool goToJointTarget(const std::vector<double> &joints)
    {
        arm_->setStartStateToCurrentState();
        arm_->setJointValueTarget(joints);
        return planAndExecute(arm_);
    }

    bool goToPoseTarget(double x, double y, double z,
                        double roll, double pitch, double yaw, bool cartesian_path=false)
    {
        tf2::Quaternion q;
        q.setRPY(roll, pitch, yaw);
        q = q.normalize();

        geometry_msgs::msg::PoseStamped target_pose;
        target_pose.header.frame_id = "base_link";
        target_pose.pose.position.x = x;
        target_pose.pose.position.y = y;
        target_pose.pose.position.z = z;
        target_pose.pose.orientation.x = q.getX();
        target_pose.pose.orientation.y = q.getY();
        target_pose.pose.orientation.z = q.getZ();
        target_pose.pose.orientation.w = q.getW();

        arm_->setStartStateToCurrentState();

        if (!cartesian_path) {
            arm_->setPoseTarget(target_pose);
            return planAndExecute(arm_);
        }

        std::vector<geometry_msgs::msg::Pose> waypoints;
        waypoints.push_back(target_pose.pose);
        moveit_msgs::msg::RobotTrajectory trajectory;

        double fraction = arm_->computeCartesianPath(waypoints, 0.005, trajectory);

        if (fraction < 0.99) {
            RCLCPP_WARN(node_->get_logger(), "Cartesian path only %.0f%% complete", fraction * 100.0);
            return false;
        }
        return arm_->execute(trajectory) == moveit::core::MoveItErrorCode::SUCCESS;
    }

    bool openGripper()  { return moveGripper("gripper_open"); }
    bool closeGripper() { return moveGripper("gripper_closed"); }

    // Come in diagonally from above (30 degrees), then lift a little
    bool pick(double x, double y, double z, double roll, double pitch, double yaw)
    {
        RCLCPP_INFO(node_->get_logger(), "Pick at (%.3f, %.3f, %.3f)", x, y, z);

        if (!openGripper())
            return fail("open gripper");
        if (!approachStraight(x, y, z, roll, pitch, yaw))
            return fail("approach object");

        // attach before closing, so finger contact is allowed
        if (!arm_->attachObject("cube", "hand_link", touch_links_))
            return fail("attach cube");
        rclcpp::sleep_for(std::chrono::milliseconds(500));

        if (!closeGripper())
            RCLCPP_WARN(node_->get_logger(), "Gripper did not fully close (expected if holding object)");

        if (!goToPoseTarget(x, y, z + pick_lift_, roll, pitch, yaw, true))
            return fail("lift object");

        RCLCPP_INFO(node_->get_logger(), "Pick done");
        return true;
    }

    bool place(double x, double y, double z, double roll, double pitch, double yaw)
    {
        RCLCPP_INFO(node_->get_logger(), "Place at (%.3f, %.3f, %.3f)", x, y, z);

        if (!goToPoseTarget(x, y, z + place_lift_, roll, pitch, yaw, false))
            return fail("move above destination");
        if (!goToPoseTarget(x, y, z, roll, pitch, yaw, true))
            return fail("lower to destination");
        if (!openGripper())
            return fail("release object");

        arm_->detachObject("cube");
        rclcpp::sleep_for(std::chrono::milliseconds(500));

        if (!goToPoseTarget(x - approach_distance_, y, z + approach_rise_, roll, pitch, yaw, true))
            return fail("retreat");

        RCLCPP_INFO(node_->get_logger(), "Place done");
        return true;
    }


private:

    geometry_msgs::msg::Pose makePose(double x, double y, double z,
                                      double roll, double pitch, double yaw)
    {
        tf2::Quaternion q;
        q.setRPY(roll, pitch, yaw);
        geometry_msgs::msg::Pose pose;
        pose.position.x = x;
        pose.position.y = y;
        pose.position.z = z;
        pose.orientation.x = q.getX();
        pose.orientation.y = q.getY();
        pose.orientation.z = q.getZ();
        pose.orientation.w = q.getW();
        return pose;
    }

    // Plan to the pre-grasp pose AND the straight line from there before moving.
    // Different arm configurations reach the same pose, and some of them hit the
    // box on the way in, so try again until the whole motion works.
    bool approachStraight(double x, double y, double z,
                          double roll, double pitch, double yaw)
    {
        const auto pre = makePose(x - approach_distance_, y, z + approach_rise_, roll, pitch, yaw);
        const auto goal = makePose(x, y, z, roll, pitch, yaw);

        for (int attempt = 1; attempt <= 15; ++attempt) {
            arm_->setStartStateToCurrentState();
            arm_->setPoseTarget(pre);
            MoveGroupInterface::Plan to_pre;
            if (arm_->plan(to_pre) != moveit::core::MoveItErrorCode::SUCCESS)
                continue;

            // start the straight line where the first plan ends
            const auto &joints = to_pre.trajectory.joint_trajectory;
            moveit::core::RobotState end(arm_->getRobotModel());
            end.setToDefaultValues();  // gripper at 0 = open
            end.setVariablePositions(joints.joint_names, joints.points.back().positions);
            end.update();
            arm_->setStartState(end);

            moveit_msgs::msg::RobotTrajectory line;
            double fraction = arm_->computeCartesianPath({goal}, 0.005, line);
            if (fraction < 0.99) {
                RCLCPP_WARN(node_->get_logger(), "Attempt %d: straight line only %.0f%%, replanning",
                            attempt, fraction * 100.0);
                continue;
            }

            return arm_->execute(to_pre) == moveit::core::MoveItErrorCode::SUCCESS &&
                   arm_->execute(line) == moveit::core::MoveItErrorCode::SUCCESS;
        }
        return false;
    }

    bool moveGripper(const std::string &target)
    {
        gripper_->setStartStateToCurrentState();
        if (!gripper_->setNamedTarget(target)) {
            RCLCPP_ERROR(node_->get_logger(), "No gripper pose named '%s' in the SRDF", target.c_str());
            return false;
        }
        return planAndExecute(gripper_);
    }

    bool planAndExecute(const std::shared_ptr<MoveGroupInterface> &interface)
    {
        for (int attempt = 1; attempt <= 5; ++attempt) {
            MoveGroupInterface::Plan plan;
            if (interface->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS)
                return interface->execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
            RCLCPP_WARN(node_->get_logger(), "Planning attempt %d failed", attempt);
        }
        return false;
    }

    bool fail(const std::string &step)
    {
        RCLCPP_ERROR(node_->get_logger(), "Sequence aborted: failed to %s", step.c_str());
        return false;
    }

    void openGripperCallback(const Bool &msg)
    {
        if (msg.data) {
            openGripper();
        }
        else {
            closeGripper();
        }
    }

    void jointCmdCallback(const FloatArray &msg)
    {
        if (msg.data.size() == 6) {
            goToJointTarget(msg.data);
        }
    }

    void poseCmdCallback(const PoseCmd &msg)
    {
        goToPoseTarget(msg.x, msg.y, msg.z, msg.roll, msg.pitch, msg.yaw, msg.cartesian_path);
    }

    void pickCmdCallback(const PoseCmd &msg)
    {
        pick(msg.x, msg.y, msg.z, msg.roll, msg.pitch, msg.yaw);
    }

    void placeCmdCallback(const PoseCmd &msg)
    {
        place(msg.x, msg.y, msg.z, msg.roll, msg.pitch, msg.yaw);
    }

    const double approach_distance_ = 0.087; // metres back along x
    const double approach_rise_ = 0.025;      // metres up, gives a 30 degree approach
    const double pick_lift_ = 0.03;          // metres
    const double place_lift_ = 0.02;
    const std::vector<std::string> touch_links_ = {
        "hand_link",
        "gripper_left_finger_link", "gripper_left_finger_tip_link",
        "gripper_right_finger_link", "gripper_right_finger_tip_link"};

    std::shared_ptr<rclcpp::Node> node_;
    std::shared_ptr<MoveGroupInterface> arm_;
    std::shared_ptr<MoveGroupInterface> gripper_;

    rclcpp::Subscription<Bool>::SharedPtr open_gripper_sub_;
    rclcpp::Subscription<FloatArray>::SharedPtr joint_cmd_sub_;
    rclcpp::Subscription<PoseCmd>::SharedPtr pose_cmd_sub_;
    rclcpp::Subscription<PoseCmd>::SharedPtr pick_cmd_sub_;
    rclcpp::Subscription<PoseCmd>::SharedPtr place_cmd_sub_;
};


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("commander");
    auto commander = Commander(node);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}