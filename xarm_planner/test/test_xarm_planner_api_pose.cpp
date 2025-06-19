/* Copyright 2021 UFACTORY Inc. All Rights Reserved.
 *
 * Software License Agreement (BSD License)
 *
 * Author: Vinman <vinman.cub@gmail.com>
 ============================================================================*/
 
#include "xarm_planner/xarm_planner.h"

void exit_sig_handler(int signum)
{
    fprintf(stderr, "[test_xarm_planner_api_pose] Ctrl-C caught, exit process...\n");
    exit(-1);
}



int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);
    std::shared_ptr<rclcpp::Node> node = rclcpp::Node::make_shared("test_xarm_planner_api_pose", node_options);
    RCLCPP_INFO(node->get_logger(), "test_xarm_planner_api_pose start");

    // Define the print_pose lambda AFTER node is created
    auto print_pose = [&node](const std::string& name, const geometry_msgs::msg::Pose& pose) {
        RCLCPP_INFO(node->get_logger(),
            "%s -> Position(x: %.3f, y: %.3f, z: %.3f), Orientation(x: %.3f, y: %.3f, z: %.3f, w: %.3f)",
            name.c_str(),
            pose.position.x, pose.position.y, pose.position.z,
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
    };

    signal(SIGINT, exit_sig_handler);

    int dof;
    node->get_parameter_or("dof", dof, 7);
    std::string robot_type;
    node->get_parameter_or("robot_type", robot_type, std::string("xarm"));
    std::string group_name = robot_type;
    if (robot_type == "xarm" || robot_type == "lite")
        group_name = robot_type + std::to_string(dof);
    std::string prefix;
    node->get_parameter_or("prefix", prefix, std::string(""));
    if (prefix != "") {
        group_name = prefix + group_name;
    }

    RCLCPP_INFO(node->get_logger(), "namespace: %s, group_name: %s", node->get_namespace(), group_name.c_str());

    xarm_planner::XArmPlanner planner(node, group_name);

    // Pose definitions...

    geometry_msgs::msg::Pose driving_pose;
    driving_pose.position.x = 0.369;
	driving_pose.position.y = 0.181;
	driving_pose.position.z = 0.912;
	driving_pose.orientation.x = -0.052;
	driving_pose.orientation.y = 0.704;
	driving_pose.orientation.z = 0.030;
	driving_pose.orientation.w = 0.708;

    geometry_msgs::msg::Pose take_pose;
    take_pose.position.x = 0.0;
	take_pose.position.y = 0.25;
	take_pose.position.z = 0.5;
	take_pose.orientation.x = 1;
	take_pose.orientation.y = 0;
	take_pose.orientation.z = 0;
	take_pose.orientation.w = 0;

    geometry_msgs::msg::Pose cut_pose1;
    cut_pose1.position.x = 0.25;
	cut_pose1.position.y = 0.0;
	cut_pose1.position.z = 0.5;
	cut_pose1.orientation.x = 1;
	cut_pose1.orientation.y = 0;
	cut_pose1.orientation.z = 0;
	cut_pose1.orientation.w = 0;

    geometry_msgs::msg::Pose cut_pose2;
    cut_pose2.position.x = 0.25;
	cut_pose2.position.y = 0.25;
	cut_pose2.position.z = 0.5;
	cut_pose2.orientation.x = 1;
	cut_pose2.orientation.y = 0;
	cut_pose2.orientation.z = 0;
	cut_pose2.orientation.w = 0;

    geometry_msgs::msg::Pose laying_pose;
    laying_pose.position.x = 0.0;
	laying_pose.position.y = 0.5;
	laying_pose.position.z = 0.19;
	laying_pose.orientation.x = 1;
	laying_pose.orientation.y = 0;
	laying_pose.orientation.z = 0;
	laying_pose.orientation.w = 0;


    geometry_msgs::msg::Pose inspection_pose;
    inspection_pose.position.x = 0.0;
	inspection_pose.position.y = 0.5;
	inspection_pose.position.z = 0.5;
	inspection_pose.orientation.x = 1;
	inspection_pose.orientation.y = 0;
	inspection_pose.orientation.z = 0;
	inspection_pose.orientation.w = 0;



    while (rclcpp::ok())
    {
        print_pose("Take Pose", take_pose);
        planner.planPoseTarget(take_pose);
        planner.executePath();

        print_pose("Cut Pose 1", cut_pose1);
        planner.planPoseTarget(cut_pose1);
        planner.executePath();

        print_pose("Laying Pose", laying_pose);
        planner.planPoseTarget(laying_pose);
        planner.executePath();
        rclcpp::sleep_for(std::chrono::seconds(1));

        print_pose("Inspection Pose", inspection_pose);
        planner.planPoseTarget(inspection_pose);
        planner.executePath();
        //rclcpp::sleep_for(std::chrono::seconds(1));

        //print_pose("Driving Pose", driving_pose);
        //planner.planPoseTarget(driving_pose);
        //planner.executePath();
        //rclcpp::sleep_for(std::chrono::seconds(1));
    }

    RCLCPP_INFO(node->get_logger(), "test_xarm_planner_api_pose over");
    return 0;
}


