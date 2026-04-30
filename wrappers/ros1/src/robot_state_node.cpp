#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float64MultiArray.h>

#include "robot_state/pipeline_manager.hpp"
#include "robot_state/analyzer_factory.hpp"
#include "robot_state/analyzers/slip_analyzer.hpp"
#include "robot_state/analyzers/command_deviation_analyzer.hpp"

#include <Eigen/Core>

// ---- Factory registration ----
static AnalyzerRegistrar reg_slip("SlipAnalyzer", [](const auto& p) {
    return std::make_unique<SlipAnalyzer>(p.count("epsilon") ? p.at("epsilon") : 1e-3);
});
static AnalyzerRegistrar reg_cmd("CommandDeviationAnalyzer", [](const auto& p) {
    return std::make_unique<CommandDeviationAnalyzer>(p.count("epsilon") ? p.at("epsilon") : 1e-3);
});

// ---- Node ----
class RobotStateNode {
public:
    RobotStateNode(ros::NodeHandle& nh, ros::NodeHandle& pnh) {
        // Parameters
        double wheel_radius;
        pnh.param<double>("wheel_radius", wheel_radius, 0.1);
        pool_.set("wheel_radius", wheel_radius);

        pnh.param("wheel_joint_names", wheel_joint_names_, std::vector<std::string>{});

        std::string config_path;
        pnh.param<std::string>("pipeline_config", config_path, "pipeline.yaml");
        pipeline_.loadFromYaml(config_path);

        ROS_INFO("Execution order:");
        for (const auto* a : pipeline_.executionOrder())
            ROS_INFO("  %s", a->name().c_str());

        // Subscribers
        sub_odom_  = nh.subscribe("odom",        10, &RobotStateNode::odomCallback,  this);
        sub_cmd_   = nh.subscribe("cmd_vel",      10, &RobotStateNode::cmdCallback,   this);
        sub_joints_= nh.subscribe("joint_states", 10, &RobotStateNode::jointCallback, this);

        // Publishers
        pub_slip_        = nh.advertise<std_msgs::Float64MultiArray>("robot_state/slip_ratios", 10);
        pub_err_linear_  = nh.advertise<std_msgs::Float64>("robot_state/linear_velocity_error", 10);
        pub_err_angular_ = nh.advertise<std_msgs::Float64>("robot_state/angular_velocity_error", 10);
        pub_err_lin_ratio_= nh.advertise<std_msgs::Float64>("robot_state/linear_velocity_error_ratio", 10);
        pub_err_ang_ratio_= nh.advertise<std_msgs::Float64>("robot_state/angular_velocity_error_ratio", 10);
    }

private:
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
        pool_.set("body_velocity",        msg->twist.twist.linear.x);
        pool_.set("body_angular_velocity", msg->twist.twist.angular.z);
        runPipeline();
    }

    void cmdCallback(const geometry_msgs::Twist::ConstPtr& msg) {
        pool_.set("cmd_linear_velocity",  msg->linear.x);
        pool_.set("cmd_angular_velocity", msg->angular.z);
    }

    void jointCallback(const sensor_msgs::JointState::ConstPtr& msg) {
        if (wheel_joint_names_.empty()) {
            // Use all joints if no filter specified
            Eigen::VectorXd omega(msg->velocity.size());
            for (size_t i = 0; i < msg->velocity.size(); ++i)
                omega[i] = msg->velocity[i];
            pool_.set("wheel_angular_velocities", omega);
            return;
        }
        Eigen::VectorXd omega(wheel_joint_names_.size());
        for (size_t w = 0; w < wheel_joint_names_.size(); ++w) {
            auto it = std::find(msg->name.begin(), msg->name.end(), wheel_joint_names_[w]);
            if (it == msg->name.end()) { ROS_WARN_THROTTLE(5, "Joint '%s' not found", wheel_joint_names_[w].c_str()); return; }
            omega[w] = msg->velocity[std::distance(msg->name.begin(), it)];
        }
        pool_.set("wheel_angular_velocities", omega);
    }

    void runPipeline() {
        // Guard: all required external inputs must be present
        for (const std::string& key : {"wheel_angular_velocities", "body_velocity",
                                        "cmd_linear_velocity", "cmd_angular_velocity"}) {
            if (!pool_.has(key)) return;
        }
        try {
            pipeline_.run(pool_);
            publish();
        } catch (const std::exception& e) {
            ROS_WARN("Pipeline error: %s", e.what());
        }
    }

    void publish() {
        if (pool_.has("slip_ratios")) {
            const auto& slip = pool_.get<Eigen::VectorXd>("slip_ratios");
            std_msgs::Float64MultiArray msg;
            msg.data.assign(slip.data(), slip.data() + slip.size());
            pub_slip_.publish(msg);
        }
        publishScalar(pub_err_linear_,   "linear_velocity_error");
        publishScalar(pub_err_angular_,  "angular_velocity_error");
        publishScalar(pub_err_lin_ratio_,"linear_velocity_error_ratio");
        publishScalar(pub_err_ang_ratio_,"angular_velocity_error_ratio");
    }

    void publishScalar(ros::Publisher& pub, const std::string& key) {
        if (!pool_.has(key)) return;
        std_msgs::Float64 msg;
        msg.data = pool_.get<double>(key);
        pub.publish(msg);
    }

    PipelineManager pipeline_;
    DataPool pool_;

    std::vector<std::string> wheel_joint_names_;

    ros::Subscriber sub_odom_, sub_cmd_, sub_joints_;
    ros::Publisher  pub_slip_, pub_err_linear_, pub_err_angular_,
                    pub_err_lin_ratio_, pub_err_ang_ratio_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "robot_state_node");
    ros::NodeHandle nh, pnh("~");
    RobotStateNode node(nh, pnh);
    ros::spin();
    return 0;
}
