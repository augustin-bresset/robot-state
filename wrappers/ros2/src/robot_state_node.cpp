#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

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
class RobotStateNode : public rclcpp::Node {
public:
    RobotStateNode() : Node("robot_state_node") {
        // Parameters
        declare_parameter("wheel_radius",    0.1);
        declare_parameter("wheel_joint_names", std::vector<std::string>{});
        declare_parameter("pipeline_config", "pipeline.yaml");

        pool_.set("wheel_radius", get_parameter("wheel_radius").as_double());
        wheel_joint_names_ = get_parameter("wheel_joint_names").as_string_array();

        pipeline_.loadFromYaml(get_parameter("pipeline_config").as_string());

        RCLCPP_INFO(get_logger(), "Execution order:");
        for (const auto* a : pipeline_.executionOrder())
            RCLCPP_INFO(get_logger(), "  %s", a->name().c_str());

        // Subscribers
        sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
            "odom", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
                pool_.set("body_velocity",         msg->twist.twist.linear.x);
                pool_.set("body_angular_velocity",  msg->twist.twist.angular.z);
                runPipeline();
            });

        sub_cmd_ = create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
                pool_.set("cmd_linear_velocity",  msg->linear.x);
                pool_.set("cmd_angular_velocity", msg->angular.z);
            });

        sub_joints_ = create_subscription<sensor_msgs::msg::JointState>(
            "joint_states", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
                jointCallback(msg);
            });

        // Publishers
        pub_slip_         = create_publisher<std_msgs::msg::Float64MultiArray>("robot_state/slip_ratios", 10);
        pub_err_linear_   = create_publisher<std_msgs::msg::Float64>("robot_state/linear_velocity_error", 10);
        pub_err_angular_  = create_publisher<std_msgs::msg::Float64>("robot_state/angular_velocity_error", 10);
        pub_err_lin_ratio_= create_publisher<std_msgs::msg::Float64>("robot_state/linear_velocity_error_ratio", 10);
        pub_err_ang_ratio_= create_publisher<std_msgs::msg::Float64>("robot_state/angular_velocity_error_ratio", 10);
    }

private:
    void jointCallback(const sensor_msgs::msg::JointState::ConstSharedPtr& msg) {
        if (wheel_joint_names_.empty()) {
            Eigen::VectorXd omega(msg->velocity.size());
            for (size_t i = 0; i < msg->velocity.size(); ++i)
                omega[i] = msg->velocity[i];
            pool_.set("wheel_angular_velocities", omega);
            return;
        }
        Eigen::VectorXd omega(wheel_joint_names_.size());
        for (size_t w = 0; w < wheel_joint_names_.size(); ++w) {
            auto it = std::find(msg->name.begin(), msg->name.end(), wheel_joint_names_[w]);
            if (it == msg->name.end()) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                    "Joint '%s' not found", wheel_joint_names_[w].c_str());
                return;
            }
            omega[w] = msg->velocity[std::distance(msg->name.begin(), it)];
        }
        pool_.set("wheel_angular_velocities", omega);
    }

    void runPipeline() {
        for (const std::string& key : {"wheel_angular_velocities", "body_velocity",
                                        "cmd_linear_velocity", "cmd_angular_velocity"}) {
            if (!pool_.has(key)) return;
        }
        try {
            pipeline_.run(pool_);
            publish();
        } catch (const std::exception& e) {
            RCLCPP_WARN(get_logger(), "Pipeline error: %s", e.what());
        }
    }

    void publish() {
        if (pool_.has("slip_ratios")) {
            const auto& slip = pool_.get<Eigen::VectorXd>("slip_ratios");
            std_msgs::msg::Float64MultiArray msg;
            msg.data.assign(slip.data(), slip.data() + slip.size());
            pub_slip_->publish(msg);
        }
        publishScalar(*pub_err_linear_,    "linear_velocity_error");
        publishScalar(*pub_err_angular_,   "angular_velocity_error");
        publishScalar(*pub_err_lin_ratio_, "linear_velocity_error_ratio");
        publishScalar(*pub_err_ang_ratio_, "angular_velocity_error_ratio");
    }

    void publishScalar(rclcpp::Publisher<std_msgs::msg::Float64>& pub, const std::string& key) {
        if (!pool_.has(key)) return;
        std_msgs::msg::Float64 msg;
        msg.data = pool_.get<double>(key);
        pub.publish(msg);
    }

    PipelineManager pipeline_;
    DataPool pool_;
    std::vector<std::string> wheel_joint_names_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr    sub_odom_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr  sub_cmd_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joints_;

    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_slip_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_err_linear_, pub_err_angular_,
                                                          pub_err_lin_ratio_, pub_err_ang_ratio_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RobotStateNode>());
    rclcpp::shutdown();
    return 0;
}
