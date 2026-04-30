#include "traction_pointcloud_annotator/traction_analyzer.h"

#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

namespace traction_pointcloud_annotator
{

TractionAnalyzer::TractionAnalyzer(ros::NodeHandle& nh, ros::NodeHandle& pnh)
    : nh_(nh), pnh_(pnh), wheel_radius_(0.15), footprint_history_duration_sec_(2.0), slip_threshold_ratio_(0.2)
{
    // Initialize TF2 buffer with a substantial history length to handle delays.
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(ros::Duration(140.0));
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

void TractionAnalyzer::updateConfig(const WPNParamsConfig& config)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    current_config_ = config; // Store the latest configuration
    wheel_radius_ = config.wheel_radius;
    footprint_history_duration_sec_ = config.footprint_history_duration_sec;
    slip_threshold_ratio_ = config.slip_threshold_ratio;

    // Parse the comma-separated string of wheel joint names into a vector.
    std::string s = config.wheel_joint_names;
    std::string delimiter = ",";
    wheel_joint_names_.clear();
    size_t pos = 0;
    while ((pos = s.find(delimiter)) != std::string::npos)
    {
        std::string token = s.substr(0, pos);
        if (!token.empty())
        {
            wheel_joint_names_.push_back(token);
        }
        s.erase(0, pos + delimiter.length());
    }
    if (!s.empty())
    {
        wheel_joint_names_.push_back(s); // Add the last token
    }

    // Re-subscribe if the topic names have changed.
    if (!joint_state_sub_ || joint_state_sub_.getTopic() != config.joint_states_topic)
    {
        joint_state_sub_ = nh_.subscribe(config.joint_states_topic, 10, &TractionAnalyzer::jointStateCallback, this);
    }
    if (!imu_sub_ || imu_sub_.getTopic() != config.imu_topic)
    {
        // Note: The callback is odomCallback, implying this topic provides odometry data.
        imu_sub_ = nh_.subscribe(config.imu_topic, 10, &TractionAnalyzer::odomCallback, this);
    }

    ROS_INFO("[%s] TractionAnalyzer configured. Wheels: %zu, History: %.2fs, Slip Threshold: %.2f",
             ros::this_node::getName().c_str(), wheel_joint_names_.size(), footprint_history_duration_sec_,
             slip_threshold_ratio_);
}

void TractionAnalyzer::jointStateCallback(const sensor_msgs::JointState::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    for (size_t i = 0; i < msg->name.size(); ++i)
    {
        // Find if the current joint is one of the wheels we are tracking.
        for (const auto& wheel_name : wheel_joint_names_)
        {
            if (msg->name[i] == wheel_name)
            {
                if (i < msg->velocity.size())
                {
                    current_wheel_velocities_[wheel_name] = msg->velocity[i];
                }
                else
                {
                    ROS_WARN_THROTTLE(5.0, "[%s] Velocity data missing for tracked joint '%s'.",
                                      ros::this_node::getName().c_str(), wheel_name.c_str());
                }
                break; // Move to the next joint in the message
            }
        }
    }
}

void TractionAnalyzer::odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);

    // Odometry twist data is in the frame specified by msg->header.frame_id (e.g., "odom").
    current_robot_linear_velocity_odom_.x() = msg->twist.twist.linear.x;
    current_robot_linear_velocity_odom_.y() = msg->twist.twist.linear.y;
    current_robot_linear_velocity_odom_.z() = msg->twist.twist.linear.z;

    current_robot_angular_velocity_odom_.x() = msg->twist.twist.angular.x;
    current_robot_angular_velocity_odom_.y() = msg->twist.twist.angular.y;
    current_robot_angular_velocity_odom_.z() = msg->twist.twist.angular.z;
}

void TractionAnalyzer::estimateAndStoreWheelPositions(const ros::Time& current_time)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    WPNParamsConfig config = current_config_; // Make a thread-safe copy

    if (wheel_joint_names_.empty() || config.base_link_frame.empty())
    {
        ROS_WARN_THROTTLE(5.0, "[%s] TractionAnalyzer is not configured with wheel joints or base_link frame.",
                          ros::this_node::getName().c_str());
        return;
    }

    // Assume robot's forward speed is the x-component of its linear velocity in the odom frame.
    const double robot_forward_speed_odom = current_robot_linear_velocity_odom_.x();

    for (const auto& joint_name : wheel_joint_names_)
    {
        // Infer the wheel's link name from its joint name (e.g., "front_left_wheel_joint" -> "front_left_wheel_link").
        std::string wheel_link_name;
        const std::string joint_suffix = "_joint";
        const std::string link_suffix = "_link";

        if (joint_name.length() > joint_suffix.length() &&
            joint_name.rfind(joint_suffix) == joint_name.length() - joint_suffix.length())
        {
            wheel_link_name = joint_name.substr(0, joint_name.length() - joint_suffix.length()) + link_suffix;
        }
        else
        {
            wheel_link_name = joint_name; // Fallback for non-conventional naming
            ROS_DEBUG_THROTTLE_NAMED(10.0, "traction_analyzer_tf",
                                     "Joint '%s' does not end with '_joint'; using name directly for TF lookup.",
                                     joint_name.c_str());
        }

        // 1. Get the wheel's 3D position by transforming its origin to the base_link frame.
        geometry_msgs::PoseStamped wheel_center_in_link_frame;
        wheel_center_in_link_frame.pose.orientation.w = 1.0;
        wheel_center_in_link_frame.header.frame_id = wheel_link_name;
        wheel_center_in_link_frame.header.stamp = current_time;

        geometry_msgs::PoseStamped wheel_center_in_base_frame;
        try
        {
            if (!tf_buffer_->canTransform(config.base_link_frame, wheel_link_name, current_time, ros::Duration(0.1)))
            {
                ROS_WARN_THROTTLE(2.0, "[%s] Timed out waiting for transform from '%s' to '%s' for wheel '%s'.",
                                  ros::this_node::getName().c_str(), wheel_link_name.c_str(),
                                  config.base_link_frame.c_str(), joint_name.c_str());
                continue; // Skip this wheel for this cycle
            }
            wheel_center_in_base_frame = tf_buffer_->transform(wheel_center_in_link_frame, config.base_link_frame);
        }
        catch (const tf2::TransformException& ex)
        {
            ROS_WARN_THROTTLE(1.0, "[%s] TF Exception for wheel '%s': %s", ros::this_node::getName().c_str(),
                              joint_name.c_str(), ex.what());
            continue;
        }

        // 2. Project wheel center down by its radius to estimate the ground contact point.
        //    This assumes the z-axis is "up" in the base_link frame.
        RobotFootprint fp;
        fp.type = WHEEL;
        fp.name = joint_name;
        fp.stamped_pose = wheel_center_in_base_frame;
        fp.stamped_pose.pose.position.z -= wheel_radius_;

        // 3. Calculate the slip ratio for this wheel.
        const double wheel_angular_velocity =
            current_wheel_velocities_.count(joint_name) ? current_wheel_velocities_.at(joint_name) : 0.0;
        const double wheel_linear_speed = wheel_angular_velocity * wheel_radius_;

        // Normalize by the greater of the two speeds to get a stable ratio. Add epsilon to avoid division by zero.
        const double slip_denominator = std::max({std::abs(robot_forward_speed_odom), std::abs(wheel_linear_speed), 1e-2});
        const double slip_ratio_calculated = (wheel_linear_speed - robot_forward_speed_odom) / slip_denominator;

        // ####################################################################
        // # WARNING: DEBUGGING OVERRIDE                                      #
        // # The calculated slip ratio is being overwritten with a fixed      #
        // # value of 1.0. Remove the following line for production use.      #
        // ####################################################################
        fp.slip_ratio = 1.0;

        wheel_footprints_history_.push_back(fp);
    }

    // Also add the robot's base_link center to the history for reference.
    RobotFootprint base_fp;
    base_fp.type = BASE_LINK;
    base_fp.name = config.base_link_frame;
    base_fp.stamped_pose.header.frame_id = config.base_link_frame;
    base_fp.stamped_pose.header.stamp = current_time;
    base_fp.stamped_pose.pose.orientation.w = 1.0;
    wheel_footprints_history_.push_back(base_fp);

    // Prune the history buffer to maintain the desired time duration.
    while (!wheel_footprints_history_.empty() &&
           (current_time - wheel_footprints_history_.front().stamped_pose.header.stamp).toSec() >
               footprint_history_duration_sec_)
    {
        wheel_footprints_history_.pop_front();
    }
}

std::vector<RobotFootprint> TractionAnalyzer::getFootprints(const ros::Time& cloud_time) const
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    // Return a copy of the entire current history of footprints.
    // The `cloud_time` parameter is not used for filtering in this implementation.
    return {wheel_footprints_history_.begin(), wheel_footprints_history_.end()};
}

} // namespace traction_pointcloud_annotator