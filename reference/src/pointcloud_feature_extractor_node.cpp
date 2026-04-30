#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <visualization_msgs/MarkerArray.h>

#include <pcl/filters/crop_box.h>
#include <pcl/filters/random_sample.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <dynamic_reconfigure/server.h>

#include "traction_pointcloud_annotator/WPNParamsConfig.h" // Generated header
#include "traction_pointcloud_annotator/pointcloud_feature_extractor.h"
#include "traction_pointcloud_annotator/traction_analyzer.h"

#include <Eigen/Dense>
#include <filesystem>
#include <map>
#include <random>
#include <yaml-cpp/yaml.h>

// A unique key for identifying a voxel in 3D space, used for manual subsampling.
struct VoxelIndex
{
    int x, y, z;

    bool operator<(const VoxelIndex& other) const
    {
        if (x != other.x) return x < other.x;
        if (y != other.y) return y < other.y;
        return z < other.z;
    }
};

namespace traction_pointcloud_annotator
{
// Holds data that has been processed but is waiting for delayed annotation.
struct PendingAnnotationData
{
    InitialSegmentationResult seg_result;
};

/**
 * @class PointcloudFeatureExtractorNode
 * @brief The main ROS node for processing and annotating point clouds.
 *
 * This node orchestrates the entire pipeline:
 * 1. Subscribes to raw point clouds.
 * 2. Subsamples and filters the incoming data.
 * 3. Places the processed cloud into a queue to await delayed annotation.
 * 4. Uses TractionAnalyzer to get historical vehicle state (footprints, slip).
 * 5. Annotates queued point clouds with traction data based on the vehicle's past state.
 * 6. Publishes the final annotated point cloud and optionally saves data to disk.
 */
class PointcloudFeatureExtractorNode
{
public:
    PointcloudFeatureExtractorNode(ros::NodeHandle& nh, ros::NodeHandle& pnh)
        : nh_(nh), pnh_(pnh), config_server_(pnh), saved_yaml_file_(false)
    {
        // Initialize core processing components.
        feature_extractor_ = std::make_unique<PointcloudFeatureExtractor>();
        traction_analyzer_ = std::make_unique<TractionAnalyzer>(nh_, pnh_);

        // Set up the dynamic reconfigure server.
        f_ = boost::bind(&PointcloudFeatureExtractorNode::dynamicReconfigCallback, this, _1, _2);
        config_server_.setCallback(f_);

        // A timer to periodically update the vehicle's footprint history.
        footprint_update_timer_ =
            nh_.createTimer(ros::Duration(0.1), &PointcloudFeatureExtractorNode::footprintUpdateCallback, this);

        ROS_INFO("[%s] Node initialized. Waiting for parameters via dynamic_reconfigure.",
                 ros::this_node::getName().c_str());
    }

    /**
     * @brief Processes all remaining items in the annotation queue.
     * Intended to be called during shutdown to prevent data loss.
     */
    void forceProcessAnnotationQueue()
    {
        ROS_INFO("[%s] Forcing processing of annotation queue before shutdown.", ros::this_node::getName().c_str());

        // By setting a negative annotation delay, all items in the queue are guaranteed
        // to be older than the delay period, ensuring they are all processed.
        annotation_delay_seconds_ = ros::Duration(-120.0);
        processAnnotationQueueCallback({}); // Process with a dummy event.

        size_t queue_size_after_flush = 0;
        {
            std::lock_guard<std::mutex> lock(pending_queue_mutex_);
            queue_size_after_flush = pending_annotation_queue_.size();
        }
        if (queue_size_after_flush > 0)
        {
            ROS_WARN("[%s] Annotation queue still has %zu items after forced flush.",
                     ros::this_node::getName().c_str(), queue_size_after_flush);
        }
    }

    /**
     * @brief Saves the current ROS parameter configuration to a YAML file.
     */
    void saveConfigToYAML()
    {
        XmlRpc::XmlRpcValue params;
        if (!ros::param::get(ros::this_node::getName(), params))
        {
            ROS_ERROR("Failed to get parameters for node %s", ros::this_node::getName().c_str());
            return;
        }

        YAML::Emitter out;
        out << YAML::BeginMap;

        // Iterate through all parameters and serialize them.
        for (auto& param : params)
        {
            const std::string& key = param.first;
            XmlRpc::XmlRpcValue& value = param.second;

            switch (value.getType())
            {
            case XmlRpc::XmlRpcValue::TypeBoolean:
                out << YAML::Key << key << YAML::Value << static_cast<bool>(value);
                break;
            case XmlRpc::XmlRpcValue::TypeInt:
                out << YAML::Key << key << YAML::Value << static_cast<int>(value);
                break;
            case XmlRpc::XmlRpcValue::TypeDouble:
                out << YAML::Key << key << YAML::Value << static_cast<double>(value);
                break;
            case XmlRpc::XmlRpcValue::TypeString:
                out << YAML::Key << key << YAML::Value << static_cast<std::string>(value);
                break;
            default:
                ROS_WARN("Skipping unsupported parameter type for key: %s", key.c_str());
                break;
            }
        }

        out << YAML::EndMap;
        std::string yaml_filepath = data_collection_dir_ + "/annotation_parameters.yaml";
        std::ofstream fout(yaml_filepath);
        fout << out.c_str();

        ROS_INFO("[%s] Saved ROS parameters to %s", ros::this_node::getName().c_str(), yaml_filepath.c_str());
        saved_yaml_file_ = true;
    }

private:
    /**
     * @brief Callback for dynamic reconfigure updates.
     */
    void dynamicReconfigCallback(WPNParamsConfig& config, uint32_t level)
    {
        ROS_INFO("[%s] Reconfiguring parameters...", ros::this_node::getName().c_str());
        std::lock_guard<std::mutex> lock(config_mutex_);
        current_config_ = config;

        // Propagate the new configuration to child components.
        feature_extractor_->updateConfig(config);
        traction_analyzer_->updateConfig(config);

        // Update subscribers and publishers if topic names have changed.
        if (!pointcloud_sub_ || pointcloud_sub_.getTopic() != config.pointcloud_topic)
        {
            pointcloud_sub_ =
                nh_.subscribe(config.pointcloud_topic, 1, &PointcloudFeatureExtractorNode::pointcloudCallback, this);
            ROS_INFO("[%s] Subscribed to pointcloud topic: %s", ros::this_node::getName().c_str(),
                     config.pointcloud_topic.c_str());
        }

        annotated_cloud_pub_ = pnh_.advertise<sensor_msgs::PointCloud2>(config.annotated_pointcloud_topic, 1);
        ROS_INFO("[%s] Advertising annotated pointcloud on: %s", ros::this_node::getName().c_str(),
                 pnh_.resolveName(config.annotated_pointcloud_topic).c_str());


        // Set up the directory for saving supervision data.
        data_collection_dir_ = std::filesystem::absolute(config.supervision_data_directory);
        std::filesystem::create_directories(data_collection_dir_);

        // Configure the annotation delay and the timer for processing the queue.
        annotation_delay_seconds_ = ros::Duration(config.annotation_delay_seconds);
        double timer_period = config.annotation_timer_period;
        if (annotation_processing_timer_)
        {
            annotation_processing_timer_.stop();
            annotation_processing_timer_.setPeriod(ros::Duration(timer_period), false);
            annotation_processing_timer_.start();
        }
        else
        {
            annotation_processing_timer_ =
                nh_.createTimer(ros::Duration(timer_period),
                                &PointcloudFeatureExtractorNode::processAnnotationQueueCallback, this);
        }

        // Configure footprint visualization markers.
        publish_footprint_markers_ = config.publish_footprint_markers;
        footprint_marker_topic_ = config.footprint_marker_topic;

        if (publish_footprint_markers_)
        {
            if (!footprint_marker_pub_ ||
                footprint_marker_pub_.getTopic() != pnh_.resolveName(footprint_marker_topic_))
            {
                footprint_marker_pub_ =
                    pnh_.advertise<visualization_msgs::MarkerArray>(footprint_marker_topic_, 1, true); // Latched
                ROS_INFO("[%s] Publishing footprint markers on: %s", ros::this_node::getName().c_str(),
                         footprint_marker_pub_.getTopic().c_str());
            }
        }
        else if (footprint_marker_pub_)
        {
            footprint_marker_pub_.shutdown();
            ROS_INFO("[%s] Footprint marker publishing disabled.", ros::this_node::getName().c_str());
        }

        ROS_INFO("[%s] Parameters updated.", ros::this_node::getName().c_str());
    }

    /**
     * @brief Timer callback to trigger footprint estimation in the TractionAnalyzer.
     */
    void footprintUpdateCallback(const ros::TimerEvent&) const
    {
        if (traction_analyzer_)
        {
            traction_analyzer_->estimateAndStoreWheelPositions(ros::Time::now());
        }
    }

    /**
     * @brief Main callback for incoming point cloud messages.
     */
    void pointcloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg_in)
    {
        if (!feature_extractor_ || !traction_analyzer_)
        {
            ROS_WARN_THROTTLE(5.0, "[%s] Components not initialized. Skipping point cloud.",
                              ros::this_node::getName().c_str());
            return;
        }

        // Throttle incoming clouds to a maximum processing rate.
        if ((msg_in->header.stamp - last_pointcloud_time_).toSec() < (1.0 / current_config_.maximum_ingestion_hz))
        {
            return;
        }
        last_pointcloud_time_ = msg_in->header.stamp;

        // Transform the incoming cloud to the configured base_link frame.
        sensor_msgs::PointCloud2 msg;
        try
        {
            traction_analyzer_->tf_buffer()->transform(*msg_in, msg, current_config_.base_link_frame,
                                                       ros::Duration(1.0));
        }
        catch (const tf2::TransformException& ex)
        {
            ROS_WARN_THROTTLE(1.0, "[%s] Failed to transform pointcloud from %s to %s: %s",
                              ros::this_node::getName().c_str(), msg_in->header.frame_id.c_str(),
                              current_config_.base_link_frame.c_str(), ex.what());
            return;
        }

        PointCloud::Ptr cloud_xyz(new PointCloud());
        pcl::fromROSMsg(msg, *cloud_xyz);

        if (cloud_xyz->empty()) return;

        // --- Subsampling and Filtering Stage ---
        PointCloud::Ptr filtered_cloud_xyz(new PointCloud());
        WPNParamsConfig current_cfg_copy;
        {
            std::lock_guard<std::mutex> lock(config_mutex_);
            current_cfg_copy = current_config_;
        }

        // Crop points outside a maximum range.
        if (current_cfg_copy.max_range_box > 0)
        {
            double max_range = current_cfg_copy.max_range_box;
            pcl::CropBox<pcl::PointXYZI> crop;
            crop.setInputCloud(cloud_xyz);
            crop.setMin(Eigen::Vector4f(-max_range, -max_range, -max_range, 1.0f));
            crop.setMax(Eigen::Vector4f(max_range, max_range, max_range, 1.0f));
            crop.filter(*cloud_xyz);
        }

        // Apply voxel grid subsampling if configured.
        if (current_cfg_copy.leaf_size_x > 0 && current_cfg_copy.leaf_size_y > 0 &&
            current_cfg_copy.leaf_size_z > 0 && current_cfg_copy.num_points_per_voxel > 0)
        {
            if (current_cfg_copy.voxel_selection_method == "centroid")
            {
                pcl::VoxelGrid<pcl::PointXYZI> vg;
                vg.setInputCloud(cloud_xyz);
                vg.setLeafSize(current_cfg_copy.leaf_size_x, current_cfg_copy.leaf_size_y,
                               current_cfg_copy.leaf_size_z);
                vg.filter(*filtered_cloud_xyz);
            }
            else // Manual voxel subsampling ("random" or "first" point selection).
            {
                std::map<VoxelIndex, std::vector<int>> voxel_map;
                for (size_t i = 0; i < cloud_xyz->points.size(); ++i)
                {
                    const auto& p = cloud_xyz->points[i];
                    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;

                    VoxelIndex v_idx;
                    v_idx.x = static_cast<int>(std::floor(p.x / current_cfg_copy.leaf_size_x));
                    v_idx.y = static_cast<int>(std::floor(p.y / current_cfg_copy.leaf_size_y));
                    v_idx.z = static_cast<int>(std::floor(p.z / current_cfg_copy.leaf_size_z));
                    voxel_map[v_idx].push_back(i);
                }

                std::mt19937 rng(std::random_device{}());
                for (auto const& [voxel_idx, indices] : voxel_map)
                {
                    if (current_cfg_copy.voxel_selection_method == "random")
                    {
                        std::vector<int> sampled_indices = indices;
                        if (sampled_indices.size() > static_cast<size_t>(current_cfg_copy.num_points_per_voxel))
                        {
                            std::shuffle(sampled_indices.begin(), sampled_indices.end(), rng);
                            sampled_indices.resize(current_cfg_copy.num_points_per_voxel);
                        }
                        for (int idx : sampled_indices)
                        {
                            filtered_cloud_xyz->points.push_back(cloud_xyz->points[idx]);
                        }
                    }
                    else // "first" or fallback
                    {
                        for (size_t i = 0;
                             i < indices.size() && i < static_cast<size_t>(current_cfg_copy.num_points_per_voxel); ++i)
                        {
                            filtered_cloud_xyz->points.push_back(cloud_xyz->points[indices[i]]);
                        }
                    }
                }
                filtered_cloud_xyz->width = filtered_cloud_xyz->points.size();
                filtered_cloud_xyz->height = 1;
                filtered_cloud_xyz->is_dense = true;
            }
        }
        else
        {
            filtered_cloud_xyz = cloud_xyz; // No filtering, use original cloud.
        }

        if (filtered_cloud_xyz->empty())
        {
            ROS_WARN_THROTTLE(5.0, "[%s] Cloud is empty after subsampling.", ros::this_node::getName().c_str());
            return;
        }

        filtered_cloud_xyz->header = pcl_conversions::toPCL(msg.header);

        // Perform initial processing and add to the pending queue.
        InitialSegmentationResult seg_result = feature_extractor_->extractInitialSegments(filtered_cloud_xyz);
        if (seg_result.success)
        {
            std::lock_guard<std::mutex> lock(pending_queue_mutex_);
            pending_annotation_queue_.push_back({ seg_result });
        }
    }

    /**
     * @brief Saves the annotated data and associated metadata to files.
     */
    void saveSupervisionDataInternal(const PointCloudLabeled::ConstPtr& annotated_cloud,
                                     const std_msgs::Header& header, const std::string& prefix)
    {
        if (!annotated_cloud)
        {
            ROS_ERROR("[%s] Annotated cloud for saving is null.", ros::this_node::getName().c_str());
            return;
        }

        // Save the configuration on the first data save operation.
        if (!saved_yaml_file_)
        {
            saveConfigToYAML();
        }

        // Generate a unique filename from the point cloud's timestamp.
        std::stringstream timestamp_ss;
        std::time_t time_sec = header.stamp.sec;
        std::tm* tm_local = std::localtime(&time_sec);
        if (tm_local)
        {
            timestamp_ss << std::put_time(tm_local, "%Y%m%d_%H%M%S");
            timestamp_ss << "_" << std::setfill('0') << std::setw(3) << (header.stamp.nsec / 1000000); // Milliseconds
        }
        else
        {
            // Fallback if localtime fails.
            timestamp_ss << header.stamp.sec << "_" << std::setfill('0') << std::setw(9) << header.stamp.nsec;
        }
        std::string filename_with_ts = prefix + "_" + timestamp_ss.str();

        // Save the annotated point cloud as a PCD file.
        std::string pcd_filename = data_collection_dir_ + "/" + filename_with_ts + "_annotated.pcd";
        if (pcl::io::savePCDFileBinary(pcd_filename, *annotated_cloud) != 0)
        {
            ROS_ERROR("[%s] Could not save annotated PCD file to: %s", ros::this_node::getName().c_str(),
                      pcd_filename.c_str());
        }
        else
        {
            ROS_INFO("[%s] Saved annotated point cloud to %s (%zu points)", ros::this_node::getName().c_str(),
                     pcd_filename.c_str(), annotated_cloud->size());
        }
    }

    /**
     * @brief Timer callback to process items from the annotation queue.
     */
    void processAnnotationQueueCallback(const ros::TimerEvent& event)
    {
        std::vector<PendingAnnotationData> ready_for_annotation;
        ros::Time current_time = ros::Time::now();

        // Atomically move items that are old enough from the pending queue to a local vector.
        {
            std::lock_guard<std::mutex> lock(pending_queue_mutex_);
            if (pending_annotation_queue_.empty()) return;

            auto it = pending_annotation_queue_.begin();
            while (it != pending_annotation_queue_.end())
            {
                if (it->seg_result.original_header.stamp + annotation_delay_seconds_ <= current_time)
                {
                    ready_for_annotation.push_back(*it);
                    it = pending_annotation_queue_.erase(it);
                }
                else
                {
                    break; // Queue is time-ordered, so no need to check further.
                }
            }
        }

        if (ready_for_annotation.empty()) return;

        ROS_INFO_THROTTLE(10.0, "[%s] Processing %zu items from annotation queue.",
                          ros::this_node::getName().c_str(), ready_for_annotation.size());

        WPNParamsConfig current_cfg_copy;
        {
            std::lock_guard<std::mutex> lock(config_mutex_);
            current_cfg_copy = current_config_;
        }


        for (PendingAnnotationData& data : ready_for_annotation)
        {
            const auto& seg_result = data.seg_result;
            const auto& cloud_stamp = seg_result.original_header.stamp;
            const auto& cloud_frame = seg_result.original_header.frame_id;

            // 1. Get all historical footprints from the traction analyzer.
            std::vector<RobotFootprint> all_footprints = traction_analyzer_->getFootprints(cloud_stamp);

            // 2. Transform footprints to the cloud's frame and pre-calculate inverse transforms for base links.
            std::vector<RobotFootprint> footprints_in_cloud_frame;
            std::vector<tf2::Transform> inverse_base_link_transforms;
            for (const auto& fp : all_footprints)
            {
                try
                {
                    RobotFootprint fp_transformed = fp;
                    traction_analyzer_->tf_buffer()->transform(fp.stamped_pose, fp_transformed.stamped_pose,
                                                               cloud_frame, cloud_stamp,
                                                               current_cfg_copy.static_frame);
                    footprints_in_cloud_frame.push_back(fp_transformed);

                    if (fp.type == BASE_LINK)
                    {
                        tf2::Transform tf_pose;
                        tf2::fromMsg(fp_transformed.stamped_pose.pose, tf_pose);
                        inverse_base_link_transforms.push_back(tf_pose.inverse());
                    }
                }
                catch (const tf2::TransformException& ex)
                {
                    ROS_WARN_THROTTLE(1.0, "[%s] Failed to transform footprint to frame %s: %s",
                                      ros::this_node::getName().c_str(), cloud_frame.c_str(), ex.what());
                }
            }

            if (publish_footprint_markers_ && footprint_marker_pub_)
            {
                publishTraversedMarkers(footprints_in_cloud_frame);
            }

            // 3. Annotate each point in the cloud.
            PointCloudLabeled::Ptr annotated_cloud(new PointCloudLabeled);
            annotated_cloud->points.resize(seg_result.source_cloud->size());
            annotated_cloud->header = seg_result.source_cloud->header;
            annotated_cloud->width = seg_result.source_cloud->width;
            annotated_cloud->height = seg_result.source_cloud->height;
            annotated_cloud->is_dense = seg_result.source_cloud->is_dense;

            for (size_t i = 0; i < seg_result.source_cloud->size(); ++i)
            {
                const auto& src_pt = seg_result.source_cloud->points[i];
                auto& dst_pt = annotated_cloud->points[i];

                // Copy original data.
                dst_pt.x = src_pt.x;
                dst_pt.y = src_pt.y;
                dst_pt.z = src_pt.z;
                dst_pt.cluster_id = src_pt.intensity; // Assuming intensity holds some pre-processing data.

                // Find the closest wheel footprint.
                float min_dist_sq = std::numeric_limits<float>::max();
                const RobotFootprint* closest_fp = nullptr;
                for (const auto& wheel_fp : footprints_in_cloud_frame)
                {
                    if (wheel_fp.type != WHEEL) continue;
                    float dx = src_pt.x - wheel_fp.stamped_pose.pose.position.x;
                    float dy = src_pt.y - wheel_fp.stamped_pose.pose.position.y;
                    float dz = src_pt.z - wheel_fp.stamped_pose.pose.position.z;
                    float dist_sq = dx * dx + dy * dy + dz * dz;
                    if (dist_sq < min_dist_sq)
                    {
                        min_dist_sq = dist_sq;
                        closest_fp = &wheel_fp;
                    }
                }

                // Annotate with slip data if close enough to a wheel.
                float threshold_sq = std::pow(current_cfg_copy.traction_annotation_distance_threshold, 2);
                if (closest_fp && min_dist_sq < threshold_sq)
                {
                    dst_pt.traction_value = static_cast<float>(closest_fp->slip_ratio);
                    dst_pt.traction_known = true;
                    continue; // Point annotated, move to next.
                }

                // If not near a wheel, check if it's inside any historical base_link bounding box.
                bool is_inside_bbox = false;
                tf2::Vector3 pt_vec(src_pt.x, src_pt.y, src_pt.z);
                for (const auto& inv_tf : inverse_base_link_transforms)
                {
                    tf2::Vector3 pt_in_box_frame = inv_tf * pt_vec;
                    if (std::abs(pt_in_box_frame.x()) <= current_cfg_copy.bounding_box_length / 2.0 &&
                        std::abs(pt_in_box_frame.y()) <= current_cfg_copy.bounding_box_width / 2.0 &&
                        std::abs(pt_in_box_frame.z()) <= current_cfg_copy.bounding_box_height / 2.0)
                    {
                        is_inside_bbox = true;
                        break;
                    }
                }

                // Annotate as "good traction" if inside a bounding box.
                if (is_inside_bbox)
                {
                    dst_pt.traction_value = 1.0; // Convention for good traction
                    dst_pt.traction_known = true;
                }
                else
                {
                    dst_pt.traction_value = 0.0f; // Unknown/neutral
                    dst_pt.traction_known = false;
                }
            }

            // 4. Publish and save the final annotated cloud.
            if (!annotated_cloud->empty())
            {
                sensor_msgs::PointCloud2 output_msg;
                pcl::toROSMsg(*annotated_cloud, output_msg);
                output_msg.header = seg_result.original_header;
                annotated_cloud_pub_.publish(output_msg);

                if (current_cfg_copy.data_collection_active)
                {
                    saveSupervisionDataInternal(annotated_cloud, seg_result.original_header, "supervision");
                }
            }
        }
    }

    /**
     * @brief Publishes visualization markers for historical footprints.
     */
    void publishTraversedMarkers(const std::vector<RobotFootprint>& footprints)
    {
        if (!footprint_marker_pub_) return;

        visualization_msgs::MarkerArray marker_array;

        // Always send a DELETEALL marker first to clear old visualizations.
        visualization_msgs::Marker clear_marker;
        clear_marker.header.stamp = ros::Time::now();
        clear_marker.header.frame_id = !footprints.empty() ? footprints.front().stamped_pose.header.frame_id : current_config_.static_frame;
        clear_marker.ns = "wheel_footprints";
        clear_marker.action = visualization_msgs::Marker::DELETEALL;
        marker_array.markers.push_back(clear_marker);

        if(footprints.empty())
        {
            footprint_marker_pub_.publish(marker_array);
            return;
        }

        WPNParamsConfig cfg_copy;
        {
            std::lock_guard<std::mutex> lock(config_mutex_);
            cfg_copy = current_config_;
        }

        int marker_id = 0;
        for (const auto& fp : footprints)
        {
            visualization_msgs::Marker marker;
            marker.header = fp.stamped_pose.header;
            marker.ns = "wheel_footprints";
            marker.id = marker_id++;
            marker.action = visualization_msgs::Marker::ADD;
            marker.pose = fp.stamped_pose.pose;

            if (fp.type == WHEEL)
            {
                marker.type = visualization_msgs::Marker::CYLINDER;
                marker.pose.position.z += cfg_copy.wheel_radius; // Adjust for visualization
                marker.scale.x = cfg_copy.wheel_radius * 2.0;
                marker.scale.y = cfg_copy.wheel_radius * 2.0;
                marker.scale.z = 0.02; // Thin cylinder
                marker.color.a = 0.3;

                if (std::abs(fp.slip_ratio) > cfg_copy.slip_threshold_ratio)
                {
                    marker.color.r = 1.0; // Red for slipping
                }
                else
                {
                    marker.color.g = 1.0; // Green for good traction
                }
            }
            else if (fp.type == BASE_LINK)
            {
                marker.type = visualization_msgs::Marker::CUBE;
                marker.scale.x = cfg_copy.bounding_box_length;
                marker.scale.y = cfg_copy.bounding_box_width;
                marker.scale.z = cfg_copy.bounding_box_height;
                marker.color.b = 0.5;
                marker.color.a = 0.2;
            }

            marker_array.markers.push_back(marker);
        }
        footprint_marker_pub_.publish(marker_array);
    }

    // --- Member Variables ---
    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;

    dynamic_reconfigure::Server<WPNParamsConfig> config_server_;
    dynamic_reconfigure::Server<WPNParamsConfig>::CallbackType f_;
    WPNParamsConfig current_config_;
    mutable std::mutex config_mutex_;

    ros::Subscriber pointcloud_sub_;
    ros::Publisher annotated_cloud_pub_;
    ros::Publisher footprint_marker_pub_;

    std::unique_ptr<PointcloudFeatureExtractor> feature_extractor_;
    std::unique_ptr<TractionAnalyzer> traction_analyzer_;

    ros::Timer footprint_update_timer_;
    ros::Timer annotation_processing_timer_;
    ros::Duration annotation_delay_seconds_;

    std::deque<PendingAnnotationData> pending_annotation_queue_;
    ros::Time last_pointcloud_time_;
    mutable std::mutex pending_queue_mutex_;

    std::string data_collection_dir_;
    bool saved_yaml_file_;
    std::string footprint_marker_topic_;
    bool publish_footprint_markers_;
};
} // namespace traction_pointcloud_annotator

int main(int argc, char** argv)
{
    ros::init(argc, argv, "pointcloud_feature_extractor_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    traction_pointcloud_annotator::PointcloudFeatureExtractorNode node(nh, pnh);

    ros::spin();

    // On shutdown, ensure any pending data is processed.
    ROS_INFO("[%s] ROS spin finished. Flushing annotation queue...", ros::this_node::getName().c_str());
    node.forceProcessAnnotationQueue();
    ROS_INFO("[%s] Node has been shut down.", ros::this_node::getName().c_str());

    return 0;
}