#include "traction_pointcloud_annotator/pointcloud_feature_extractor.h"
#include "traction_pointcloud_annotator/WPNParamsConfig.h" // Generated dynamic reconfigure header

#include <pcl/common/common.h>
#include <pcl/common/pca.h>
#include <pcl/filters/extract_indices.h>
#include <pcl_conversions/pcl_conversions.h>

namespace traction_pointcloud_annotator
{

PointcloudFeatureExtractor::PointcloudFeatureExtractor()
    : feature_type_("none"), target_feature_dim_(128), global_feat_(false),
      traction_annotation_distance_threshold_(0.3)
{
}

void PointcloudFeatureExtractor::updateConfig(const WPNParamsConfig& config)
{
    feature_type_ = config.feature_type;
    target_feature_dim_ = config.feature_dim;
    global_feat_ = config.global_feat;
    traction_annotation_distance_threshold_ = config.traction_annotation_distance_threshold;

    if (feature_type_ == "pointnet_placeholder")
    {
        ROS_WARN_ONCE("[%s] 'pointnet_placeholder' feature type selected. Full PointNet integration is required.",
                      ros::this_node::getName().c_str());
    }
}

InitialSegmentationResult PointcloudFeatureExtractor::extractInitialSegments(
    const PointCloud::ConstPtr& input_cloud)
{
    InitialSegmentationResult result;
    result.source_cloud = input_cloud;

    if (!input_cloud)
    {
        ROS_WARN("[%s/FeatureExtractor] InitialSegments: Received a null input cloud.",
                 ros::this_node::getName().c_c_str());
        result.success = false;
        result.original_header.stamp = ros::Time(0); // Assign a default header
        result.original_header.frame_id = "";
        return result;
    }

    // Preserve the header from the input cloud.
    pcl_conversions::fromPCL(input_cloud->header, result.original_header);

    if (input_cloud->empty())
    {
        ROS_WARN_THROTTLE(5.0, "[%s/FeatureExtractor] InitialSegments: Input cloud is empty.",
                          ros::this_node::getName().c_str());
        result.success = false;
        return result;
    }

    // NOTE: This section is a placeholder for feature computation. The actual
    //       computation logic is in `computeGeometricFeatures`, which is not
    //       currently called in this workflow.
    if (feature_type_ != "none")
    {
        ROS_WARN("[%s/FeatureExtractor] Unknown feature type: '%s'. No initial features were computed.",
                 ros::this_node::getName().c_str(), feature_type_.c_str());
    }

    result.success = true;
    return result;
}

std::vector<Eigen::VectorXf> PointcloudFeatureExtractor::computeGeometricFeatures(
    const PointCloud::ConstPtr& original_cloud,
    const std::vector<pcl::PointIndices>& cluster_indices_list)
{
    std::vector<Eigen::VectorXf> all_cluster_features;
    all_cluster_features.reserve(cluster_indices_list.size());

    pcl::ExtractIndices<pcl::PointXYZI> indices_extractor;
    indices_extractor.setInputCloud(original_cloud);

    for (const auto& point_indices : cluster_indices_list)
    {
        if (point_indices.indices.empty())
        {
            continue;
        }

        // Extract the point cloud for the current cluster
        PointCloud::Ptr cluster_cloud(new PointCloud);
        pcl::PointIndices::Ptr indices_ptr(new pcl::PointIndices(point_indices));
        indices_extractor.setIndices(indices_ptr);
        indices_extractor.filter(*cluster_cloud);

        if (cluster_cloud->empty())
        {
            continue;
        }

        std::vector<float> features_vec;

        // --- Feature Set Computation ---
        // 1. Centroid (XYZ position)
        Eigen::Vector4f centroid;
        pcl::compute3DCentroid(*cluster_cloud, centroid);
        features_vec.push_back(centroid[0]);
        features_vec.push_back(centroid[1]);
        features_vec.push_back(centroid[2]);

        // 2. Point count
        features_vec.push_back(static_cast<float>(cluster_cloud->size()));

        // 3. Axis-aligned bounding box (AABB) dimensions
        pcl::PointXYZI min_pt, max_pt;
        pcl::getMinMax3D(*cluster_cloud, min_pt, max_pt);
        features_vec.push_back(max_pt.x - min_pt.x); // Length
        features_vec.push_back(max_pt.y - min_pt.y); // Width
        features_vec.push_back(max_pt.z - min_pt.z); // Height

        // 4. PCA eigenvalues (describing shape variance and dimensionality)
        if (cluster_cloud->size() >= 3) // PCA requires at least 3 points
        {
            pcl::PCA<pcl::PointXYZI> pca;
            pca.setInputCloud(cluster_cloud);
            Eigen::Vector3f eigenvalues = pca.getEigenValues();
            features_vec.push_back(eigenvalues[0]);
            features_vec.push_back(eigenvalues[1]);
            features_vec.push_back(eigenvalues[2]);
        }
        else
        {
            features_vec.insert(features_vec.end(), {0.0f, 0.0f, 0.0f});
        }

        // --- Finalize Feature Vector ---
        Eigen::VectorXf feature_vector = Eigen::Map<Eigen::VectorXf>(features_vec.data(), features_vec.size());

        // Pad with zeros or truncate to ensure a fixed feature dimension
        if (feature_vector.size() < target_feature_dim_)
        {
            Eigen::VectorXf padded_vector = Eigen::VectorXf::Zero(target_feature_dim_);
            padded_vector.head(feature_vector.size()) = feature_vector;
            all_cluster_features.push_back(padded_vector);
        }
        else
        {
            all_cluster_features.emplace_back(feature_vector.head(target_feature_dim_));
        }
    }
    return all_cluster_features;
}

} // namespace traction_pointcloud_annotator