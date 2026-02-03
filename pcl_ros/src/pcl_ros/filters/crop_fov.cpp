/*
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2010, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * $Id: crop_fov.cpp
 *
 */

#include "pcl_ros/filters/crop_fov.hpp"

#include <pcl/point_types.h>

#include <cmath>

pcl_ros::CropFov::CropFov(const rclcpp::NodeOptions & options) : Filter("CropFovNode", options)
{
  // This both declares and initializes the input and output frames
  use_frame_params();

  rcl_interfaces::msg::ParameterDescriptor h_fov_desc;
  h_fov_desc.name = "h_fov";
  h_fov_desc.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  h_fov_desc.description = "Horizontal FOV in degrees.";
  {
    rcl_interfaces::msg::FloatingPointRange float_range;
    float_range.from_value = 0.0;
    float_range.to_value = 360.0;
    h_fov_desc.floating_point_range.push_back(float_range);
  }
  declare_parameter(h_fov_desc.name, rclcpp::ParameterValue(90.0), h_fov_desc);

  rcl_interfaces::msg::ParameterDescriptor v_fov_desc;
  v_fov_desc.name = "v_fov";
  v_fov_desc.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  v_fov_desc.description = "Vertical FOV in degrees.";
  {
    rcl_interfaces::msg::FloatingPointRange float_range;
    float_range.from_value = 0.0;
    float_range.to_value = 360.0;
    v_fov_desc.floating_point_range.push_back(float_range);
  }
  declare_parameter(v_fov_desc.name, rclcpp::ParameterValue(90.0), v_fov_desc);

  rcl_interfaces::msg::ParameterDescriptor min_z_desc;
  min_z_desc.name = "min_z";
  min_z_desc.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  min_z_desc.description = "Near clipping plane distance.";
  {
    rcl_interfaces::msg::FloatingPointRange float_range;
    float_range.from_value = 0.0;
    float_range.to_value = 1000.0;
    min_z_desc.floating_point_range.push_back(float_range);
  }
  declare_parameter(min_z_desc.name, rclcpp::ParameterValue(0.0), min_z_desc);

  rcl_interfaces::msg::ParameterDescriptor max_z_desc;
  max_z_desc.name = "max_z";
  max_z_desc.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  max_z_desc.description = "Far clipping plane distance.";
  {
    rcl_interfaces::msg::FloatingPointRange float_range;
    float_range.from_value = 0.0;
    float_range.to_value = 1000.0;
    max_z_desc.floating_point_range.push_back(float_range);
  }
  declare_parameter(max_z_desc.name, rclcpp::ParameterValue(100.0), max_z_desc);

  rcl_interfaces::msg::ParameterDescriptor keep_organized_desc;
  keep_organized_desc.name = "keep_organized";
  keep_organized_desc.type = rcl_interfaces::msg::ParameterType::PARAMETER_BOOL;
  keep_organized_desc.description =
    "Set whether the filtered points should be kept and set to NaN, "
    "or removed from the PointCloud, thus potentially breaking its organized structure.";
  declare_parameter(keep_organized_desc.name, rclcpp::ParameterValue(false), keep_organized_desc);

  rcl_interfaces::msg::ParameterDescriptor negative_desc;
  negative_desc.name = "negative";
  negative_desc.type = rcl_interfaces::msg::ParameterType::PARAMETER_BOOL;
  negative_desc.description = "Set whether the inliers should be returned (true) or the outliers (false).";
  declare_parameter(negative_desc.name, rclcpp::ParameterValue(false), negative_desc);

  const std::vector<std::string> param_names{
    h_fov_desc.name,     v_fov_desc.name,          min_z_desc.name,
    max_z_desc.name, keep_organized_desc.name, negative_desc.name,
  };

  callback_handle_ = add_on_set_parameters_callback(std::bind(&CropFov::config_callback, this, std::placeholders::_1));

  config_callback(get_parameters(param_names));

  createPublishers();
}

void pcl_ros::CropFov::filter(
  const PointCloud2::ConstSharedPtr & input, const IndicesPtr & indices, PointCloud2 & output)
{
  std::lock_guard<std::mutex> lock(mutex_);
  pcl::PCLPointCloud2::Ptr pcl_input(new pcl::PCLPointCloud2);
  pcl_conversions::toPCL(*(input), *(pcl_input));

  // Convert to PointCloud<PointXYZ> for geometric check
  pcl::PointCloud<pcl::PointXYZ> cloud;
  pcl::fromPCLPointCloud2(*pcl_input, cloud);

  pcl::PointIndices::Ptr inliers(new pcl::PointIndices);

  if (indices) {
    for (const auto & idx : *indices) {
      if (idx < 0 || idx >= static_cast<int>(cloud.points.size())) continue;
      const auto & pt = cloud.points[idx];
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;

      if (pt.z > min_z_ && pt.z < max_z_) {
        double angle_h = std::atan2(pt.x, pt.z);
        double angle_v = std::atan2(pt.y, pt.z);

        if (std::abs(angle_h) < h_fov_ / 2.0 && std::abs(angle_v) < v_fov_ / 2.0) {
          inliers->indices.push_back(idx);
        }
      }
    }
  } else {
    for (size_t i = 0; i < cloud.points.size(); ++i) {
      const auto & pt = cloud.points[i];
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;

      if (pt.z > min_z_ && pt.z < max_z_) {
        double angle_h = std::atan2(pt.x, pt.z);
        double angle_v = std::atan2(pt.y, pt.z);

        if (std::abs(angle_h) < h_fov_ / 2.0 && std::abs(angle_v) < v_fov_ / 2.0) {
          inliers->indices.push_back(static_cast<int>(i));
        }
      }
    }
  }

  impl_.setInputCloud(pcl_input);
  impl_.setIndices(inliers);
  impl_.setNegative(negative_);
  impl_.setKeepOrganized(keep_organized_);

  pcl::PCLPointCloud2 pcl_output;
  impl_.filter(pcl_output);
  pcl_conversions::moveFromPCL(pcl_output, output);
}

rcl_interfaces::msg::SetParametersResult pcl_ros::CropFov::config_callback(
  const std::vector<rclcpp::Parameter> & params)
{
  std::lock_guard<std::mutex> lock(mutex_);

  for (const rclcpp::Parameter & param : params) {
    if (param.get_name() == "h_fov") {
      h_fov_ = param.as_double();
    }
    if (param.get_name() == "v_fov") {
      v_fov_ = param.as_double();
    }
    if (param.get_name() == "min_z") {
      min_z_ = param.as_double();
    }
    if (param.get_name() == "max_z") {
      max_z_ = param.as_double();
    }
    if (param.get_name() == "negative") {
      negative_ = param.as_bool();
    }
    if (param.get_name() == "keep_organized") {
      keep_organized_ = param.as_bool();
    }
  }

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  return result;
}

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(pcl_ros::CropFov)
