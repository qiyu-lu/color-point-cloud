//
// Created by bzeren on 05.10.2023.
//

#pragma once

#include <optional>

#include <ros/ros.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <geometry_msgs/TransformStamped.h>

namespace color_point_cloud {
    class TransformProvider {
    public:
        TransformProvider() {
            tf_buffer_ = std::make_unique<tf2_ros::Buffer>();
            tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
        }

        std::optional<geometry_msgs::TransformStamped> operator()(const std::string &target_frame,
                                                                  const std::string &source_frame) const {
            std::optional<geometry_msgs::TransformStamped> transform_stamped;
            try {
                transform_stamped = tf_buffer_->lookupTransform(target_frame, source_frame, ros::Time(0));
            } catch (tf2::TransformException &ex) {
                ROS_WARN_THROTTLE(2.0, "Transform lookup failed: %s", ex.what());
                return std::nullopt;
            }
            return transform_stamped;
        }

    private:
        std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    };

    typedef std::shared_ptr<TransformProvider> TransformProviderPtr;
    typedef std::shared_ptr<const TransformProvider> TransformProviderConstPtr;

} // namespace color_point_cloud
