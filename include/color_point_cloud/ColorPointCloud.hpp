//
// Created by bzeren on 05.10.2023.
//

#pragma once

#include "color_point_cloud/data_type/Camera.hpp"
#include "color_point_cloud/data_type/PointCloudType.hpp"
#include "color_point_cloud/utils/TransformeProvider.hpp"

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>

#include <opencv2/opencv.hpp>

namespace color_point_cloud {
    class ColorPointCloud {
    public:
        ColorPointCloud();

    private:
        ros::NodeHandle nh_;
        ros::NodeHandle private_nh_;

        ros::Timer timer_;
        ros::Subscriber point_cloud_subscriber_;
        ros::Publisher point_cloud_publisher_;

        double timeout_sec_;

        std::string point_cloud_topic_;

        std::string point_cloud_frame_id_;

        ImageType image_type_;

        std::string image_topic_last_name_;

        std::string camera_info_topic_last_name_;

        std::vector<std::string> camera_topics_;

        std::map<std::string, CameraTypePtr> camera_type_stdmap_;

        std::vector<ros::Subscriber> image_subscribers_;
        std::vector<ros::Subscriber> camera_info_subscribers_;

        void timer_callback(const ros::TimerEvent &);

        void point_cloud_callback(const sensor_msgs::PointCloud2ConstPtr &msg);

        TransformProviderPtr transform_provider_ptr_;
    };
} // namespace color_point_cloud
