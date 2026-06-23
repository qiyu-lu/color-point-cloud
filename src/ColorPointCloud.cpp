//
// Created by bzeren on 05.10.2023.
//

#include "color_point_cloud/ColorPointCloud.hpp"

namespace color_point_cloud {
    ColorPointCloud::ColorPointCloud()
            : private_nh_("~"),
              transform_provider_ptr_(std::make_shared<TransformProvider>()) {
        ROS_INFO("ColorPointCloud node started");

        // Declare and get parameters
        {
            int image_type = 0;
            private_nh_.param("timeout_sec", timeout_sec_, 0.1);
            private_nh_.param<std::string>("point_cloud_topic", point_cloud_topic_, "/points_raw");
            private_nh_.param<std::string>("point_cloud_frame_id", point_cloud_frame_id_, "lidar");
            private_nh_.param("image_type", image_type, 0);
            private_nh_.param<std::string>("image_topic_last_name", image_topic_last_name_, "/image_raw");
            private_nh_.param<std::string>("camera_info_topic_last_name", camera_info_topic_last_name_, "/camera_info");
            private_nh_.getParam("camera_topics", camera_topics_);
            image_type_ = static_cast<ImageType>(image_type);

            for (auto &camera_topic: camera_topics_) {
                ROS_INFO("camera_topic: %s", camera_topic.c_str());
            }
        }

        // Create camera object, create subscriber to image and camera_info
        {
            for (const auto &camera_topic: camera_topics_) {
                std::string image_topic = camera_topic + image_topic_last_name_;
                std::string camera_info_topic = camera_topic + camera_info_topic_last_name_;

                CameraTypePtr camera_type_ptr = std::make_shared<CameraType>(image_topic, camera_info_topic);
                camera_type_stdmap_[camera_topic] = camera_type_ptr;

                image_subscribers_.push_back(nh_.subscribe<sensor_msgs::Image>(
                        image_topic, 5,
                        [this, camera_topic](const sensor_msgs::ImageConstPtr &msg) {
                            camera_type_stdmap_[camera_topic]->set_image_msg(msg);
                        }));

                camera_info_subscribers_.push_back(nh_.subscribe<sensor_msgs::CameraInfo>(
                        camera_info_topic, 5,
                        [this, camera_topic](const sensor_msgs::CameraInfoConstPtr &msg) {
                            camera_type_stdmap_[camera_topic]->set_camera_info(msg);
                        }));
            }
        }

        {
            point_cloud_subscriber_ = nh_.subscribe(
                    point_cloud_topic_, 1, &ColorPointCloud::point_cloud_callback, this);

            point_cloud_publisher_ = nh_.advertise<sensor_msgs::PointCloud2>("/points_color", 1);
        }

        timer_ = nh_.createTimer(ros::Duration(timeout_sec_), &ColorPointCloud::timer_callback, this);
    }

    void ColorPointCloud::timer_callback(const ros::TimerEvent &) {
        for (const auto &pair: camera_type_stdmap_) {
            if (pair.second->get_image_msg() == nullptr || pair.second->get_camera_info() == nullptr) {
                continue;
            }

            if (!pair.second->is_info_initialized()) {
                ROS_INFO("Camera info is setting: %s", pair.first.c_str());
                pair.second->set_camera_utils(pair.second->get_camera_info());
            }

            if (!pair.second->is_transform_initialized() && pair.second->is_info_initialized()) {
                std::optional<geometry_msgs::TransformStamped> transform = (*transform_provider_ptr_)(
                        pair.second->get_camera_frame_id(), point_cloud_frame_id_);
                if (!transform.has_value()) {
                    continue;
                }
                pair.second->set_lidar_to_camera_matrix(transform.value());
                pair.second->set_lidar_to_camera_projection_matrix();
            }
        }
    }

    void ColorPointCloud::point_cloud_callback(const sensor_msgs::PointCloud2ConstPtr &msg) {

        sensor_msgs::PointCloud2 cloud_color_msg;
        std::for_each(camera_type_stdmap_.begin(), camera_type_stdmap_.end(),
                      [this, &cloud_color_msg, msg](std::pair<std::string, CameraTypePtr> pair) {
                          if (pair.second->get_image_msg() == nullptr || pair.second->get_camera_info() == nullptr ||
                              !pair.second->is_info_initialized() || !pair.second->is_transform_initialized()) {
                              ROS_INFO_THROTTLE(
                                      2.0,
                                      "Cannot project camera %s: waiting for image, camera info, or transform",
                                      pair.first.c_str());
                              return;
                          }
                          pair.second->set_cv_image(pair.second->get_image_msg(), image_type_);

                          sensor_msgs::PointCloud2Modifier modifier(cloud_color_msg);
                          modifier.setPointCloud2Fields(6, "x", 1, sensor_msgs::PointField::FLOAT32, "y", 1,
                                                        sensor_msgs::PointField::FLOAT32, "z", 1,
                                                        sensor_msgs::PointField::FLOAT32, "rgb", 1,
                                                        sensor_msgs::PointField::FLOAT32, "ring", 1,
                                                        sensor_msgs::PointField::UINT16, "intensity", 1,
                                                        sensor_msgs::PointField::FLOAT32);
                          modifier.resize(msg->width * msg->height);

                          sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_color_msg, "x");
                          sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_color_msg, "y");
                          sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_color_msg, "z");
                          sensor_msgs::PointCloud2Iterator<uint8_t> iter_r(cloud_color_msg, "r");
                          sensor_msgs::PointCloud2Iterator<uint8_t> iter_g(cloud_color_msg, "g");
                          sensor_msgs::PointCloud2Iterator<uint8_t> iter_b(cloud_color_msg, "b");
                          sensor_msgs::PointCloud2Iterator<uint16_t> iter_ring(cloud_color_msg, "ring");
                          sensor_msgs::PointCloud2Iterator<float> iter_intensity(cloud_color_msg, "intensity");

                          pc2_combiner::PointCloudConst cloud{*msg};
                          for (size_t i = 0; i < cloud.getPointCount(); ++i) {
                              pc2_combiner::Point point{cloud.getCurrentPoint()};

                              Eigen::Vector4d point4d(point.x, point.y, point.z, 1.0);

                              Eigen::Vector3d point3d_transformed_camera =
                                      pair.second->get_lidar_to_camera_projection_matrix() * point4d;

                              Eigen::Vector2d point2d_transformed_camera = Eigen::Vector2d(
                                      point3d_transformed_camera[0] / point3d_transformed_camera[2],
                                      point3d_transformed_camera[1] / point3d_transformed_camera[2]);

                              double x = point2d_transformed_camera[0];
                              double y = point2d_transformed_camera[1];

                              if (x < 0 || x > pair.second->get_image_width() || y < 0 ||
                                  y > pair.second->get_image_height() ||
                                  point3d_transformed_camera[2] < 0) {

                                  iter_x[0] = point.x;
                                  iter_y[0] = point.y;
                                  iter_z[0] = point.z;
                                  iter_ring[0] = point.ring;
                                  iter_intensity[0] = point.intensity;

                              } else {
                                  cv::Vec3d color = pair.second->get_cv_image().at<cv::Vec3b>(cv::Point(x, y));
                                  cv::Scalar color_scalar(color[0], color[1], color[2]);

                                  iter_x[0] = point.x;
                                  iter_y[0] = point.y;
                                  iter_z[0] = point.z;
                                  iter_ring[0] = point.ring;
                                  iter_intensity[0] = point.intensity;

                                  if (pair.second->get_image_msg()->encoding == "rgb8") {
                                      iter_r[0] = color[0];
                                      iter_g[0] = color[1];
                                      iter_b[0] = color[2];
                                  } else if (pair.second->get_image_msg()->encoding == "bgr8") {
                                      iter_r[0] = color[2];
                                      iter_g[0] = color[1];
                                      iter_b[0] = color[0];
                                  } else {
                                      iter_r[0] = color[2];
                                      iter_g[0] = color[1];
                                      iter_b[0] = color[0];
                                  }
                              }

                              ++iter_x;
                              ++iter_y;
                              ++iter_z;
                              ++iter_r;
                              ++iter_g;
                              ++iter_b;
                              ++iter_ring;
                              ++iter_intensity;

                              cloud.nextPoint();
                          }
//                          cv::imshow(pair.first, pair.second->get_cv_image());
//                          cv::waitKey(1);
                      });

        cloud_color_msg.header = msg->header;
        cloud_color_msg.height = 1;
        cloud_color_msg.width = msg->width * msg->height;
        point_cloud_publisher_.publish(cloud_color_msg);
    }


} // namespace color_point_cloud
