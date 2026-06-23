//
// Created by bzeren on 05.10.2023.
//

#include "color_point_cloud/ColorPointCloud.hpp"

int main(int argc, char **argv) {
    ros::init(argc, argv, "color_point_cloud");
    color_point_cloud::ColorPointCloud node;
    ros::spin();
    return 0;
}
