cmake_minimum_required(VERSION 3.0.2)
project(color_point_cloud)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(catkin REQUIRED COMPONENTS
        roscpp
        sensor_msgs
        geometry_msgs
        cv_bridge
        tf2
        tf2_ros
        tf2_eigen
)

catkin_package(
        INCLUDE_DIRS include
        CATKIN_DEPENDS roscpp sensor_msgs geometry_msgs cv_bridge tf2 tf2_ros tf2_eigen
)

include_directories(
        include
        ${catkin_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
        ${EIGEN3_INCLUDE_DIRS}
)

add_executable(color_point_cloud
        src/color_point_cloud_node.cpp
        src/ColorPointCloud.cpp)

target_link_libraries(color_point_cloud
        ${catkin_LIBRARIES}
        ${OpenCV_LIBRARIES}
        ${EIGEN3_LIBRARIES}
)

install(DIRECTORY
        launch
        config
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})

install(TARGETS color_point_cloud
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
