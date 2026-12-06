cmake_minimum_required( VERSION 3.10 )

project( sensor_model )

set( CMAKE_BUILD_TYPE "Debug" )
set( CMAKE_CXX_FLAGS "-std=c++17 -O3 -Wall" )
set( CMAKE_EXPORT_COMPILE_COMMANDS ON )
set( CMAKE_CXX_STANDARD 20 )

# Add slam utility.
set( SLAM_UTILITY_PATH ${PROJECT_SOURCE_DIR}/../Slam_Utility )
if( NOT TARGET lib_stack_backward )
    add_subdirectory( ${SLAM_UTILITY_PATH}/3rd_libraries/backward ${PROJECT_SOURCE_DIR}/build/lib_stack_backward )
endif()

# Add visualizor.
set( VISUALIZOR_PATH ${PROJECT_SOURCE_DIR}/../Visualizor2D )
if( NOT TARGET lib_2d_visualizor )
    add_subdirectory( ${VISUALIZOR_PATH}/src ${PROJECT_SOURCE_DIR}/build/lib_2d_visualizor )
endif()
set( VISUALIZOR_PATH ${PROJECT_SOURCE_DIR}/../Visualizor3D )
if( NOT TARGET lib_3d_visualizor )
    add_subdirectory( ${VISUALIZOR_PATH}/src ${PROJECT_SOURCE_DIR}/build/lib_3d_visualizor )
endif()

# Add feature point/line detector and feature descriptor.
set( FEATURE_DETECTOR_PATH ${PROJECT_SOURCE_DIR}/../Feature_Detector )
if( NOT TARGET lib_feature_point_detector )
add_subdirectory( ${FEATURE_DETECTOR_PATH}/src/feature_point_detector ${PROJECT_SOURCE_DIR}/build/lib_feature_point_detector )
endif()

# Add sensors model.
set( SENSOR_MODEL_PATH ${PROJECT_SOURCE_DIR}/../Sensor_Model )
if( NOT TARGET lib_camera_model )
    add_subdirectory( ${SENSOR_MODEL_PATH}/src/camera ${PROJECT_SOURCE_DIR}/build/lib_camera_model )
endif()
if( NOT TARGET lib_virtual_camera_model )
    add_subdirectory( ${SENSOR_MODEL_PATH}/src/virtual_camera ${PROJECT_SOURCE_DIR}/build/lib_virtual_camera_model )
endif()
if( NOT TARGET lib_imu_model )
    add_subdirectory( ${SENSOR_MODEL_PATH}/src/imu ${PROJECT_SOURCE_DIR}/build/lib_imu_model )
endif()
if( NOT TARGET lib_gnss_model )
    add_subdirectory( ${SENSOR_MODEL_PATH}/src/gnss ${PROJECT_SOURCE_DIR}/build/lib_gnss_model )
endif()
if( NOT TARGET lib_wheel_odom_model )
    add_subdirectory( ${SENSOR_MODEL_PATH}/src/wheel_odom ${PROJECT_SOURCE_DIR}/build/lib_wheel_odom_model )
endif()
if( NOT TARGET lib_lidar_model )
    add_subdirectory( ${SENSOR_MODEL_PATH}/src/lidar ${PROJECT_SOURCE_DIR}/build/lib_lidar_model )
endif()
if( NOT TARGET lib_magn_model )
    add_subdirectory( ${SENSOR_MODEL_PATH}/src/magn ${PROJECT_SOURCE_DIR}/build/lib_magn_model )
endif()
if( NOT TARGET lib_baro_model )
    add_subdirectory( ${SENSOR_MODEL_PATH}/src/baro ${PROJECT_SOURCE_DIR}/build/lib_baro_model )
endif()
if( NOT TARGET lib_tof_model )
    add_subdirectory( ${SENSOR_MODEL_PATH}/src/tof ${PROJECT_SOURCE_DIR}/build/lib_tof_model )
endif()
if( NOT TARGET lib_visual_measure )
    add_subdirectory( ${SENSOR_MODEL_PATH}/src/visual_measure ${PROJECT_SOURCE_DIR}/build/lib_visual_measure )
endif()
if( NOT TARGET lib_radar_model )
    add_subdirectory( ${SENSOR_MODEL_PATH}/src/radar ${PROJECT_SOURCE_DIR}/build/lib_radar_model )
endif()

# Add image painter.
set( IMAGE_PAINTER_PATH ${PROJECT_SOURCE_DIR}/../Image_Painter )
if( NOT TARGET lib_image_painter )
    add_subdirectory( ${IMAGE_PAINTER_PATH}/src ${PROJECT_SOURCE_DIR}/build/lib_image_painter )
endif()

# Create executable target to test camera model.
add_executable( test_camera_model
    test/test_camera_model.cpp
)
target_link_libraries( test_camera_model
    lib_2d_visualizor
    lib_feature_point_detector
    lib_camera_model
)

# Create executable target to test virtual camera model.
add_executable( test_virtual_camera_model
    test/test_virtual_camera_model.cpp
)
target_link_libraries( test_virtual_camera_model
    lib_2d_visualizor
    lib_image_painter
    lib_camera_model
    lib_virtual_camera_model
    lib_stack_backward
)

# Create executable target to test imu model.
add_executable( test_imu_model
    test/test_imu_model.cpp
)
target_link_libraries( test_imu_model
    lib_imu_model
)

# Create executable target to test gnss model.
add_executable( test_gnss_model
    test/test_gnss_model.cpp
)
target_link_libraries( test_gnss_model
    lib_gnss_model
    lib_3d_visualizor
)

# Create executable target to test wheel odom model.
add_executable( test_wheel_odom_model
    test/test_wheel_odom_model.cpp
)
target_link_libraries( test_wheel_odom_model
    lib_wheel_odom_model
    lib_3d_visualizor
)

# Create executable target to test lidar model.
add_executable( test_lidar_model
    test/test_lidar_model.cpp
)
target_link_libraries( test_lidar_model
    lib_lidar_model
    lib_3d_visualizor
)

# Create executable target to test magnetometer model.
add_executable( test_magn_model
    test/test_magn_model.cpp
)
target_link_libraries( test_magn_model
    lib_magn_model
)

# Create executable target to test barometer model.
add_executable( test_baro_model
    test/test_baro_model.cpp
)
target_link_libraries( test_baro_model
    lib_baro_model
)
