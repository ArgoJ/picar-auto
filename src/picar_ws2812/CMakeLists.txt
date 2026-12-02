cmake_minimum_required(VERSION 3.20)
project(picar_ws2812)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(ws2812_mode_node src/ws2812_mode_node.cpp)
target_include_directories(ws2812_mode_node PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(ws2812_mode_node
    rclcpp::rclcpp
    sensor_msgs::sensor_msgs
    std_msgs::std_msgs
    std_srvs::std_srvs
)

install(TARGETS ws2812_mode_node
    DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
    DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(test_ws2812_mode_node test/test_ws2812_mode_node.py)
endif()

ament_package()
