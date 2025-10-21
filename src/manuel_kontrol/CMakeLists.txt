cmake_minimum_required(VERSION 3.8)
project(manuel_kontrol)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

find_package(nav_msgs REQUIRED)
find_package(turtlesim REQUIRED)
find_package(ament_lint_auto)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

include_directories(
  include
)

add_executable(publisher_manuel src/publisher_manuel.cpp)
target_link_libraries(publisher_manuel sfml-window sfml-system)

ament_target_dependencies(publisher_manuel rclcpp geometry_msgs)

install(TARGETS
  publisher_manuel
  DESTINATION lib/${PROJECT_NAME}
)

# Path publisher executable
add_executable(path_builder src/path_builder.cpp)
ament_target_dependencies(path_builder rclcpp geometry_msgs nav_msgs turtlesim)
target_link_libraries(path_builder sfml-window sfml-system)

install(TARGETS
  path_builder
  DESTINATION lib/${PROJECT_NAME}
)

# Stanley controller test node (subscribes to path and turtle pose)
add_executable(stanley_publisher src/stanley_publisher.cpp)
ament_target_dependencies(stanley_publisher rclcpp geometry_msgs nav_msgs turtlesim)

install(TARGETS
  stanley_publisher
  DESTINATION lib/${PROJECT_NAME}
)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
