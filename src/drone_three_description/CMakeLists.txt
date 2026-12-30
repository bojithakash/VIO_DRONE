cmake_minimum_required(VERSION 3.8)
project(drone_three_description)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY urdf launch DESTINATION share/${PROJECT_NAME})
# The two YAML files live at the workspace root (single source of truth) and are installed with the package.
install(FILES
  ${CMAKE_CURRENT_SOURCE_DIR}/../../config/drone_three.yaml
  ${CMAKE_CURRENT_SOURCE_DIR}/../../config/camera_extrinsics.yaml
  DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_description test
    ENV DRONE_THREE_CONFIG_DIR=${CMAKE_CURRENT_SOURCE_DIR}/../../config
    TIMEOUT 120)
endif()

ament_package()
