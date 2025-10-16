cmake_minimum_required(VERSION 3.5)
project(open3d_registration)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Open3D REQUIRED)
find_package(Threads REQUIRED)

add_library(open3d_registration SHARED
  src/open3d_registration.cpp
)
target_include_directories(open3d_registration PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(open3d_registration
  Eigen3::Eigen
  Open3D::Open3D
  Threads::Threads
)
target_compile_definitions(open3d_registration PUBLIC "OPEN3D_REGISTRATION_BUILDING_LIBRARY")

install(DIRECTORY include/ DESTINATION include)
install(TARGETS open3d_registration
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(open3d_registration)
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(Eigen3 Open3D)

ament_package()
