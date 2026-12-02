cmake_minimum_required(VERSION 3.16)
project(cmpe249_localization LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(ORB_SLAM3_ROOT "/opt/cmpe249/third_party/ORB_SLAM3" CACHE PATH "Pinned ORB-SLAM3 checkout")
find_package(OpenCV 4.4 REQUIRED)
find_package(Eigen3 3.1 REQUIRED)
find_package(Pangolin REQUIRED)
find_package(Threads REQUIRED)
find_library(ORB_SLAM3_LIBRARY NAMES ORB_SLAM3 PATHS "${ORB_SLAM3_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)
foreach(adapter stereo_runner orb_stream)
add_executable(${adapter} src/${adapter}.cpp)
target_include_directories(${adapter} PRIVATE
  "${ORB_SLAM3_ROOT}" "${ORB_SLAM3_ROOT}/include"
  "${ORB_SLAM3_ROOT}/include/CameraModels" "${ORB_SLAM3_ROOT}/Thirdparty/Sophus"
  ${OpenCV_INCLUDE_DIRS} ${Pangolin_INCLUDE_DIRS})
target_link_libraries(${adapter} PRIVATE
  ${ORB_SLAM3_LIBRARY} ${OpenCV_LIBS} ${Pangolin_LIBRARIES} Eigen3::Eigen Threads::Threads)
set_target_properties(${adapter} PROPERTIES BUILD_RPATH "${ORB_SLAM3_ROOT}/lib;${ORB_SLAM3_ROOT}/Thirdparty/DBoW2/lib;${ORB_SLAM3_ROOT}/Thirdparty/g2o/lib")
target_compile_options(${adapter} PRIVATE -Wall -Wextra -march=native)
endforeach()
