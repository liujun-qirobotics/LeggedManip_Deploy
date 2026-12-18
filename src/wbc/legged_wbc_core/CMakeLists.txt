cmake_minimum_required(VERSION 3.16)
project(legged_wbc_core LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(yaml-cpp REQUIRED)

get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
set(ONNXRUNTIME_ROOT "${REPO_ROOT}/third_party/installed/ort" CACHE PATH "ONNX Runtime C++ release")
find_path(ONNXRUNTIME_INCLUDE onnxruntime_cxx_api.h HINTS "${ONNXRUNTIME_ROOT}/include" NO_DEFAULT_PATH REQUIRED)
find_library(ONNXRUNTIME_LIBRARY onnxruntime HINTS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)
add_library(rl_core SHARED src/policy_core.cpp src/wbc_controller.cpp)
target_include_directories(rl_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(rl_core PRIVATE yaml-cpp "${ONNXRUNTIME_LIBRARY}")
install(DIRECTORY include/ DESTINATION include)
install(TARGETS rl_core EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  enable_testing()
  add_subdirectory(test)
endif()
target_include_directories(rl_core PRIVATE "${ONNXRUNTIME_INCLUDE}")
set_target_properties(rl_core PROPERTIES INSTALL_RPATH "${ONNXRUNTIME_ROOT}/lib")

ament_package()
