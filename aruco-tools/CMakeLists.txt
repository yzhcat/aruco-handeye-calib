cmake_minimum_required(VERSION 3.8)
project(aruco_standalone)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

# ---- OpenCV + Eigen3 ----
find_package(OpenCV 4.2.0 REQUIRED)
find_package(Eigen3 REQUIRED)

# ---- Paths to aruco library sources ----
set(ARUCO_SRC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/aruco/src/aruco)
set(ARUCO_INC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/aruco/include/aruco)

# ---- Compile as single executable with all aruco sources ----
add_executable(aruco_standalone
    aruco_standalone.cpp
    ${ARUCO_SRC_DIR}/cameraparameters.cpp
    ${ARUCO_SRC_DIR}/cvdrawingutils.cpp
    ${ARUCO_SRC_DIR}/debug.cpp
    ${ARUCO_SRC_DIR}/dictionary.cpp
    ${ARUCO_SRC_DIR}/dictionary_based.cpp
    ${ARUCO_SRC_DIR}/fractaldetector.cpp
    ${ARUCO_SRC_DIR}/ippe.cpp
    ${ARUCO_SRC_DIR}/marker.cpp
    ${ARUCO_SRC_DIR}/markerdetector.cpp
    ${ARUCO_SRC_DIR}/markerdetector_impl.cpp
    ${ARUCO_SRC_DIR}/markerlabeler.cpp
    ${ARUCO_SRC_DIR}/markermap.cpp
    ${ARUCO_SRC_DIR}/posetracker.cpp
    ${ARUCO_SRC_DIR}/fractallabelers/fractallabeler.cpp
    ${ARUCO_SRC_DIR}/fractallabelers/fractalmarker.cpp
    ${ARUCO_SRC_DIR}/fractallabelers/fractalmarkerset.cpp
    ${ARUCO_SRC_DIR}/fractallabelers/fractalposetracker.cpp
)

target_include_directories(aruco_standalone PRIVATE
    ${ARUCO_INC_DIR}
    # ${ARUCO_INC_DIR}/aruco  # for internal aruco includes like "cameraparameters.h"
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
)

target_link_libraries(aruco_standalone ${OpenCV_LIBRARIES})

# Suppress warnings from third-party aruco sources
target_compile_options(aruco_standalone PRIVATE -w)
