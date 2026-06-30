cmake_minimum_required(VERSION 3.4.1)
project(pose_demo)

# ============================================================================
# 交叉编译配置 (PC/虚拟机端编译ARM64程序)
# 用法: cmake .. -DCROSS_COMPILE=ON
# ============================================================================
option(CROSS_COMPILE "Enable cross compilation for RK3568 (aarch64)" OFF)

if(CROSS_COMPILE)
    message(STATUS "=== Cross compilation mode for RK3568 (aarch64) ===")
    set(CMAKE_SYSTEM_NAME Linux)
    set(CMAKE_SYSTEM_PROCESSOR aarch64)
    set(CMAKE_C_COMPILER aarch64-linux-gnu-gcc)
    set(CMAKE_CXX_COMPILER aarch64-linux-gnu-g++)
    set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
    set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
    set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
endif()

add_definitions("-Wall -g -DRK_HW_ACCEL_ENABLED")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "-pthread")

# ============================================================================
# 项目路径
# ============================================================================
set(PROJECT_ROOT ${CMAKE_CURRENT_SOURCE_DIR})

# MPP SDK 路径
set(MPP_ROOT ${PROJECT_ROOT}/MPP)
set(MPP_INC ${MPP_ROOT}/mpp/include)
set(MPP_LIB ${MPP_ROOT}/lib)
set(OSAL_INC ${MPP_ROOT}/osal/inc)

# OpenCV 路径
set(OPENCV_ROOT ${MPP_ROOT}/opencv4-1)
set(OPENCV_INC ${OPENCV_ROOT}/include/opencv4)
set(OPENCV_LIB ${OPENCV_ROOT}/lib)

# eXosip2/libosip2 路径
set(EXOSIP_ROOT ${PROJECT_ROOT}/install)
set(EXOSIP_INC ${EXOSIP_ROOT}/include)
set(EXOSIP_LIB ${EXOSIP_ROOT}/lib)

# FFmpeg 路径
set(FFMPEG_ROOT ${PROJECT_ROOT}/install/ffmpeg)
set(FFMPEG_INC ${FFMPEG_ROOT}/include)
set(FFMPEG_LIB ${FFMPEG_ROOT}/lib)

# OpenSSL 路径
set(OPENSSL_ROOT ${PROJECT_ROOT}/install/openssl)
set(OPENSSL_INC ${OPENSSL_ROOT}/include)
set(OPENSSL_LIB ${OPENSSL_ROOT}/lib)

# zlib 路径
set(ZLIB_ROOT ${PROJECT_ROOT}/install/zlib)
set(ZLIB_INC ${ZLIB_ROOT}/include)
set(ZLIB_LIB ${ZLIB_ROOT}/lib)

# RKNN SDK 路径 (姿态估计)
set(RKNN_ROOT ${PROJECT_ROOT}/rknn)
set(RKNN_INC ${RKNN_ROOT}/include)
set(RKNN_LIB ${RKNN_ROOT}/lib)

# RGA 路径 (硬件加速图像处理)
set(RGA_ROOT ${PROJECT_ROOT}/rga)
set(RGA_INC ${RGA_ROOT}/include)
set(RGA_LIB ${RGA_ROOT}/lib)

# ============================================================================
# 头文件目录
# ============================================================================
include_directories(
    ${PROJECT_ROOT}
    ${MPP_INC}
    ${OSAL_INC}
    ${OPENCV_INC}
    ${EXOSIP_INC}
    ${EXOSIP_INC}/eXosip2
    ${FFMPEG_INC}
    ${OPENSSL_INC}
    ${ZLIB_INC}
    ${RKNN_INC}
    ${RGA_INC}
)

# ============================================================================
# 库文件目录
# ============================================================================
link_directories(
    ${MPP_LIB}
    ${OPENCV_LIB}
    ${EXOSIP_LIB}
    ${FFMPEG_LIB}
    ${OPENSSL_LIB}
    ${ZLIB_LIB}
    ${RKNN_LIB}
    ${RGA_LIB}
)

# ============================================================================
# 输出目录
# ============================================================================
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_ROOT}/build)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${PROJECT_ROOT}/build)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_ROOT}/build)

# ============================================================================
# OpenCV 库
# ============================================================================
set(LIB_OPENCV opencv_highgui opencv_imgproc opencv_core opencv_imgcodecs opencv_videoio opencv_video)

# ============================================================================
# 动态库目标
# ============================================================================
add_library(demo SHARED
    test.cc
    decode.cc
    gb28181.cc
    others.cc
    push.cc
    pose_estimator.cc
    encode_optimized.cc
    rk_hw_accel.cc
    rk_hw_accel.cc
    mpp_decoder.cc
    motion_smoother.cc
)

target_link_libraries(demo
    rockchip_mpp
    eXosip2
    osip2
    osipparser2
    ssl
    crypto
    z
    rknnrt
    rga
    ${LIB_OPENCV}
)

# ============================================================================
# 可执行文件目标
# ============================================================================
add_executable(gb28181_pose_demo
    main.cc
)

target_link_libraries(gb28181_pose_demo
    demo
    avcodec
    avformat
    avutil
    swscale
    ssl
    crypto
    z
    pthread
)