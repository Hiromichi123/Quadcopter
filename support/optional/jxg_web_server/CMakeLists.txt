cmake_minimum_required(VERSION 3.16)
project(jxg_web_server VERSION 4.0.0 LANGUAGES CXX)

# ---- C++17 ----
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ---- 默认 Release(-O2) ----
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2 -DNDEBUG" CACHE STRING "Release flags" FORCE)

# Keep generated binaries in the build tree.
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/bin")
option(JXG_BUILD_DEVICE_SERVER "Build the ROS 2 device server and its hardware integrations" ON)

# ---- 版本与构建时间(每次 cmake 配置时生成,编译进二进制) ----
string(TIMESTAMP BUILD_NUMBER "%Y%m%d-%H%M" UTC)
string(TIMESTAMP BUILD_TIMESTAMP "%Y-%m-%d %H:%M:%S UTC" UTC)
message(STATUS "Build version: ${PROJECT_VERSION} build ${BUILD_NUMBER} @ ${BUILD_TIMESTAMP}")

find_package(Threads REQUIRED)

# ---- 策略模型根目录(控制台「主控模型」页读写的地方) ----
# 默认用本仓库 policy/;若与控制仓库 jxg-robot-control 同机部署,建议配置时
# 用 -DJXG_POLICY_DIR=/home/jinjiao/jxg-robot-control/policy 指向同一目录,
# 否则控制台里切换模型不会影响正在运行的控制进程。
set(JXG_POLICY_DIR "" CACHE PATH "策略模型根目录(默认 <repo>/policy)")
if(NOT JXG_POLICY_DIR)
    set(JXG_POLICY_DIR "${CMAKE_CURRENT_SOURCE_DIR}/policy")
endif()
message(STATUS "Policy dir: ${JXG_POLICY_DIR}")

# ---- WebBridge: 内置 HTTP + WebSocket(无第三方依赖) ----
add_library(web_bridge STATIC
    src/web_bridge/web_bridge.cpp
    src/web_bridge/yolo_api.cpp)
target_include_directories(web_bridge PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src/web_bridge)
target_compile_definitions(web_bridge PRIVATE
    POLICY_DIR="${JXG_POLICY_DIR}"
    JXG_SOURCE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}"
    APP_VERSION="${PROJECT_VERSION}"
    BUILD_NUMBER="${BUILD_NUMBER}"
    BUILD_TIMESTAMP="${BUILD_TIMESTAMP}"
)
target_link_libraries(web_bridge PUBLIC Threads::Threads)
set_target_properties(web_bridge PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

if(NOT JXG_BUILD_DEVICE_SERVER)
    return()
endif()

# ---- ROS2 依赖(rclcpp / std_msgs / geometry_msgs) ----
# 大脑复用现有 micromamba ros 环境,不要求安装另一套 /opt/ros。
if(DEFINED ENV{CONDA_PREFIX} AND EXISTS "$ENV{CONDA_PREFIX}/share/rclcpp/cmake")
    list(PREPEND CMAKE_PREFIX_PATH "$ENV{CONDA_PREFIX}")
    link_directories("$ENV{CONDA_PREFIX}/lib")
    set(CMAKE_BUILD_RPATH "$ENV{CONDA_PREFIX}/lib")
    set(CMAKE_INSTALL_RPATH "$ENV{CONDA_PREFIX}/lib")
endif()
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ros2_tools REQUIRED)

# ---- 系统库(sd-bus / PTY 辅助) ----
find_package(PkgConfig REQUIRED)
pkg_check_modules(SYSTEMD REQUIRED IMPORTED_TARGET libsystemd)
find_library(UTIL_LIB util)
if(NOT UTIL_LIB)
    message(FATAL_ERROR
        "找不到 libutil.so。请安装开发包: sudo apt install -y libutil-linux")
endif()

# ---- libjpeg (相机采集并入 web_server: 解码/缩放/重编码) ----
# 用 micromamba ros 环境自带的 libjpeg, 不额外装系统开发包
find_library(JPEG_LIB NAMES jpeg HINTS "$ENV{CONDA_PREFIX}/lib")
if(NOT JPEG_LIB)
    message(FATAL_ERROR
        "找不到 libjpeg.so。大脑构建应在 micromamba ros 环境内 (CONDA_PREFIX 已设置)")
endif()
message(STATUS "JPEG lib: ${JPEG_LIB}")

# ---- libzstd (累积点云 int16 量化后再压缩, 供跨公网/4G 拉取) ----
find_library(ZSTD_LIB NAMES zstd HINTS "$ENV{CONDA_PREFIX}/lib")
if(NOT ZSTD_LIB)
    message(FATAL_ERROR "找不到 libzstd.so (micromamba ros 环境应自带)")
endif()
message(STATUS "ZSTD lib: ${ZSTD_LIB}")

# ---- Rockchip MPP (H.265 硬编推流, 源码安装至 /usr/local, 见 h265-video-plan.md §4.1) ----
# 未安装时仍可编译(H.265 端点回 503, 前端自动回退 MJPEG)
find_library(MPP_LIB NAMES rockchip_mpp HINTS /usr/local/lib)
find_path(MPP_INCLUDE_DIR NAMES rockchip/rk_mpi.h HINTS /usr/local/include)
if(MPP_LIB AND MPP_INCLUDE_DIR)
    message(STATUS "MPP lib: ${MPP_LIB}")
else()
    message(STATUS "Rockchip MPP library or headers unavailable; hardware video encoding disabled")
endif()


# ---- ALSA(交底播报播放 + 麦克风采集) ----
find_library(ALSA_LIB NAMES asound REQUIRED)

# ---- Vosk C API(离线语音识别) ----
# 运行库随 micromamba ros 环境的 vosk wheel 提供, 没有独立头文件;
# src/vosk_api.h 只声明本项目用到的稳定 C 符号。
set(VOSK_DIR "$ENV{CONDA_PREFIX}/lib/python3.12/site-packages/vosk" CACHE PATH "Directory containing libvosk")
find_library(VOSK_LIB NAMES vosk HINTS "${VOSK_DIR}")
if(NOT VOSK_LIB)
    message(FATAL_ERROR "libvosk not found. Set VOSK_DIR to the directory containing libvosk.so.")
endif()
get_filename_component(VOSK_LIBRARY_DIR "${VOSK_LIB}" DIRECTORY)

# pkg-config resolves architecture-specific include and library paths.
pkg_check_modules(GSTREAMER REQUIRED IMPORTED_TARGET
    gstreamer-1.0
    gstreamer-app-1.0
    gstreamer-sdp-1.0
    gstreamer-webrtc-1.0
)

# ---- web_server 可执行 ----
add_executable(web_server
    src/web_server_main.cpp
    src/local_api.cpp
    src/briefing_audio.cpp
    src/asr_engine.cpp
    src/h265_encoder.cpp
    src/webrtc_stream.cpp
    src/whip_stream.cpp
    src/board_ops.cpp
    src/bms_ble.cpp
    src/platform_bridge.cpp
    src/brain_proxy.cpp
)
target_include_directories(web_server PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src/web_bridge
    "$ENV{CONDA_PREFIX}/include"
    /usr/local/include
)
target_link_libraries(web_server PRIVATE
    web_bridge
    rclcpp::rclcpp
    ${std_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${ros2_tools_TARGETS}
    ${JPEG_LIB}
    ${ZSTD_LIB}
    Threads::Threads
    PkgConfig::SYSTEMD
    ${UTIL_LIB}
    PkgConfig::GSTREAMER
    ${ALSA_LIB}
    ${VOSK_LIB}
)
# libvosk.so 位于 micromamba 环境内, 运行时靠 RPATH 定位
set_target_properties(web_server PROPERTIES
    BUILD_RPATH "${VOSK_LIBRARY_DIR}"
    INSTALL_RPATH "${VOSK_LIBRARY_DIR}")
target_compile_definitions(web_server PRIVATE
    WEB_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/web"
    POLICY_DIR="${JXG_POLICY_DIR}"
    JXG_SOURCE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}"
    APP_VERSION="${PROJECT_VERSION}"
    BUILD_NUMBER="${BUILD_NUMBER}"
    BUILD_TIMESTAMP="${BUILD_TIMESTAMP}"
)

if(MPP_LIB AND MPP_INCLUDE_DIR)
    target_include_directories(web_server PRIVATE ${MPP_INCLUDE_DIR})
    target_link_libraries(web_server PRIVATE ${MPP_LIB})
    target_compile_definitions(web_server PRIVATE JXG_HAVE_MPP=1)
    # 运行期经 systemd 启动时无 LD_LIBRARY_PATH, 需把 /usr/local/lib 编进 rpath
    set_property(TARGET web_server APPEND PROPERTY BUILD_RPATH /usr/local/lib)
endif()
