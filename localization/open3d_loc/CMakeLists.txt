cmake_minimum_required(VERSION 3.8)
project(open3d_loc)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
        set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

set(CMAKE_BUILD_TYPE "Release")

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(urdf REQUIRED)
# R3：调用 fast_lio/srv/ResetPose 复位 FAST-LIO（仅恢复梯子在 LOST 时使用）
find_package(fast_lio REQUIRED)

find_package(PkgConfig REQUIRED)
pkg_check_modules(YAMLCPP REQUIRED yaml-cpp)

find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem system)

# ===========================================================================
# Open3D 自动检测 (4 层 fallback)
# 优先级: 环境变量 Open3D_DIR > ~/open3d_install (C++ 预编译包约定路径)
#         > pip 包自动探测 (仅 0.18 及以下) > CMake 默认搜索
#
# pip open3d >= 0.19 不再包含 C++ CMake 配置文件，需单独下载 devel 包:
#   wget https://github.com/isl-org/Open3D/releases/download/v0.19.0/open3d-devel-linux-x86_64-cxx11-abi-0.19.0.tar.xz
#   mkdir -p ~/open3d_install
#   tar xf open3d-devel-linux-x86_64-cxx11-abi-0.19.0.tar.xz -C ~/open3d_install --strip-components=1
# ===========================================================================
if(DEFINED ENV{Open3D_DIR})
    # 方式 1: 用户通过环境变量显式指定
    set(Open3D_DIR "$ENV{Open3D_DIR}")
    message(STATUS "Open3D: using Open3D_DIR from environment: ${Open3D_DIR}")

elseif(EXISTS "$ENV{HOME}/open3d_install/lib/cmake/Open3D/Open3DConfig.cmake")
    # 方式 2: 约定路径 ~/open3d_install (C++ 预编译包解压到此)
    set(Open3D_DIR "$ENV{HOME}/open3d_install/lib/cmake/Open3D")
    message(STATUS "Open3D: using conventional path ~/open3d_install")

else()
    # 方式 3: 自动探测 pip 安装的 Open3D (仅 0.18 及以下版本有 CMake 文件)
    set(_open3d_script
        "import open3d, os, sys, glob;"
        "pkg_dir=os.path.dirname(open3d.__file__);"
        "print('PYTHON:'+sys.executable);"
        "print('PKGDIR:'+pkg_dir);"
        "cm=os.path.join(pkg_dir,'lib','cmake','Open3D');"
        "print('CMAKEDIR:'+cm);"
        "print('EXISTS:'+str(os.path.isfile(os.path.join(cm,'Open3DConfig.cmake'))));"
        "if not os.path.isfile(os.path.join(cm,'Open3DConfig.cmake')):"
        "  hits=glob.glob(os.path.join(pkg_dir,'**','Open3DConfig.cmake'),recursive=True);"
        "  print('GLOB_HITS:'+str(hits));"
        "  if hits: print('CMAKE_FALLBACK:'+os.path.dirname(hits[0]));"
    )

    execute_process(
        COMMAND python3 -c ${_open3d_script}
        OUTPUT_VARIABLE _open3d_diag
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_VARIABLE _open3d_err
        ERROR_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE _open3d_import_result
    )

    message(STATUS "Open3D diagnostic (exit=${_open3d_import_result}):\n${_open3d_diag}")
    if(_open3d_err AND NOT _open3d_err STREQUAL "")
        message(STATUS "Open3D stderr: ${_open3d_err}")
    endif()

    set(_open3d_cmake_dir "")
    if(_open3d_import_result EQUAL 0)
        string(REGEX MATCH "CMAKE_FALLBACK:([^\n]+)" _match "${_open3d_diag}")
        if(CMAKE_MATCH_1)
            set(_open3d_cmake_dir "${CMAKE_MATCH_1}")
        else()
            string(REGEX MATCH "EXISTS:True" _exists "${_open3d_diag}")
            if(_exists)
                string(REGEX MATCH "CMAKEDIR:([^\n]+)" _match "${_open3d_diag}")
                if(CMAKE_MATCH_1)
                    set(_open3d_cmake_dir "${CMAKE_MATCH_1}")
                endif()
            endif()
        endif()
    endif()

    if(_open3d_cmake_dir)
        set(Open3D_DIR "${_open3d_cmake_dir}")
        message(STATUS "Open3D: auto-detected from pip package: ${Open3D_DIR}")
    else()
        message(FATAL_ERROR
            "Open3D: not found!\n"
            "  pip open3d 0.19+ 不含 C++ CMake 文件，需下载 C++ 开发包:\n"
            "    wget https://github.com/isl-org/Open3D/releases/download/v0.19.0/open3d-devel-linux-x86_64-cxx11-abi-0.19.0.tar.xz\n"
            "    mkdir -p ~/open3d_install\n"
            "    tar xf open3d-devel-linux-x86_64-cxx11-abi-0.19.0.tar.xz -C ~/open3d_install --strip-components=1\n"
            "  然后重新构建。或手动指定: export Open3D_DIR=/path/to/lib/cmake/Open3D"
        )
    endif()
endif()

find_package(Open3D REQUIRED)
message(STATUS "Open3D: found at ${Open3D_DIR}")

# ===========================================================================
# Fix Open3D library linking
#
# Open3D 的 Open3DTargets.cmake 硬编码了若干绝对路径依赖，这些路径在本机
# 的 C++ 预编译包 (open3d141, cxx11 ABI) 里并不成立:
#   - librt.so   : Ubuntu 22.04+ 已合并进 libc
#   - libc++.so / libc++abi.so : Open3D 官方 C++ 预编译包有 libstdc++ 与 libc++
#     两种 ABI。本仓使用的 0.19 二进制是 libc++ 构建（libOpen3D.so 导出
#     std::__1 符号，ldd 要求 libc++.so.1），链接时必须显式带上 libc++ 运行时。
# 因此统一从 imported targets 和 Open3D_LIBRARIES 中剔除这些条目，再按
# 实际存在的 libc++ 显式链接。
#
# 系统没装 libc++ 时（如本地 WSL），可把 libc++.so.1 / libc++abi.so.1 /
# libunwind.so.1 及其 .so 开发符号链接放到 <Open3D 前缀>/libcxx，下面的探测
# 会自动找到；运行时需
#   LD_LIBRARY_PATH=<Open3D 前缀>/libcxx:<Open3D 前缀>/lib
# 仅单测（test_loc_health / test_loc_incident）不需要 Open3D 与这些运行时。
# ===========================================================================

# --- 查找 libc++：系统路径 + <Open3D 前缀>/libcxx 约定目录 ---
# Open3D_DIR = <prefix>/lib/cmake/Open3D，故 ../../../ 回到 <prefix>。
set(_O3D_LIBCXX_HINTS
        /usr/lib/x86_64-linux-gnu /usr/lib /lib/x86_64-linux-gnu
        "${Open3D_DIR}/../../../libcxx")
find_library(LIBCXX_LIB NAMES libc++.so libc++.so.1 PATHS ${_O3D_LIBCXX_HINTS})
find_library(LIBCXXABI_LIB NAMES libc++abi.so libc++abi.so.1 PATHS ${_O3D_LIBCXX_HINTS})

set(O3D_LIBCXX_LIBS "")
if(LIBCXX_LIB AND "${LIBCXX_LIB}" MATCHES ".*libc\\+\\+\\.so")
        list(APPEND O3D_LIBCXX_LIBS "${LIBCXX_LIB}")
endif()
if(LIBCXXABI_LIB AND "${LIBCXXABI_LIB}" MATCHES ".*libc\\+\\+abi\\.so")
        list(APPEND O3D_LIBCXX_LIBS "${LIBCXXABI_LIB}")
endif()
if(O3D_LIBCXX_LIBS)
        message(STATUS "Open3D: linking libc++ explicitly: ${O3D_LIBCXX_LIBS}")
else()
        message(STATUS "Open3D: no libc++ on system, relying on libstdc++ (cxx11 ABI package)")
endif()

# --- 从 Open3D imported targets 中移除 librt / libc++ 绝对路径 ---
foreach(target Open3D::Open3D Open3D::3rdparty_filament Open3D::3rdparty_glfw Open3D::3rdparty_rply Open3D::3rdparty_glew)
        if(TARGET ${target})
                get_target_property(LINK_LIBS ${target} INTERFACE_LINK_LIBRARIES)

                if(LINK_LIBS)
                        set(FILTERED_LIBS "")

                        foreach(lib ${LINK_LIBS})
                                if(NOT "${lib}" MATCHES ".*librt\\.so.*" AND
                                   NOT "${lib}" MATCHES ".*libc\\+\\+\\.so.*" AND
                                   NOT "${lib}" MATCHES ".*libc\\+\\+abi\\.so.*")
                                        list(APPEND FILTERED_LIBS ${lib})
                                endif()
                        endforeach()

                        set_target_properties(${target} PROPERTIES INTERFACE_LINK_LIBRARIES "${FILTERED_LIBS}")
                endif()
        endif()
endforeach()

# --- 从 Open3D_LIBRARIES 变量中移除 librt / libc++ 绝对路径 ---
if(Open3D_LIBRARIES)
        set(FILTERED_O3D_LIBS "")

        foreach(lib ${Open3D_LIBRARIES})
                if(NOT "${lib}" MATCHES ".*librt\\.so.*" AND
                   NOT "${lib}" MATCHES ".*libc\\+\\+\\.so.*" AND
                   NOT "${lib}" MATCHES ".*libc\\+\\+abi\\.so.*")
                        list(APPEND FILTERED_O3D_LIBS ${lib})
                endif()
        endforeach()

        set(Open3D_LIBRARIES ${FILTERED_O3D_LIBS})
endif()

# 本包的 include 必须按 target 作用域给，不能用目录级 include_directories：
# Open3D 预编译包自带一份旧版 gtest 头 (include/gtest/internal/gtest-port.h)，
# 目录级 include 会泄漏进 ament_cmake_gtest 从源码编译的 gtest_vendor target，
# 让 gtest-internal-inl.h 配上旧 gtest-port.h，编译报 Int32 未声明。
set(OPEN3D_LOC_INCLUDE_DIRS
        include
        ${Open3D_INCLUDE_DIRS}
        ${PCL_INCLUDE_DIRS}
        ${OpenCV_INCLUDE_DIRS}
        ${YAMLCPP_INCLUDE_DIRS}
)

# Build open3d_registration library
add_library(open3d_registration src/open3d_registration/open3d_registration.cpp)
target_include_directories(open3d_registration PRIVATE ${OPEN3D_LOC_INCLUDE_DIRS})
target_link_libraries(open3d_registration ${Open3D_LIBRARIES} ${O3D_LIBCXX_LIBS})
ament_target_dependencies(open3d_registration
        rclcpp
        sensor_msgs
        geometry_msgs
)

# Build open3d_conversions library
add_library(open3d_conversions src/open3d_conversions/open3d_conversions.cpp)
target_include_directories(open3d_conversions PRIVATE ${OPEN3D_LOC_INCLUDE_DIRS})
target_link_libraries(open3d_conversions ${Open3D_LIBRARIES} ${O3D_LIBCXX_LIBS})
ament_target_dependencies(open3d_conversions
        rclcpp
        sensor_msgs
        geometry_msgs
        std_msgs
        tf2
        tf2_ros
        tf2_geometry_msgs
        tf2_eigen
        urdf
)

# Build global_localization_node
add_executable(global_localization_node src/global_localization.cpp)
target_include_directories(global_localization_node PRIVATE ${OPEN3D_LOC_INCLUDE_DIRS})
target_link_libraries(global_localization_node
        ${Open3D_LIBRARIES}
        ${O3D_LIBCXX_LIBS}
        open3d_registration
        open3d_conversions
        fast_lio::fast_lio__rosidl_typesupport_cpp
)
ament_target_dependencies(global_localization_node
        rclcpp
        std_msgs
        diagnostic_msgs
        geometry_msgs
        nav_msgs
        sensor_msgs
        tf2
        tf2_ros
        tf2_geometry_msgs
        tf2_eigen
        pcl_ros
        pcl_conversions
)

# Install targets
install(TARGETS
        open3d_registration
        open3d_conversions
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

install(TARGETS
        global_localization_node

        DESTINATION lib/${PROJECT_NAME}
)

# Install directories
install(DIRECTORY
        launch
        config
        rviz_cfg
        maps
        DESTINATION share/${PROJECT_NAME}/
)

# Install include directory
install(DIRECTORY include/
        DESTINATION include/${PROJECT_NAME}
)

if(BUILD_TESTING)
        find_package(ament_lint_auto REQUIRED)
        ament_lint_auto_find_test_dependencies()

        # 定位健康状态机单测：纯 C++ 头文件，不依赖 ROS/ICP/Open3D
        find_package(ament_cmake_gtest REQUIRED)
        ament_add_gtest(test_loc_health test/test_loc_health.cpp)
        target_include_directories(test_loc_health PRIVATE include)
        target_link_libraries(test_loc_health Eigen3::Eigen)

        # 事件留证单测：手写 JSON 写入器，纯 C++ 头文件
        ament_add_gtest(test_loc_incident test/test_incident_log.cpp)
        target_include_directories(test_loc_incident PRIVATE include)
        target_link_libraries(test_loc_incident Eigen3::Eigen)
endif()

ament_package()
