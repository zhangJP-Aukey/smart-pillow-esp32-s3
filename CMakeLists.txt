cmake_minimum_required(VERSION 3.16)
set(IDF_TARGET "esp32s3" CACHE STRING "Matrix pillow MCU")
# Build only the new entry point and its explicit dependency closure.
# All application components now use the consolidated layer directories.
set(COMPONENTS main)
# 切换功能宏时重新计算组件依赖。
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/components/algorithm/posture_service.h")
# 版本值仅在公共头文件定义；读取后同步给ESP-IDF应用描述及OTA校验。
set(pillow_version_header "${CMAKE_CURRENT_SOURCE_DIR}/components/system/pillow_version.h")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${pillow_version_header}")
foreach(pillow_version_part MAJOR MINOR PATCH)
    file(STRINGS "${pillow_version_header}" pillow_version_line
        REGEX "^#define PILLOW_FW_VERSION_${pillow_version_part} [0-9]+$")
    list(LENGTH pillow_version_line pillow_version_count)
    if(NOT pillow_version_count EQUAL 1)
        message(FATAL_ERROR "Expected one numeric PILLOW_FW_VERSION_${pillow_version_part} in pillow_version.h")
    endif()
    string(REGEX REPLACE ".* ([0-9]+)$" "\\1"
        pillow_version_${pillow_version_part} "${pillow_version_line}")
endforeach()
set(PROJECT_VER "V${pillow_version_MAJOR}.${pillow_version_MINOR}.${pillow_version_PATCH}")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(smart_pillow_S3)

# Package only after all flash images have been generated successfully.
idf_build_get_property(pillow_python PYTHON)
idf_build_get_property(pillow_build_dir BUILD_DIR)
add_custom_target(export_firmware ALL
    COMMAND "${pillow_python}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/export_firmware.py"
            --build-dir "${pillow_build_dir}"
            --output-dir "${CMAKE_CURRENT_SOURCE_DIR}/bin"
    DEPENDS gen_project_binary bootloader partition_table_bin app_check_size
    COMMENT "Exporting individual and merged firmware images to bin/"
    VERBATIM
)
