cmake_minimum_required(VERSION 3.16)
set(IDF_TARGET "esp32s3" CACHE STRING "Matrix pillow MCU")
# Build only the new entry point and its explicit dependency closure.
# All application components now use the consolidated layer directories.
set(COMPONENTS main)
set(PROJECT_VER "0.2.0")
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
