# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.5)

# Defaults for this pedestrian project; explicit CMake overrides remain supported.
set(IDF_TARGET esp32s3 CACHE STRING "Target")
set(BSP esp32_s3_eye_noglib CACHE STRING "Board")
set(DETECT_MODEL pedestrian_detect CACHE STRING "Detector component")
set(SDKCONFIG_DEFAULTS sdkconfig.bsp.esp32_s3_eye_noglib CACHE STRING "Board defaults")

set(EXTRA_COMPONENT_DIRS ../../components/who_task
                         ../../components/who_peripherals/esp_video_cxx
                         ../../components/who_peripherals/who_lcd
                         ../../components/who_frame_cap
                         ../../components/who_frame_lcd_disp
                         ../../components/who_detect
                         ../../components/who_app/who_detect_app)

add_compile_options(-fdiagnostics-color=always)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
if (NOT DEFINED BSP)
    message(FATAL_ERROR "BSP is not defined, please make sure that the environment variable IDF_EXTRA_ACTIONS_PATH is properly set.")
endif()
idf_build_set_property(DEPENDENCIES_LOCK dependencies.lock.${BSP}.${DETECT_MODEL})
project(object_detect)
