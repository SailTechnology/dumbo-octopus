cmake_minimum_required(VERSION 3.16)
set(PROJECT_VER "1.0.4-depth50")
if(SDKCONFIG MATCHES "n8r8$")
    set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.n8r8.defaults")
    set(PROJECT_VER "1.0.4-depth50-n8r8")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(dumbo_controller)

