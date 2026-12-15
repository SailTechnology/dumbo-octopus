cmake_minimum_required(VERSION 3.16)
set(PROJECT_VER "1.2.4-forward60-reverse")
if(SDKCONFIG MATCHES "n8r8$")
    set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.n8r8.defaults")
    set(PROJECT_VER "1.2.4-forward60-reverse-n8r8")
    add_compile_definitions(BOARD_PROFILE_N8R8=1)
    if(DUMBO_OTA_RECOVERY_FROM_105)
        # The misbuilt 1.0.5 receiver rejects the N8R8 version suffix.
        # Keep the real N8R8 compile definition so later OTA uses the normal gate.
        set(PROJECT_VER "1.0.6-depth20-recovery")
    endif()
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(dumbo_controller)

