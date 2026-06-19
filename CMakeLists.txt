cmake_minimum_required(VERSION 3.22)
# Reuse shared types and SSD1306 driver from the codebase project
set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_SOURCE_DIR}/components"
    "${CMAKE_CURRENT_SOURCE_DIR}/../codebase/components"
)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(codebase_remoter)
