cmake_minimum_required(VERSION 3.20)
project(ets2la_adaptive_lka LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(WIN32)
  add_library(ets2la_adaptive_lka SHARED
    src/dllmain_ets2_lka.cpp
  )
  target_include_directories(ets2la_adaptive_lka PRIVATE include)
  set_target_properties(ets2la_adaptive_lka PROPERTIES
    OUTPUT_NAME "ets2la_adaptive_lka"
    PREFIX ""
    SUFFIX ".dll"
  )
  target_link_libraries(ets2la_adaptive_lka PRIVATE user32)
endif()
