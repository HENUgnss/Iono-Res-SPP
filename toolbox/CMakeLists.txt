cmake_minimum_required(VERSION 3.22)
project(IonoResSppToolbox LANGUAGES CXX)

find_package(Threads REQUIRED)
find_package(ZLIB REQUIRED)
set(core "${CMAKE_CURRENT_SOURCE_DIR}/../app/src/main/cpp")

# The Toolbox compiles the shared core as GNU C++17. Android's C++ build
# uses these sources with Android-specific adapters.
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/core-sources.txt" core_names)
list(TRANSFORM core_names PREPEND "${core}/")
add_library(ionospp_core STATIC ${core_names})
target_compile_features(ionospp_core PUBLIC cxx_std_17)
target_compile_definitions(ionospp_core PUBLIC ENAGLO ENAGAL ENAQZS ENACMP ENAIRN)
target_include_directories(ionospp_core PUBLIC "${core}")
target_link_libraries(ionospp_core PUBLIC Threads::Threads ZLIB::ZLIB)

add_executable(ionores-spp post.cpp)
target_link_libraries(ionores-spp PRIVATE ionospp_core)

include(CTest)
if(BUILD_TESTING)
    add_executable(post_statistics_test tests/post_statistics_test.cpp)
    target_compile_features(post_statistics_test PRIVATE cxx_std_17)
    target_include_directories(post_statistics_test PRIVATE "${core}")
    add_test(NAME post_statistics COMMAND post_statistics_test)
    add_test(NAME toolbox_help COMMAND ionores-spp --help)
    add_test(NAME toolbox_version COMMAND ionores-spp --version)
    add_test(NAME toolbox_missing_input COMMAND ionores-spp post --obs missing --nav missing --output invalid.csv)
    set_tests_properties(toolbox_missing_input PROPERTIES WILL_FAIL TRUE)
endif()
