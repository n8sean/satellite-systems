cmake_minimum_required(VERSION 3.16)
project(satutil LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(satutil_lib
    src/orbit.cpp
    src/attitude.cpp
)
target_include_directories(satutil_lib
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/third_party
)
target_compile_features(satutil_lib PUBLIC cxx_std_20)

add_executable(satutil src/main.cpp)
target_link_libraries(satutil PRIVATE satutil_lib)
target_compile_options(satutil PRIVATE -Wall -Wextra)
target_compile_options(satutil_lib PRIVATE -Wall -Wextra)

enable_testing()
add_subdirectory(tests)
