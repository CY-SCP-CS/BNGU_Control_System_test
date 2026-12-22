cmake_minimum_required(VERSION 3.24)
project(yaw_tinympc_host LANGUAGES C CXX)
if(CMAKE_CROSSCOMPILING)
    message(FATAL_ERROR "This offline experiment needs a native compiler")
endif()

include(FetchContent)
FetchContent_Declare(tinympc_src
    URL https://files.pythonhosted.org/packages/00/ac/2132fd637cf3ab18423de5b3df1588973cf91f4e8d4328dd32e55cebac0a/tinympc-1.0.0.tar.gz
    URL_HASH SHA256=1b4aa2cc68ab301fdfee520920a261b2a63855c2f1eac35a7cc776bd350dbf69
    SOURCE_SUBDIR skip_python_bindings)
FetchContent_MakeAvailable(tinympc_src)
set(tiny "${tinympc_src_SOURCE_DIR}/tinympc/TinyMPC")
add_library(tiny_host STATIC
    ${tiny}/src/tinympc/admm.cpp
    ${tiny}/src/tinympc/tiny_api.cpp
    ${tiny}/src/tinympc/rho_benchmark.cpp)
target_include_directories(tiny_host SYSTEM PUBLIC ${tiny}/src ${tiny}/include/Eigen)
target_compile_features(tiny_host PUBLIC cxx_std_17)

add_executable(yaw_bench bench.cpp config.c)
target_compile_features(yaw_bench PRIVATE c_std_11)
target_include_directories(yaw_bench PRIVATE ../../Self_core/App/sentry/gimbal)
target_link_libraries(yaw_bench PRIVATE tiny_host)
enable_testing()
add_test(NAME yaw_bench COMMAND yaw_bench)
