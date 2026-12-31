
cmake_minimum_required(VERSION 3.19)
project(3DAndreas VERSION 0.9.4 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

include(FetchContent)

set(DOUBLE_PRECISION OFF CACHE BOOL "" FORCE)
set(CROSS_PLATFORM_DETERMINISTIC OFF CACHE BOOL "" FORCE)
set(INTERPROCEDURAL_OPTIMIZATION OFF CACHE BOOL "" FORCE)
set(GENERATE_DEBUG_SYMBOLS OFF CACHE BOOL "" FORCE)
set(USE_STATIC_MSVC_RUNTIME_LIBRARY ON CACHE BOOL "" FORCE)
set(USE_SSE4_1 ON CACHE BOOL "" FORCE)
set(USE_SSE4_2 ON CACHE BOOL "" FORCE)
set(USE_AVX OFF CACHE BOOL "" FORCE)
set(USE_AVX2 OFF CACHE BOOL "" FORCE)
set(USE_AVX512 OFF CACHE BOOL "" FORCE)
set(USE_LZCNT OFF CACHE BOOL "" FORCE)
set(USE_TZCNT OFF CACHE BOOL "" FORCE)
set(USE_F16C OFF CACHE BOOL "" FORCE)
set(USE_FMADD OFF CACHE BOOL "" FORCE)
set(ENABLE_OBJECT_STREAM OFF CACHE BOOL "" FORCE)
set(TARGET_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(TARGET_HELLO_WORLD OFF CACHE BOOL "" FORCE)
set(TARGET_PERFORMANCE_TEST OFF CACHE BOOL "" FORCE)
set(TARGET_SAMPLES OFF CACHE BOOL "" FORCE)
set(TARGET_VIEWER OFF CACHE BOOL "" FORCE)
set(JPH_USE_DX12 OFF CACHE BOOL "" FORCE)
set(JPH_USE_VK OFF CACHE BOOL "" FORCE)
set(JPH_USE_MTL OFF CACHE BOOL "" FORCE)
set(JPH_USE_CPU_COMPUTE OFF CACHE BOOL "" FORCE)
set(DEBUG_RENDERER_IN_DEBUG_AND_RELEASE OFF CACHE BOOL "" FORCE)
set(PROFILER_IN_DEBUG_AND_RELEASE OFF CACHE BOOL "" FORCE)
set(ENABLE_ALL_WARNINGS OFF CACHE BOOL "" FORCE)
set(FLOATING_POINT_EXCEPTIONS_ENABLED OFF CACHE BOOL "" FORCE)
set(ENABLE_INSTALL OFF CACHE BOOL "" FORCE)

# Enable RTTI for Jolt Physics
set(CPP_RTTI_ENABLED ON CACHE BOOL "" FORCE)

FetchContent_Declare(omp-sdk
    GIT_REPOSITORY https://github.com/openmultiplayer/open.mp-sdk.git
    GIT_TAG 08cc69a32d96c0eb8fe063d26c78259e54ca853f
)

FetchContent_Declare(pawn
    GIT_REPOSITORY https://github.com/openmultiplayer/compiler.git
    GIT_TAG 29f1a8c7fd2e01929807cd8c50353fbc93bbd651
)

FetchContent_Declare(jolt
    GIT_REPOSITORY https://github.com/jrouwe/JoltPhysics.git
    GIT_TAG d902b06c3bceb17ce8132031f7dfd41c2febf06f
    SOURCE_SUBDIR Build
)

set(RECASTNAVIGATION_DEMO OFF CACHE BOOL "" FORCE)
set(RECASTNAVIGATION_TESTS OFF CACHE BOOL "" FORCE)
set(RECASTNAVIGATION_EXAMPLES OFF CACHE BOOL "" FORCE)
set(RECASTNAVIGATION_DT_POLYREF64 ON CACHE BOOL "" FORCE)

FetchContent_Declare(recast
    GIT_REPOSITORY https://github.com/recastnavigation/recastnavigation.git
    GIT_TAG v1.6.0
    GIT_SHALLOW TRUE
)

FetchContent_MakeAvailable(omp-sdk pawn jolt recast)

# The sources every server shares: physics, map, routes and natives, which reach the server only
# through src/host.hpp.
add_library(3DAndreasCore STATIC
    src/actors.cpp
    src/amxapi.cpp
    src/bodies.cpp
    src/breaking.cpp
    src/columns.cpp
    src/core.cpp
    src/database.cpp
    src/discs.cpp
    src/geometry.cpp
    src/holds.cpp
    src/lines.cpp
    src/hull.cpp
    src/joints.cpp
    src/log.cpp
    src/map.cpp
    src/models.cpp
    src/natives.cpp
    src/navfile.cpp
    src/navtile.cpp
    src/objects.cpp
    src/probes.cpp
    src/queries.cpp
    src/routeline.cpp
    src/routes.cpp
    src/routing.cpp
    src/screen.cpp
    src/sync.cpp
    src/vehicles.cpp
    src/sharing.cpp
    src/streamed.cpp
    src/views.cpp
    src/walkmesh.cpp
    src/walknodes.cpp
    src/walkupdates.cpp
    src/walks.cpp
    src/water.cpp
    src/world.cpp
)

set_target_properties(3DAndreasCore PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(3DAndreasCore PUBLIC
    "${pawn_SOURCE_DIR}/source"
    "${pawn_SOURCE_DIR}/source/linux"
)

target_compile_definitions(3DAndreasCore PUBLIC
    HAVE_STDINT_H=1
    PAWN_CELL_SIZE=32
    A3D_VERSION_MAJOR=${PROJECT_VERSION_MAJOR}
    A3D_VERSION_MINOR=${PROJECT_VERSION_MINOR}
    A3D_VERSION_PATCH=${PROJECT_VERSION_PATCH}
    A3D_VERSION="${PROJECT_VERSION}"
)

# Ensure RTTI is enabled when compiling the plugin
if(NOT MSVC)
    target_compile_options(3DAndreasCore PUBLIC -frtti -fvisibility=hidden -fvisibility-inlines-hidden)
endif()

if(WIN32)
    target_compile_definitions(3DAndreasCore PUBLIC
        HAVE_ALLOCA_H=0
        WIN32_LEAN_AND_MEAN
        NOMINMAX
        _CRT_SECURE_NO_WARNINGS
    )
endif()

if(MSVC)
    target_compile_options(3DAndreasCore PUBLIC /W3 /utf-8)
endif()

if(CMAKE_SIZEOF_VOID_P EQUAL 8)
    set(RUST_MACHINE x86_64)
else()
    set(RUST_MACHINE i686)
endif()

if(WIN32)
    set(RUST_TARGET ${RUST_MACHINE}-pc-windows-msvc)
    set(RUST_LIBRARY a3d_core.lib)
    set(RUST_SYSTEM kernel32 ntdll userenv ws2_32 dbghelp synchronization)
    set(RUST_FLAGS "-C target-feature=+crt-static")
else()
    set(RUST_TARGET ${RUST_MACHINE}-unknown-linux-gnu)
    set(RUST_LIBRARY liba3d_core.a)
    set(RUST_SYSTEM util rt pthread m dl)
    set(RUST_FLAGS "")
endif()

file(GLOB_RECURSE RUST_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/rust/src/*.rs")
set(RUST_DIR "${CMAKE_BINARY_DIR}/rust")
set(RUST_OUTPUT "${RUST_DIR}/${RUST_TARGET}/release/${RUST_LIBRARY}")

add_custom_command(
    OUTPUT "${RUST_OUTPUT}"
    COMMAND ${CMAKE_COMMAND} -E env "RUSTFLAGS=${RUST_FLAGS}" cargo build --release --target ${RUST_TARGET} --target-dir "${RUST_DIR}" -j 4
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/rust"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/rust/Cargo.toml" ${RUST_SOURCES}
    USES_TERMINAL
)
add_custom_target(a3d_core DEPENDS "${RUST_OUTPUT}")
add_dependencies(3DAndreasCore a3d_core)

target_link_libraries(3DAndreasCore PUBLIC
    OMP-SDK
    Jolt
    Recast
    Detour
    "${RUST_OUTPUT}"
    ${RUST_SYSTEM}
)

# The open.mp component.
add_library(3DAndreas SHARED
    src/omp/component.cpp
    src/omp/host.cpp
)

set_target_properties(3DAndreas PROPERTIES PREFIX "")
target_link_libraries(3DAndreas PRIVATE 3DAndreasCore)

# The SA-MP plugin, 3DAndreas too, in a folder of its own.
add_library(3DAndreasPlugin SHARED
    src/samp/host.cpp
    src/samp/natives.cpp
    src/samp/plugin.cpp
)

set_target_properties(3DAndreasPlugin PROPERTIES
    PREFIX ""
    OUTPUT_NAME 3DAndreas
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/samp"
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/samp"
    ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/samp"
    PDB_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/samp"
)

target_link_libraries(3DAndreasPlugin PRIVATE 3DAndreasCore)

if(MSVC)
    target_link_options(3DAndreasPlugin PRIVATE "/DEF:${CMAKE_CURRENT_SOURCE_DIR}/src/samp/3DAndreas.def")
endif()

add_executable(phydb
    tools/builder.cpp
    src/database.cpp
    src/hull.cpp
)

target_link_libraries(phydb PRIVATE
    Jolt
)

if(WIN32)
    target_compile_definitions(phydb PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
endif()

if(MSVC)
    target_compile_options(phydb PRIVATE /W3 /utf-8)
endif()

add_executable(routebench
    tools/routebench.cpp
    src/database.cpp
    src/routing.cpp
)

if(WIN32)
    target_compile_definitions(routebench PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
endif()

if(MSVC)
    target_compile_options(routebench PRIVATE /W3 /utf-8)
endif()

add_executable(linetest
    tools/linetest.cpp
    src/routeline.cpp
    src/routing.cpp
)

if(WIN32)
    target_compile_definitions(linetest PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
endif()

if(MSVC)
    target_compile_options(linetest PRIVATE /W3 /utf-8)
endif()

add_executable(navbuild
    tools/navbuild.cpp
    src/database.cpp
    src/navfile.cpp
    src/navtile.cpp
)

if(WIN32)
    target_compile_definitions(navbuild PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
endif()

if(MSVC)
    target_compile_options(navbuild PRIVATE /W3 /utf-8)
endif()

target_link_libraries(navbuild PRIVATE
    Recast
    Detour
)

if(NOT MSVC)
    set(THREADS_PREFER_PTHREAD_FLAG ON)
    find_package(Threads REQUIRED)

    foreach(target 3DAndreas 3DAndreasPlugin phydb routebench linetest navbuild)
        target_link_libraries(${target} PRIVATE Threads::Threads)
        target_link_options(${target} PRIVATE -static-libstdc++ -static-libgcc -Wl,--exclude-libs,ALL)
    endforeach()

    # The standard library of Rust brings its debug information, which would double the component.
    target_link_options(3DAndreas PRIVATE $<$<CONFIG:Release>:-Wl,--strip-debug>)
    target_link_options(3DAndreasPlugin PRIVATE $<$<CONFIG:Release>:-Wl,--strip-debug>)
endif()
