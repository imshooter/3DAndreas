
cmake_minimum_required(VERSION 3.19)
project(3DAndreas VERSION 0.8.5 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

include(FetchContent)

FetchContent_Declare(omp-sdk
    GIT_REPOSITORY https://github.com/openmultiplayer/open.mp-sdk.git
    GIT_TAG 08cc69a32d96c0eb8fe063d26c78259e54ca853f
)

FetchContent_Declare(pawn
    GIT_REPOSITORY https://github.com/openmultiplayer/compiler.git
    GIT_TAG 29f1a8c7fd2e01929807cd8c50353fbc93bbd651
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

FetchContent_MakeAvailable(omp-sdk pawn recast)

add_library(3DAndreas SHARED
    src/actors.cpp
    src/bodies.cpp
    src/database.cpp
    src/discs.cpp
    src/engine.cpp
    src/geometry.cpp
    src/main.cpp
    src/map.cpp
    src/models.cpp
    src/natives.cpp
    src/navfile.cpp
    src/probes.cpp
    src/queries.cpp
    src/routeline.cpp
    src/routes.cpp
    src/routing.cpp
    src/screen.cpp
    src/sync.cpp
    src/vehicles.cpp
    src/walkmesh.cpp
    src/walks.cpp
    src/water.cpp
    src/world.cpp
)

set_target_properties(3DAndreas PROPERTIES PREFIX "")

target_include_directories(3DAndreas PRIVATE
    "${pawn_SOURCE_DIR}/source"
    "${pawn_SOURCE_DIR}/source/linux"
)

target_compile_definitions(3DAndreas PRIVATE
    HAVE_STDINT_H=1
    PAWN_CELL_SIZE=32
    A3D_VERSION_MAJOR=${PROJECT_VERSION_MAJOR}
    A3D_VERSION_MINOR=${PROJECT_VERSION_MINOR}
    A3D_VERSION_PATCH=${PROJECT_VERSION_PATCH}
    A3D_VERSION="${PROJECT_VERSION}"
)

if(NOT MSVC)
    target_compile_options(3DAndreas PRIVATE -fvisibility=hidden -fvisibility-inlines-hidden)
endif()

if(WIN32)
    target_compile_definitions(3DAndreas PRIVATE
        HAVE_ALLOCA_H=0
        WIN32_LEAN_AND_MEAN
        NOMINMAX
        _CRT_SECURE_NO_WARNINGS
    )
endif()

if(MSVC)
    target_compile_options(3DAndreas PRIVATE /W3 /utf-8)
endif()

if(WIN32)
    set(RUST_TARGET i686-pc-windows-msvc)
    set(RUST_LIBRARY a3d_core.lib)
    set(RUST_SYSTEM kernel32 ntdll userenv ws2_32 dbghelp synchronization)
    set(RUST_FLAGS "-C target-feature=+sse4.2,+crt-static")
else()
    set(RUST_TARGET i686-unknown-linux-gnu)
    set(RUST_LIBRARY liba3d_core.a)
    set(RUST_SYSTEM util rt pthread m dl)
    set(RUST_FLAGS "-C target-feature=+sse4.2")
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
add_dependencies(3DAndreas a3d_core)

target_link_libraries(3DAndreas PRIVATE
    OMP-SDK
    Detour
    "${RUST_OUTPUT}"
    ${RUST_SYSTEM}
)

add_executable(phydb
    tools/builder.cpp
    src/database.cpp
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

    foreach(target 3DAndreas phydb routebench linetest navbuild)
        target_link_libraries(${target} PRIVATE Threads::Threads)
        target_link_options(${target} PRIVATE -static-libstdc++ -static-libgcc -Wl,--exclude-libs,ALL)
    endforeach()
endif()
