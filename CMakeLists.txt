cmake_minimum_required(VERSION 3.25)
project(SyntraQ VERSION 1.0.0 LANGUAGES CXX)

if(POLICY CMP0141)
  cmake_policy(SET CMP0141 NEW)
  set(CMAKE_MSVC_DEBUG_INFORMATION_FORMAT "$<$<CONFIG:Debug,RelWithDebInfo>:Embedded>")
endif()

# ---------------------------------------------------------------------------
# C++20 globally
# ---------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# ---------------------------------------------------------------------------
# Build type default
# ---------------------------------------------------------------------------
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Debug" CACHE STRING "Build type" FORCE)
endif()

# ---------------------------------------------------------------------------
# Sanitizer builds (AddressSanitizer & UndefinedBehaviorSanitizer)
# ---------------------------------------------------------------------------
option(ENABLE_SANITIZER "Enable Address and UndefinedBehavior sanitizers" OFF)
if(ENABLE_SANITIZER)
    if(MSVC)
        message(STATUS "Enabling AddressSanitizer for MSVC (/fsanitize=address)")
        add_compile_options(/fsanitize=address)
    else()
        message(STATUS "Enabling AddressSanitizer and UndefinedBehaviorSanitizer for GCC/Clang (-fsanitize=address,undefined)")
        add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
        add_link_options(-fsanitize=address,undefined)
    endif()
endif()

# ---------------------------------------------------------------------------
# Output directories
# ---------------------------------------------------------------------------
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_BUILD_RPATH_USE_ORIGIN TRUE)
if(APPLE)
    set(CMAKE_BUILD_RPATH "@loader_path;@loader_path/../lib")
    set(CMAKE_INSTALL_RPATH "@loader_path;@loader_path/../lib")
else()
    set(CMAKE_BUILD_RPATH "$ORIGIN;$ORIGIN/../lib")
    set(CMAKE_INSTALL_RPATH "$ORIGIN;$ORIGIN/../lib")
endif()

# ---------------------------------------------------------------------------
# Raylib — prebuilt SDK when available, otherwise built cleanly from source
# ---------------------------------------------------------------------------
set(RAYLIB_SDK_DIR "D:/Game development projects/raylib-6.0_winarm64_msvc16"
    CACHE PATH "Path to the pre-built Raylib SDK")

if(EXISTS "${RAYLIB_SDK_DIR}/include/raylib.h")
    if(WIN32)
        if(EXISTS "${RAYLIB_SDK_DIR}/lib/raylibdll.lib" AND EXISTS "${RAYLIB_SDK_DIR}/lib/raylib.dll")
            add_library(raylib SHARED IMPORTED GLOBAL)
            set_target_properties(raylib PROPERTIES
                IMPORTED_IMPLIB   "${RAYLIB_SDK_DIR}/lib/raylibdll.lib"
                IMPORTED_LOCATION "${RAYLIB_SDK_DIR}/lib/raylib.dll"
                INTERFACE_INCLUDE_DIRECTORIES "${RAYLIB_SDK_DIR}/include"
                INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${RAYLIB_SDK_DIR}/include"
            )
        elseif(EXISTS "${RAYLIB_SDK_DIR}/lib/raylib.lib")
            add_library(raylib STATIC IMPORTED GLOBAL)
            set_target_properties(raylib PROPERTIES
                IMPORTED_LOCATION "${RAYLIB_SDK_DIR}/lib/raylib.lib"
                INTERFACE_INCLUDE_DIRECTORIES "${RAYLIB_SDK_DIR}/include"
                INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${RAYLIB_SDK_DIR}/include"
            )
            target_link_libraries(raylib INTERFACE winmm gdi32 opengl32)
        else()
            message(FATAL_ERROR "Could not find raylib.lib or raylibdll.lib in ${RAYLIB_SDK_DIR}/lib")
        endif()
    elseif(APPLE)
        if(EXISTS "${RAYLIB_SDK_DIR}/lib/libraylib.a")
            add_library(raylib STATIC IMPORTED GLOBAL)
            set_target_properties(raylib PROPERTIES
                IMPORTED_LOCATION "${RAYLIB_SDK_DIR}/lib/libraylib.a"
                INTERFACE_INCLUDE_DIRECTORIES "${RAYLIB_SDK_DIR}/include"
                INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${RAYLIB_SDK_DIR}/include"
            )
            target_link_libraries(raylib INTERFACE
                "-framework Cocoa" "-framework IOKit" "-framework CoreVideo" "-framework OpenGL")
        elseif(EXISTS "${RAYLIB_SDK_DIR}/lib/libraylib.dylib")
            add_library(raylib SHARED IMPORTED GLOBAL)
            set_target_properties(raylib PROPERTIES
                IMPORTED_LOCATION "${RAYLIB_SDK_DIR}/lib/libraylib.dylib"
                INTERFACE_INCLUDE_DIRECTORIES "${RAYLIB_SDK_DIR}/include"
                INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${RAYLIB_SDK_DIR}/include"
            )
            file(COPY "${RAYLIB_SDK_DIR}/lib/libraylib.dylib" DESTINATION "${CMAKE_BINARY_DIR}/bin")
            file(COPY "${RAYLIB_SDK_DIR}/lib/libraylib.dylib" DESTINATION "${CMAKE_BINARY_DIR}/lib")
            target_link_libraries(raylib INTERFACE
                "-framework Cocoa" "-framework IOKit" "-framework CoreVideo" "-framework OpenGL")
        else()
            message(FATAL_ERROR "Could not find libraylib.a or libraylib.dylib in ${RAYLIB_SDK_DIR}/lib")
        endif()
    else()
        if(EXISTS "${RAYLIB_SDK_DIR}/lib/libraylib.a")
            add_library(raylib STATIC IMPORTED GLOBAL)
            set_target_properties(raylib PROPERTIES
                IMPORTED_LOCATION "${RAYLIB_SDK_DIR}/lib/libraylib.a"
                INTERFACE_INCLUDE_DIRECTORIES "${RAYLIB_SDK_DIR}/include"
                INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${RAYLIB_SDK_DIR}/include"
            )
            target_link_libraries(raylib INTERFACE m pthread dl GL rt X11)
        elseif(EXISTS "${RAYLIB_SDK_DIR}/lib/libraylib.so")
            add_library(raylib SHARED IMPORTED GLOBAL)
            set_target_properties(raylib PROPERTIES
                IMPORTED_LOCATION "${RAYLIB_SDK_DIR}/lib/libraylib.so"
                INTERFACE_INCLUDE_DIRECTORIES "${RAYLIB_SDK_DIR}/include"
                INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${RAYLIB_SDK_DIR}/include"
            )
            target_link_libraries(raylib INTERFACE m pthread dl GL rt X11)
        else()
            message(FATAL_ERROR "Could not find libraylib.a or libraylib.so in ${RAYLIB_SDK_DIR}/lib")
        endif()
    endif()
else()
    message(STATUS "Raylib SDK not found at ${RAYLIB_SDK_DIR}; building Raylib 6.0 from source via FetchContent...")
    include(FetchContent)
    set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(BUILD_GAMES    OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(
        raylib
        GIT_REPOSITORY https://github.com/raysan5/raylib.git
        GIT_TAG        6.0
        GIT_SHALLOW    TRUE
    )
    FetchContent_MakeAvailable(raylib)
endif()

# ---------------------------------------------------------------------------
# Dear ImGui — fetched via FetchContent (header + source, no prebuilt)
# rlImGui requires imgui.h and the imgui backends; we compile imgui from source
# ---------------------------------------------------------------------------
include(FetchContent)

FetchContent_Declare(
    imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG        v1.92.1
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(imgui)

# Build ImGui as a static library (core + OpenGL3 backend not needed —
# rlImGui supplies its own raylib backend)
add_library(imgui STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
)
target_include_directories(imgui SYSTEM PUBLIC ${imgui_SOURCE_DIR})
# Suppress MSVC warnings in third-party imgui source
target_compile_options(imgui PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W0>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-w>
)

# ---------------------------------------------------------------------------
# rlImGui — compile from local SDK if present, otherwise fetch via FetchContent
# ---------------------------------------------------------------------------
if(EXISTS "${RAYLIB_SDK_DIR}/rlImGui-Raylib_6_0/rlImGui.cpp")
    set(RLIMGUI_DIR "${RAYLIB_SDK_DIR}/rlImGui-Raylib_6_0")
else()
    FetchContent_Declare(
        rlimgui_repo
        GIT_REPOSITORY https://github.com/raylib-extras/rlImGui.git
        GIT_TAG        Raylib_6_0
        GIT_SHALLOW    TRUE
    )
    FetchContent_MakeAvailable(rlimgui_repo)
    set(RLIMGUI_DIR "${rlimgui_repo_SOURCE_DIR}")
endif()

add_library(rlimgui STATIC
    "${RLIMGUI_DIR}/rlImGui.cpp"
)
target_include_directories(rlimgui SYSTEM PUBLIC
    "${RLIMGUI_DIR}"
    ${imgui_SOURCE_DIR}
)
target_link_libraries(rlimgui PUBLIC imgui raylib)
target_compile_options(rlimgui PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W0>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-w>
)

# ---------------------------------------------------------------------------
# ONNX Runtime — Native AI Inference Engine (cross-platform)
# ---------------------------------------------------------------------------
set(ONNXRUNTIME_DIR "${CMAKE_SOURCE_DIR}/external/onnxruntime"
    CACHE PATH "Path to the pre-built ONNX Runtime SDK")

if(NOT EXISTS "${ONNXRUNTIME_DIR}/include/onnxruntime_cxx_api.h"
   AND NOT EXISTS "${ONNXRUNTIME_DIR}/build/native/include/onnxruntime_cxx_api.h")
    message(STATUS "ONNX Runtime SDK not found locally at ${ONNXRUNTIME_DIR}. Fetching NuGet package...")
    include(FetchContent)
    FetchContent_Declare(
        onnxruntime_sdk
        URL "https://www.nuget.org/api/v2/package/Microsoft.ML.OnnxRuntime/1.31.0"
        DOWNLOAD_NAME "Microsoft.ML.OnnxRuntime.1.31.0.zip"
    )
    FetchContent_MakeAvailable(onnxruntime_sdk)
    set(ONNXRUNTIME_DIR "${onnxruntime_sdk_SOURCE_DIR}")
endif()

if(EXISTS "${ONNXRUNTIME_DIR}/include/onnxruntime_cxx_api.h")
    set(ORT_INCLUDE_DIR "${ONNXRUNTIME_DIR}/include")
elseif(EXISTS "${ONNXRUNTIME_DIR}/build/native/include/onnxruntime_cxx_api.h")
    set(ORT_INCLUDE_DIR "${ONNXRUNTIME_DIR}/build/native/include")
else()
    message(FATAL_ERROR "Could not locate onnxruntime_cxx_api.h under ${ONNXRUNTIME_DIR}")
endif()

if(WIN32)
    if(EXISTS "${ONNXRUNTIME_DIR}/lib/onnxruntime.lib")
        set(ORT_LIB_DIR "${ONNXRUNTIME_DIR}/lib")
    elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "ARM64|aarch64")
        set(ORT_LIB_DIR "${ONNXRUNTIME_DIR}/runtimes/win-arm64/native")
    elseif(CMAKE_SIZEOF_VOID_P EQUAL 4)
        set(ORT_LIB_DIR "${ONNXRUNTIME_DIR}/runtimes/win-x86/native")
    else()
        set(ORT_LIB_DIR "${ONNXRUNTIME_DIR}/runtimes/win-x64/native")
    endif()
    set(ORT_DLL "${ORT_LIB_DIR}/onnxruntime.dll")
    if(NOT EXISTS "${ORT_DLL}" AND EXISTS "${ONNXRUNTIME_DIR}/bin/onnxruntime.dll")
        set(ORT_DLL "${ONNXRUNTIME_DIR}/bin/onnxruntime.dll")
    endif()
    add_library(onnxruntime SHARED IMPORTED GLOBAL)
    set_target_properties(onnxruntime PROPERTIES
        IMPORTED_IMPLIB   "${ORT_LIB_DIR}/onnxruntime.lib"
        IMPORTED_LOCATION "${ORT_DLL}"
        INTERFACE_INCLUDE_DIRECTORIES "${ORT_INCLUDE_DIR}"
        INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${ORT_INCLUDE_DIR}"
    )
    if(EXISTS "${ORT_DLL}")
        file(COPY "${ORT_DLL}" DESTINATION "${CMAKE_BINARY_DIR}/bin")
    endif()
else()
    if(EXISTS "${ONNXRUNTIME_DIR}/lib")
        set(ORT_LIB_DIR "${ONNXRUNTIME_DIR}/lib")
    elseif(APPLE)
        set(ORT_LIB_DIR "${ONNXRUNTIME_DIR}/runtimes/osx-arm64/native")
    elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "ARM64|aarch64")
        set(ORT_LIB_DIR "${ONNXRUNTIME_DIR}/runtimes/linux-arm64/native")
    else()
        set(ORT_LIB_DIR "${ONNXRUNTIME_DIR}/runtimes/linux-x64/native")
    endif()
    file(GLOB ORT_SO_FILES "${ORT_LIB_DIR}/libonnxruntime.so*" "${ORT_LIB_DIR}/libonnxruntime*.dylib")
    find_file(ORT_SO_FILE NAMES libonnxruntime.so libonnxruntime.dylib PATHS "${ORT_LIB_DIR}" NO_DEFAULT_PATH)
    if(NOT ORT_SO_FILE AND ORT_SO_FILES)
        list(GET ORT_SO_FILES 0 ORT_SO_FILE)
    endif()
    add_library(onnxruntime SHARED IMPORTED GLOBAL)
    set_target_properties(onnxruntime PROPERTIES
        IMPORTED_LOCATION "${ORT_SO_FILE}"
        INTERFACE_INCLUDE_DIRECTORIES "${ORT_INCLUDE_DIR}"
        INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${ORT_INCLUDE_DIR}"
    )
    if(NOT APPLE)
        target_link_libraries(onnxruntime INTERFACE pthread dl)
    endif()
    if(ORT_SO_FILES)
        file(COPY ${ORT_SO_FILES} DESTINATION "${CMAKE_BINARY_DIR}/lib")
        file(COPY ${ORT_SO_FILES} DESTINATION "${CMAKE_BINARY_DIR}/bin")
    endif()
endif()

# ---------------------------------------------------------------------------
# syntraq_core — headless simulation library (no main, fully testable)
# ---------------------------------------------------------------------------
add_library(syntraq_core STATIC
    src/core/config.cpp
    src/simulation/simulation.cpp
    src/world/road_network.cpp
    src/vehicles/vehicle_movement_system.cpp
    src/vehicles/vehicle_spawner.cpp
    src/vehicles/route_provider.cpp
    src/vehicles/emergency_priority_manager.cpp
    src/signals/traffic_light.cpp
    src/signals/fixed_time_controller.cpp
    src/signals/adaptive_controller.cpp
    src/signals/rl_signal_controller.cpp
    src/signals/rl_controller.cpp
    src/signals/coordinated_controller.cpp
    src/signals/network_coordination_manager.cpp
    src/signals/traffic_signal_controller.cpp
    src/routing/dijkstra_router.cpp
    src/routing/astar_router.cpp
    src/routing/static_routing.cpp
    src/routing/traffic_aware_routing.cpp
    src/routing/graph_generator.cpp
    src/metrics/traffic_metrics.cpp
    src/metrics/traffic_data_collector.cpp
    src/ai/traffic_feature_scaler.cpp
    src/ai/traffic_predictor.cpp
    src/ai/traffic_signal_env.cpp
    src/ai/rl_policy_inference.cpp
    src/experiments/experiment_runner.cpp
)
target_include_directories(syntraq_core PUBLIC
    ${CMAKE_SOURCE_DIR}/include
)
target_link_libraries(syntraq_core PUBLIC onnxruntime)
set_target_properties(syntraq_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
# Warning flags for our own code
target_compile_options(syntraq_core PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /permissive- /EHsc>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic -Werror>
)

# ---------------------------------------------------------------------------
# syntraq_renderer — rendering layer (depends on raylib + imgui)
# ---------------------------------------------------------------------------
add_library(syntraq_renderer STATIC
    src/rendering/renderer.cpp
)
target_include_directories(syntraq_renderer PUBLIC
    ${CMAKE_SOURCE_DIR}/include
)
target_link_libraries(syntraq_renderer PUBLIC syntraq_core raylib rlimgui imgui)
target_compile_options(syntraq_renderer PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /permissive- /EHsc>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic -Werror>
)

# ---------------------------------------------------------------------------
# syntraq — main executable
# ---------------------------------------------------------------------------
add_executable(syntraq src/main.cpp)
target_link_libraries(syntraq PRIVATE syntraq_core syntraq_renderer)
target_compile_options(syntraq PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /permissive- /EHsc>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic -Werror>
)

# On Windows, copy raylib.dll next to the executable after build
if(WIN32 AND EXISTS "${RAYLIB_SDK_DIR}/lib/raylib.dll")
    add_custom_command(TARGET syntraq POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${RAYLIB_SDK_DIR}/lib/raylib.dll"
            "$<TARGET_FILE_DIR:syntraq>/raylib.dll"
        COMMENT "Copying raylib.dll to output directory"
    )
endif()

if(WIN32 AND EXISTS "${ONNXRUNTIME_DIR}/lib/onnxruntime.dll")
    add_custom_command(TARGET syntraq POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${ONNXRUNTIME_DIR}/lib/onnxruntime.dll"
            "$<TARGET_FILE_DIR:syntraq>/onnxruntime.dll"
        COMMENT "Copying onnxruntime.dll to output directory"
    )
endif()

# Copy assets folder to output directory
if(EXISTS "${CMAKE_SOURCE_DIR}/assets")
    add_custom_command(TARGET syntraq POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${CMAKE_SOURCE_DIR}/assets"
            "$<TARGET_FILE_DIR:syntraq>/assets"
        COMMENT "Copying assets directory to output directory"
    )
endif()

# Copy models folder to output directory
if(EXISTS "${CMAKE_SOURCE_DIR}/models")
    add_custom_command(TARGET syntraq POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${CMAKE_SOURCE_DIR}/models"
            "$<TARGET_FILE_DIR:syntraq>/models"
        COMMENT "Copying models directory to output directory"
    )
endif()

# ---------------------------------------------------------------------------
# Benchmarks
# ---------------------------------------------------------------------------
add_executable(syntraq_benchmarks benchmarks/bench_routing.cpp)
target_link_libraries(syntraq_benchmarks PRIVATE syntraq_core)
target_compile_options(syntraq_benchmarks PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /permissive- /EHsc>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic -Werror>
)

add_executable(syntraq_bench_performance benchmarks/bench_performance.cpp)
target_link_libraries(syntraq_bench_performance PRIVATE syntraq_core)
if(WIN32)
    target_link_libraries(syntraq_bench_performance PRIVATE psapi)
endif()
target_compile_options(syntraq_bench_performance PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /permissive- /EHsc>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic -Werror>
)

# ---------------------------------------------------------------------------
# Experiments Runner
# ---------------------------------------------------------------------------
add_executable(syntraq_experiments experiments/run_experiments.cpp)
target_link_libraries(syntraq_experiments PRIVATE syntraq_core)
target_compile_options(syntraq_experiments PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /permissive- /EHsc>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic -Werror>
)

add_executable(syntraq_run_reproducible_experiments experiments/run_reproducible_experiments.cpp)
target_link_libraries(syntraq_run_reproducible_experiments PRIVATE syntraq_core)
target_compile_options(syntraq_run_reproducible_experiments PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /permissive- /EHsc>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic -Werror>
)

add_executable(syntraq_compare_controllers experiments/compare_controllers.cpp)
target_link_libraries(syntraq_compare_controllers PRIVATE syntraq_core)
target_compile_options(syntraq_compare_controllers PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /permissive- /EHsc>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic -Werror>
)

add_executable(syntraq_compare_routing experiments/compare_routing.cpp)
target_link_libraries(syntraq_compare_routing PRIVATE syntraq_core)
target_compile_options(syntraq_compare_routing PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /permissive- /EHsc>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic -Werror>
)

add_executable(syntraq_compare_network_coordination experiments/compare_network_coordination.cpp)
target_link_libraries(syntraq_compare_network_coordination PRIVATE syntraq_core)
target_compile_options(syntraq_compare_network_coordination PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /permissive- /EHsc>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic -Werror>
)

# ---------------------------------------------------------------------------
# Emergency Priority Comparison Experiment
# ---------------------------------------------------------------------------
add_executable(syntraq_compare_emergency_priority experiments/compare_emergency_priority.cpp)
target_link_libraries(syntraq_compare_emergency_priority PRIVATE syntraq_core)
target_compile_options(syntraq_compare_emergency_priority PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /permissive- /EHsc>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic -Werror>
)

# ---------------------------------------------------------------------------
# Dataset Generator
# ---------------------------------------------------------------------------
add_executable(syntraq_generate_dataset experiments/generate_dataset.cpp)
target_link_libraries(syntraq_generate_dataset PRIVATE syntraq_core)
target_compile_options(syntraq_generate_dataset PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /permissive- /EHsc>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic -Werror>
)

# ---------------------------------------------------------------------------
# RL Environment C-API (Shared Library for Python ctypes integration)
# ---------------------------------------------------------------------------
add_library(syntraq_env_capi SHARED src/ai/env_c_api.cpp)
target_include_directories(syntraq_env_capi PUBLIC
    ${CMAKE_SOURCE_DIR}/include
)
target_link_libraries(syntraq_env_capi PRIVATE syntraq_core)
target_compile_definitions(syntraq_env_capi PRIVATE SYNTRAQ_ENV_EXPORTS)
target_compile_options(syntraq_env_capi PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4 /WX /permissive- /EHsc>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic -Werror>
)

# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
enable_testing()
add_subdirectory(tests)

# ---------------------------------------------------------------------------
# Install (basic)
# ---------------------------------------------------------------------------
install(TARGETS syntraq DESTINATION bin)
if(WIN32 AND EXISTS "${RAYLIB_SDK_DIR}/lib/raylib.dll")
    install(FILES "${RAYLIB_SDK_DIR}/lib/raylib.dll" DESTINATION bin)
endif()
