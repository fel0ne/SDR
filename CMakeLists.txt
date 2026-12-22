cmake_minimum_required(VERSION 3.16)
project(PlutoSDR )

set(CMAKE_BUILD_TYPE Debug)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)


set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/glfw)


include_directories(src)
include_directories(third_party/imgui)
include_directories(third_party/imgui/backends)
include_directories(third_party/implot)
include_directories(third_party/glfw/include) 
# Ищем библиотеку SoapySDR
find_package(SoapySDR REQUIRED)


add_executable(main 
    src/main.cpp
    src/app_state.cpp
    src/dsp.cpp
    src/pcm_player.cpp
    src/sdr_worker.cpp
    src/gui.cpp

    third_party/imgui/imgui.cpp
    third_party/imgui/imgui_draw.cpp
    third_party/imgui/imgui_tables.cpp
    third_party/imgui/imgui_widgets.cpp
    third_party/imgui/backends/imgui_impl_glfw.cpp
    third_party/imgui/backends/imgui_impl_opengl3.cpp
    

    third_party/implot/implot.cpp
    third_party/implot/implot_items.cpp
)

set_source_files_properties(src/dsp.cpp src/sdr_worker.cpp PROPERTIES COMPILE_OPTIONS "-O2")


find_package(OpenGL REQUIRED)
find_package(PNG QUIET)
find_package(JPEG QUIET)

# Линкуем библиотеки к исполняемому файлу
target_link_libraries(main PRIVATE 
    ${SoapySDR_LIBRARIES} 
    glfw 
    OpenGL::GL 
    m 
    ${CMAKE_DL_LIBS}
)

if(PNG_FOUND)
    target_compile_definitions(main PRIVATE HAS_LIBPNG=1)
    target_include_directories(main PRIVATE ${PNG_INCLUDE_DIRS})
    target_link_libraries(main PRIVATE ${PNG_LIBRARIES})
endif()

if(JPEG_FOUND)
    target_compile_definitions(main PRIVATE HAS_LIBJPEG=1)
    target_include_directories(main PRIVATE ${JPEG_INCLUDE_DIRS})
    target_link_libraries(main PRIVATE ${JPEG_LIBRARIES})
endif()