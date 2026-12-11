
set(CMAKE_INCLUDE_CURRENT_DIR ON)

add_executable(renderer_example
        renderer_example.cpp
        gl_renderer.cpp
        gl_renderer.h
        plane_fit.h
        ply_import.h
        slider.h
        view_camera.h
        glad.c
)

target_include_directories(renderer_example PRIVATE include)
# The generated C++ wrapper (header-only): include paths only, nothing to link.
target_link_libraries(renderer_example PRIVATE dew::await)
cmrc_add_resource_library(renderer_example_shaders ALIAS renderer_example::shaders NAMESPACE shaders
        shaders/aabb.frag
        shaders/aabb.vert
        shaders/skybox.frag
        shaders/skybox.vert
        shaders/points.frag
        shaders/points.vert
        shaders/dynpoints.frag
        shaders/dynpoints_1.vert
        shaders/dynpoints_3.vert
        shaders/dynpoints_crossfade.vert
        shaders/axis_gizmo.vert
        shaders/axis_gizmo.frag
        shaders/origin_anchor.vert
        shaders/origin_anchor.frag
        shaders/environment.vert
        shaders/environment.frag
        shaders/node_bbox.vert
        shaders/node_bbox.frag
        shaders/plane.vert
        shaders/plane.frag
        shaders/depth_read.vert
        shaders/depth_read.frag
)
cmrc_add_resource_library(renderer_example_textures ALIAS renderer_example::textures NAMESPACE textures
        textures/back.jpg
        textures/bottom.jpg
        textures/front.jpg
        textures/left.jpg
        textures/right.jpg
        textures/top.jpg
)

# vui::ui is the toolkit; it brings the window layer (vui::vui) and vio, the loop both run on. This
# example is a host with a loop of its own, as query_async is, so it links its own vio.
target_link_libraries(renderer_example PRIVATE dew_render dew_converter fmt glm renderer_example::shaders renderer_example::textures vui::ui)
copy_dll_for_target(renderer_example dew_render dew_converter dew_core)
setWarningFlagsForTarget(renderer_example)
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    target_compile_options(renderer_example PRIVATE -Wno-language-extension-token -Wno-missing-designated-field-initializers)
elseif(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(renderer_example PRIVATE -Wno-missing-field-initializers)
endif()
set_source_files_properties(glad.c PROPERTIES COMPILE_OPTIONS "$<$<C_COMPILER_ID:GNU>:-Wno-pedantic>")
set_example_properties(renderer_example)
