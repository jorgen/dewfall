#include "gl_renderer.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <fmt/printf.h>

#define CMRC_NO_EXCEPTIONS 1
#include <cmrc/cmrc.hpp>

#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable : 4201)
#pragma warning(disable : 4127)
#endif
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#ifdef _MSC_VER
#pragma warning(pop)
#endif

CMRC_DECLARE(shaders);

struct shader_deleter
{
  shader_deleter(GLuint shader_id)
    : shader(shader_id)
  {
  }
  ~shader_deleter()
  {
    if (shader)
      glDeleteShader(shader);
  }
  GLuint shader;
};

GLuint cast_to_uint(void *ptr)
{
  intptr_t p = reinterpret_cast<intptr_t>(ptr);
  return GLuint(p);
}

void *cast_from_uint(GLuint data)
{
  intptr_t p(data);
  return reinterpret_cast<void *>(p);
}

int type_to_glformat(dew_type_t type)
{
  switch (type)
  {
  case dew_type_u8:
    return GL_UNSIGNED_BYTE;
  case dew_type_i8:
    return GL_BYTE;
  case dew_type_u16:
    return GL_UNSIGNED_SHORT;
  case dew_type_i16:
    return GL_SHORT;
  case dew_type_u32:
    return GL_UNSIGNED_INT;
  case dew_type_i32:
    return GL_INT;
  case dew_type_r32:
    return GL_FLOAT;
  case dew_type_r64:
#ifdef __EMSCRIPTEN__
    return GL_INVALID_VALUE; // WebGL2 has no double vertex attributes; positions are always r32 here
#else
    return GL_DOUBLE;
#endif
  default:
    return GL_INVALID_VALUE;
  }
}

int component_to_tex_format(dew_components_t components)
{
  switch (components)
  {
  case dew_components_1:
    return GL_RED;
  case dew_components_2:
    return GL_RG;
  case dew_components_3:
    return GL_RGB;
  case dew_components_4:
    return GL_RGBA;
  default:
    break;
  }

  fmt::print(stderr, "initializing buffer with invalid component.");
  return GL_RGB;
}

int create_shader(const GLchar *shader, GLint size, GLenum shader_type)
{
  GLuint s = glCreateShader(shader_type);
#ifdef __EMSCRIPTEN__
  // The shader sources begin with the desktop "#version 330" line. WebGL2/GLES3 needs "#version 300 es"
  // plus an explicit default float/int precision (fragment shaders have no default float precision in
  // ES3). Rewrite just the leading #version line at load time so the shader bodies stay single-source.
  std::string src(shader, shader + size);
  size_t first_nl = src.find('\n');
  std::string body = (first_nl == std::string::npos) ? std::string() : src.substr(first_nl + 1);
  src = "#version 300 es\nprecision highp float;\nprecision highp int;\n" + body;
  const GLchar *src_ptr = src.c_str();
  GLint src_len = GLint(src.size());
  glShaderSource(s, 1, &src_ptr, &src_len);
#else
  glShaderSource(s, 1, &shader, &size);
#endif
  glCompileShader(s);

  GLint status;
  glGetShaderiv(s, GL_COMPILE_STATUS, &status);
  if (status == GL_FALSE)
  {
    GLint logSize = 0;
    glGetShaderiv(s, GL_INFO_LOG_LENGTH, &logSize);
    std::vector<GLchar> errorLog(logSize);
    glGetShaderInfoLog(s, logSize, &logSize, errorLog.data());
    fmt::print(stderr, "Failed to create shader:\n{}.\n", (const char *)errorLog.data());
    glDeleteShader(s);
    return 0;
  }
  return s;
}

int create_program(const char *vertex_shader, size_t vertex_size, const char *fragment_shader, size_t fragment_size)
{
  GLuint vs = create_shader(vertex_shader, GLint(vertex_size), GL_VERTEX_SHADER);
  shader_deleter delete_vs(vs);

  GLuint fs = create_shader(fragment_shader, GLint(fragment_size), GL_FRAGMENT_SHADER);
  shader_deleter delete_fs(fs);

  GLuint program = glCreateProgram();
  glAttachShader(program, vs);
  glAttachShader(program, fs);

  glLinkProgram(program);

  GLint isLinked = 0;
  glGetProgramiv(program, GL_LINK_STATUS, (int *)&isLinked);
  if (isLinked == GL_FALSE)
  {
    GLint maxLength = 0;
    glGetProgramiv(program, GL_INFO_LOG_LENGTH, &maxLength);

    // The maxLength includes the NULL character
    std::vector<GLchar> infoLog(maxLength);
    glGetProgramInfoLog(program, maxLength, &maxLength, &infoLog[0]);

    // We don't need the program anymore.
    glDeleteProgram(program);
    fmt::print(stderr, "Failed to link program:\n{}\n", infoLog.data());
    return 0;
  }

  glDetachShader(program, vs);
  glDetachShader(program, fs);

  return program;
}

gl_frame_handler::~gl_frame_handler()
{
}

gl_aabb_handler::gl_aabb_handler()
  : is_initialized(false)
{
}

gl_aabb_handler::~gl_aabb_handler()
{
  if (program)
    glDeleteProgram(program);
  if (vao)
    glDeleteVertexArrays(1, &vao);
}

void gl_aabb_handler::initialize()
{
  is_initialized = true;
  auto shaderfs = cmrc::shaders::get_filesystem();
  auto vertex_shader = shaderfs.open("shaders/aabb.vert");
  auto fragment_shader = shaderfs.open("shaders/aabb.frag");

  program = create_program(vertex_shader.begin(), vertex_shader.end() - vertex_shader.begin(), fragment_shader.begin(), fragment_shader.end() - fragment_shader.begin());
  glUseProgram(program);
  attrib_position = glGetAttribLocation(program, "position");
  attrib_color = glGetAttribLocation(program, "color");
  uniform_pv = glGetUniformLocation(program, "pv");

  glGenVertexArrays(1, &vao);
  glBindVertexArray(vao);

  GLuint tmp_buffer;
  glGenBuffers(1, &tmp_buffer);
  glBindBuffer(GL_ARRAY_BUFFER, tmp_buffer);
  glEnableVertexAttribArray(attrib_position);
  glEnableVertexAttribArray(attrib_color);
  glBindVertexArray(0);
  glDeleteBuffers(1, &tmp_buffer);
  glBindVertexArray(0);
}

void gl_aabb_handler::draw(dew_draw_group_t &group)
{
  if (!is_initialized)
    initialize();
  glUseProgram(program);

  glBindVertexArray(vao);
  glUseProgram(program);
  int index_buffer_type = GL_INVALID_VALUE;
  for (int i = 0; i < group.buffers_size; i++)
  {
    auto &buffer = group.buffers[i];
    dew_aabb_mesh_buffer_mapping_t buffer_mapping = dew_aabb_mesh_buffer_mapping_t(buffer.buffer_mapping);
    switch (buffer_mapping)
    {
    case dew_aabb_bm_color: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(attrib_color, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_TRUE, 0, 0);
      break;
    }
    case dew_aabb_bm_position: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(attrib_position, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_FALSE, 0, 0);
      break;
    }
    case dew_aabb_bm_index: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, gl_buffer->id);
      index_buffer_type = type_to_glformat(gl_buffer->type);
      break;
    }
    case dew_aabb_bm_camera: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glUniformMatrix4fv(uniform_pv, 1, GL_FALSE, (const GLfloat *)gl_buffer->data);
      break;
    }
    }
  }

  glDrawElements(GL_TRIANGLES, group.draw_size, index_buffer_type, 0);
  glBindVertexArray(0);
}

gl_dyn_points_handler::gl_dyn_points_handler()
  : is_initialized(false)
{
}

gl_dyn_points_handler::~gl_dyn_points_handler()
{
  for (auto &gl_handle : gl_handles)
  {
    if (gl_handle.program)
      glDeleteProgram(gl_handle.program);
    if (gl_handle.vao)
      glDeleteVertexArrays(1, &gl_handle.vao);
  }
  if (crossfade_handle.program)
    glDeleteProgram(crossfade_handle.program);
  if (crossfade_handle.vao)
    glDeleteVertexArrays(1, &crossfade_handle.vao);
}

static gl_dyn_points_handler::gap_uniforms_t find_gap_uniforms(GLuint program)
{
  return {glGetUniformLocation(program, "gap_fill"), glGetUniformLocation(program, "point_gap"), glGetUniformLocation(program, "lod_density_px"), glGetUniformLocation(program, "octant_center"),
          glGetUniformLocation(program, "octant_open")};
}

static void set_gap_uniforms(const gl_dyn_points_handler::gap_uniforms_t &uniforms, const dew_draw_group_t &group, float gap_fill)
{
  glUniform1f(uniforms.gap_fill, gap_fill);
  glUniform1f(uniforms.point_gap, group.point_gap);
  glUniform1f(uniforms.lod_density_px, group.lod_density_px);
  glUniform3fv(uniforms.octant_center, 1, group.octant_center);
  glUniform4fv(uniforms.octant_open, 2, group.octant_open);
}

void gl_dyn_points_handler::initialize()
{
  is_initialized = true;
  for (int i = 0; i < 2; i++)
  {
    auto &gl_handle = gl_handles[i];
    auto shaderfs = cmrc::shaders::get_filesystem();
    auto vertex_shader = i == 0 ? shaderfs.open("shaders/dynpoints_1.vert") : shaderfs.open("shaders/dynpoints_3.vert");
    auto fragment_shader = shaderfs.open("shaders/dynpoints.frag");

    gl_handle.program = create_program(vertex_shader.begin(), vertex_shader.end() - vertex_shader.begin(), fragment_shader.begin(), fragment_shader.end() - fragment_shader.begin());
    glUseProgram(gl_handle.program);
    gl_handle.rgb_position = glGetAttribLocation(gl_handle.program, "rgb");
    gl_handle.vertex_position = glGetAttribLocation(gl_handle.program, "position");
    gl_handle.rep_level_position = glGetAttribLocation(gl_handle.program, "rep_level");
    gl_handle.uniform_camera = glGetUniformLocation(gl_handle.program, "camera");
    gl_handle.uniform_point_scale = glGetUniformLocation(gl_handle.program, "point_scale");
    gl_handle.uniform_lod_px_scale = glGetUniformLocation(gl_handle.program, "lod_px_scale");
    gl_handle.uniform_lod_density_scale = glGetUniformLocation(gl_handle.program, "lod_density_scale");
    gl_handle.gap = find_gap_uniforms(gl_handle.program);

    glGenVertexArrays(1, &gl_handle.vao);
    glBindVertexArray(gl_handle.vao);

    GLuint tmp_buffer;
    glGenBuffers(1, &tmp_buffer);
    glBindBuffer(GL_ARRAY_BUFFER, tmp_buffer);
    glEnableVertexAttribArray(gl_handle.vertex_position);
    glEnableVertexAttribArray(gl_handle.rgb_position);
    if (gl_handle.rep_level_position >= 0)
      glEnableVertexAttribArray(gl_handle.rep_level_position);
    glBindVertexArray(0);
    glDeleteBuffers(1, &tmp_buffer);
    glBindVertexArray(0);
  }

  // Initialize crossfade shader
  {
    auto shaderfs = cmrc::shaders::get_filesystem();
    auto vertex_shader = shaderfs.open("shaders/dynpoints_crossfade.vert");
    auto fragment_shader = shaderfs.open("shaders/dynpoints.frag");

    crossfade_handle.program = create_program(vertex_shader.begin(), vertex_shader.end() - vertex_shader.begin(), fragment_shader.begin(), fragment_shader.end() - fragment_shader.begin());
    glUseProgram(crossfade_handle.program);
    crossfade_handle.vertex_position = glGetAttribLocation(crossfade_handle.program, "position");
    crossfade_handle.rgb_position = glGetAttribLocation(crossfade_handle.program, "rgb");
    crossfade_handle.old_rgb_position = glGetAttribLocation(crossfade_handle.program, "old_rgb");
    crossfade_handle.rep_level_position = glGetAttribLocation(crossfade_handle.program, "rep_level");
    crossfade_handle.uniform_camera = glGetUniformLocation(crossfade_handle.program, "camera");
    crossfade_handle.uniform_point_scale = glGetUniformLocation(crossfade_handle.program, "point_scale");
    crossfade_handle.uniform_params = glGetUniformLocation(crossfade_handle.program, "params");
    crossfade_handle.uniform_lod_px_scale = glGetUniformLocation(crossfade_handle.program, "lod_px_scale");
    crossfade_handle.uniform_lod_density_scale = glGetUniformLocation(crossfade_handle.program, "lod_density_scale");
    crossfade_handle.gap = find_gap_uniforms(crossfade_handle.program);

    glGenVertexArrays(1, &crossfade_handle.vao);
    glBindVertexArray(crossfade_handle.vao);

    GLuint tmp_buffer;
    glGenBuffers(1, &tmp_buffer);
    glBindBuffer(GL_ARRAY_BUFFER, tmp_buffer);
    glEnableVertexAttribArray(crossfade_handle.vertex_position);
    glEnableVertexAttribArray(crossfade_handle.rgb_position);
    if (crossfade_handle.old_rgb_position >= 0)
      glEnableVertexAttribArray(crossfade_handle.old_rgb_position);
    if (crossfade_handle.rep_level_position >= 0)
      glEnableVertexAttribArray(crossfade_handle.rep_level_position);
    glBindVertexArray(0);
    glDeleteBuffers(1, &tmp_buffer);
    glBindVertexArray(0);
  }
}

void gl_dyn_points_handler::draw(dew_draw_group_t &group, color_components_t color_components, float point_scale, float gap_fill)
{
  if (!is_initialized)
    initialize();

  auto &gl_handle = gl_handles[int(color_components)];

#ifndef __EMSCRIPTEN__
  glEnable(GL_VERTEX_PROGRAM_POINT_SIZE); // WebGL2/GLES3 always honours gl_PointSize; the enum does not exist there
#endif

  glBindVertexArray(gl_handle.vao);
  glUseProgram(gl_handle.program);
  glUniform1f(gl_handle.uniform_point_scale, point_scale);
  glUniform1f(gl_handle.uniform_lod_px_scale, group.lod_px_scale);
  glUniform1f(gl_handle.uniform_lod_density_scale, group.lod_density_scale);
  set_gap_uniforms(gl_handle.gap, group, gap_fill);
  for (int i = 0; i < group.buffers_size; i++)
  {
    auto &buffer = group.buffers[i];
    auto buffer_mapping = dew_dyn_points_buffer_mapping_t(buffer.buffer_mapping);
    switch (buffer_mapping)
    {
    case dew_dyn_points_bm_vertex: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(gl_handle.vertex_position, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_FALSE, 0, 0);
      break;
    }
    case dew_dyn_points_bm_color: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(gl_handle.rgb_position, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_TRUE, 0, 0);
      break;
    }
    case dew_dyn_points_bm_replevel: {
      if (gl_handle.rep_level_position >= 0 && buffer.user_ptr)
      {
        gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
        glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
        glVertexAttribPointer(gl_handle.rep_level_position, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_TRUE, 0, 0);
      }
      break;
    }
    case dew_dyn_points_bm_camera: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glUniformMatrix4fv(gl_handle.uniform_camera, 1, GL_FALSE, (const GLfloat *)gl_buffer->data);
      break;
    }
    case dew_dyn_points_bm_old_color:
    case dew_dyn_points_bm_params:
      break;
    }
  }

  // Per-point LOD is decided in the shader (rep_level vs the point's own distance) -- one opaque draw.
  glDrawArrays(GL_POINTS, 0, group.draw_size);
  glBindVertexArray(0);
}

void gl_dyn_points_handler::draw_crossfade(dew_draw_group_t &group, float point_scale, float gap_fill)
{
  if (!is_initialized)
    initialize();

#ifndef __EMSCRIPTEN__
  glEnable(GL_VERTEX_PROGRAM_POINT_SIZE); // WebGL2/GLES3 always honours gl_PointSize; the enum does not exist there
#endif
  // No blending: the node crossfade is now folded into the per-point screen-door (opaque), same as steady.

  glBindVertexArray(crossfade_handle.vao);
  glUseProgram(crossfade_handle.program);
  glUniform1f(crossfade_handle.uniform_point_scale, point_scale);
  glUniform1f(crossfade_handle.uniform_lod_px_scale, group.lod_px_scale);
  glUniform1f(crossfade_handle.uniform_lod_density_scale, group.lod_density_scale);
  set_gap_uniforms(crossfade_handle.gap, group, gap_fill);
  for (int i = 0; i < group.buffers_size; i++)
  {
    auto &buffer = group.buffers[i];
    auto buffer_mapping = dew_dyn_points_buffer_mapping_t(buffer.buffer_mapping);
    switch (buffer_mapping)
    {
    case dew_dyn_points_bm_vertex: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(crossfade_handle.vertex_position, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_FALSE, 0, 0);
      break;
    }
    case dew_dyn_points_bm_color: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(crossfade_handle.rgb_position, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_TRUE, 0, 0);
      break;
    }
    case dew_dyn_points_bm_camera: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glUniformMatrix4fv(crossfade_handle.uniform_camera, 1, GL_FALSE, (const GLfloat *)gl_buffer->data);
      break;
    }
    case dew_dyn_points_bm_old_color: {
      if (crossfade_handle.old_rgb_position >= 0)
      {
        gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
        glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
        glVertexAttribPointer(crossfade_handle.old_rgb_position, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_TRUE, 0, 0);
      }
      break;
    }
    case dew_dyn_points_bm_params: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glUniform4fv(crossfade_handle.uniform_params, 1, (const GLfloat *)gl_buffer->data);
      break;
    }
    case dew_dyn_points_bm_replevel: {
      if (crossfade_handle.rep_level_position >= 0 && buffer.user_ptr)
      {
        gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
        glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
        glVertexAttribPointer(crossfade_handle.rep_level_position, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_TRUE, 0, 0);
      }
      break;
    }
    }
  }

  // Per-point LOD * node fade folded into the shader screen-door -- one opaque draw.
  glDrawArrays(GL_POINTS, 0, group.draw_size);
  glBindVertexArray(0);
}

gl_flat_points_handler::gl_flat_points_handler()
  : vao(0)
  , program(0)
  , is_initialized(false)
{
}

gl_flat_points_handler::~gl_flat_points_handler()
{
  if (program)
    glDeleteProgram(program);
  if (vao)
    glDeleteVertexArrays(1, &vao);
}

void gl_flat_points_handler::initialize()
{
  is_initialized = true;
  auto shaderfs = cmrc::shaders::get_filesystem();
  auto vertex_shader = shaderfs.open("shaders/points.vert");
  auto fragment_shader = shaderfs.open("shaders/points.frag");

  program = create_program(vertex_shader.begin(), vertex_shader.end() - vertex_shader.begin(), fragment_shader.begin(), fragment_shader.end() - fragment_shader.begin());
  glUseProgram(program);
  attrib_position = glGetAttribLocation(program, "position");
  attrib_color = glGetAttribLocation(program, "color");
  uniform_camera = glGetUniformLocation(program, "camera");

  glGenVertexArrays(1, &vao);
  glBindVertexArray(vao);

  GLuint tmp_buffer;
  glGenBuffers(1, &tmp_buffer);
  glBindBuffer(GL_ARRAY_BUFFER, tmp_buffer);
  glEnableVertexAttribArray(attrib_position);
  glEnableVertexAttribArray(attrib_color);
  glBindVertexArray(0);
  glDeleteBuffers(1, &tmp_buffer);
  glBindVertexArray(0);
}

void gl_flat_points_handler::draw(dew_draw_group_t &group)
{
  if (!is_initialized)
    initialize();
  glUseProgram(program);

  glBindVertexArray(vao);
  glUseProgram(program);

  for (int i = 0; i < group.buffers_size; i++)
  {
    auto &buffer = group.buffers[i];
    auto buffer_mapping = dew_buffer_mapping_t(buffer.buffer_mapping);
    switch (buffer_mapping)
    {
    case dew_bm_color: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(attrib_color, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_TRUE, 0, 0);
      break;
    }
    case dew_bm_vertex: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(attrib_position, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_FALSE, 0, 0);
      break;
    }
    case dew_bm_camera: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glUniformMatrix4fv(uniform_camera, 1, GL_FALSE, (const GLfloat *)gl_buffer->data);
      break;
    }
    }
  }

  glDrawArrays(GL_POINTS, 0, group.draw_size);
  glBindVertexArray(0);
}

gl_skybox_handler::gl_skybox_handler()
  : is_initialized(false)
{
}

gl_skybox_handler::~gl_skybox_handler()
{
  if (program)
    glDeleteProgram(program);
  if (vao)
    glDeleteVertexArrays(1, &vao);
}

void gl_skybox_handler::initialize()
{
  is_initialized = true;
  auto shaderfs = cmrc::shaders::get_filesystem();
  auto vertex_shader = shaderfs.open("shaders/skybox.vert");
  auto fragment_shader = shaderfs.open("shaders/skybox.frag");

  program = create_program(vertex_shader.begin(), vertex_shader.end() - vertex_shader.begin(), fragment_shader.begin(), fragment_shader.end() - fragment_shader.begin());
  glUseProgram(program);
  attrib_vertex = glGetAttribLocation(program, "vertex");
  uniform_inverse_vp = glGetUniformLocation(program, "inverse_vp");
  uniform_skybox = glGetUniformLocation(program, "skybox");
  uniform_camera_pos = glGetUniformLocation(program, "camera_pos");

  glGenVertexArrays(1, &vao);
  glBindVertexArray(vao);

  GLuint tmp_buffer;
  glGenBuffers(1, &tmp_buffer);
  glBindBuffer(GL_ARRAY_BUFFER, tmp_buffer);
  glEnableVertexAttribArray(attrib_vertex);
  glBindVertexArray(0);
  glDeleteBuffers(1, &tmp_buffer);
  glBindVertexArray(0);
}

void gl_skybox_handler::draw(dew_draw_group_t &group)
{
  if (!is_initialized)
    initialize();
  glUseProgram(program);
  glBindVertexArray(vao);
  glUseProgram(program);
  for (int i = 0; i < group.buffers_size; i++)
  {
    auto &buffer = group.buffers[i];
    auto buffer_mapping = dew_skybox_buffer_mapping_t(buffer.buffer_mapping);
    switch (buffer_mapping)
    {
    case dew_skybox_bm_vertex: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(attrib_vertex, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_FALSE, 0, 0);
      break;
    }
    case dew_skybox_bm_inverse_view_projection: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glUniformMatrix4fv(uniform_inverse_vp, 1, GL_FALSE, (const GLfloat *)gl_buffer->data);
      break;
    }
    case dew_skybox_bm_camera_pos: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glUniform3fv(uniform_camera_pos, 1, (const GLfloat *)gl_buffer->data);
      break;
    }
    case dew_skybox_bm_cube_map_texture: {
      gl_texture_t *gl_texture = static_cast<gl_texture_t *>(buffer.user_ptr);
      glActiveTexture(GL_TEXTURE0);
      glBindTexture(GL_TEXTURE_CUBE_MAP, gl_texture->id);
      glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
      glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
      glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
      glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
      glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
      break;
    }
    }
  }
  glDisable(GL_DEPTH_TEST);
  glDrawArrays(GL_TRIANGLES, 0, 3);
  glEnable(GL_DEPTH_TEST);
  glBindVertexArray(0);
}

gl_environment_handler::gl_environment_handler()
  : is_initialized(false)
{
}

gl_environment_handler::~gl_environment_handler()
{
  if (program)
    glDeleteProgram(program);
  if (vao)
    glDeleteVertexArrays(1, &vao);
}

void gl_environment_handler::initialize()
{
  is_initialized = true;
  auto shaderfs = cmrc::shaders::get_filesystem();
  auto vertex_shader = shaderfs.open("shaders/environment.vert");
  auto fragment_shader = shaderfs.open("shaders/environment.frag");

  program = create_program(vertex_shader.begin(), vertex_shader.end() - vertex_shader.begin(), fragment_shader.begin(), fragment_shader.end() - fragment_shader.begin());
  glUseProgram(program);
  attrib_vertex = glGetAttribLocation(program, "vertex");
  uniform_inverse_vp = glGetUniformLocation(program, "inverse_vp");
  uniform_camera_pos = glGetUniformLocation(program, "camera_pos");
  uniform_params = glGetUniformLocation(program, "params");

  glGenVertexArrays(1, &vao);
  glBindVertexArray(vao);

  GLuint tmp_buffer;
  glGenBuffers(1, &tmp_buffer);
  glBindBuffer(GL_ARRAY_BUFFER, tmp_buffer);
  glEnableVertexAttribArray(attrib_vertex);
  glBindVertexArray(0);
  glDeleteBuffers(1, &tmp_buffer);
  glBindVertexArray(0);
}

void gl_environment_handler::draw(dew_draw_group_t &group)
{
  if (!is_initialized)
    initialize();
  glUseProgram(program);
  glBindVertexArray(vao);
  for (int i = 0; i < group.buffers_size; i++)
  {
    auto &buffer = group.buffers[i];
    auto buffer_mapping = dew_environment_buffer_mapping_t(buffer.buffer_mapping);
    switch (buffer_mapping)
    {
    case dew_environment_bm_vertex: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(attrib_vertex, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_FALSE, 0, 0);
      break;
    }
    case dew_environment_bm_inverse_view_projection: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glUniformMatrix4fv(uniform_inverse_vp, 1, GL_FALSE, (const GLfloat *)gl_buffer->data);
      break;
    }
    case dew_environment_bm_camera_pos: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glUniform3fv(uniform_camera_pos, 1, (const GLfloat *)gl_buffer->data);
      break;
    }
    case dew_environment_bm_params: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glUniform4fv(uniform_params, 1, (const GLfloat *)gl_buffer->data);
      break;
    }
    }
  }
  glDisable(GL_DEPTH_TEST);
  glDrawArrays(GL_TRIANGLES, 0, 3);
  glEnable(GL_DEPTH_TEST);
  glBindVertexArray(0);
}

gl_plane_handler::~gl_plane_handler()
{
  if (program)
    glDeleteProgram(program);
  if (vao)
    glDeleteVertexArrays(1, &vao);
}

void gl_plane_handler::initialize()
{
  is_initialized = true;
  auto shaderfs = cmrc::shaders::get_filesystem();
  auto vertex_shader = shaderfs.open("shaders/plane.vert");
  auto fragment_shader = shaderfs.open("shaders/plane.frag");
  program = create_program(vertex_shader.begin(), vertex_shader.end() - vertex_shader.begin(), fragment_shader.begin(), fragment_shader.end() - fragment_shader.begin());
  uniform_to_clip = glGetUniformLocation(program, "to_clip");
  uniform_shape = glGetUniformLocation(program, "shape");
  uniform_strength = glGetUniformLocation(program, "strength");
  // The corners come from gl_VertexID, so there is nothing in it.
  glGenVertexArrays(1, &vao);
}

void gl_plane_handler::draw(const float (&to_clip)[16])
{
  if (!is_initialized)
    initialize();
  glUseProgram(program);
  glBindVertexArray(vao);
  glUniformMatrix4fv(uniform_to_clip, 1, GL_FALSE, to_clip);
  glEnable(GL_BLEND);
  // The picture stays opaque.
  glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
  glDepthMask(GL_FALSE);
  for (const bool hidden : {true, false})
  {
    glDepthFunc(hidden ? GL_GEQUAL : GL_LESS);
    glUniform1f(uniform_strength, hidden ? 0.3f : 1.0f);
    glUniform1i(uniform_shape, 0);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    // As lines as well: seen from within its plane there is nothing of the disc to see.
    glUniform1i(uniform_shape, 1);
    glDrawArrays(GL_LINE_LOOP, 0, 96);
    glUniform1i(uniform_shape, 2);
    glDrawArrays(GL_LINES, 0, 2);
  }
  glDepthFunc(GL_LESS);
  glDepthMask(GL_TRUE);
  glDisable(GL_BLEND);
  glBindVertexArray(0);
}

gl_depth_reader::~gl_depth_reader()
{
  if (program)
    glDeleteProgram(program);
  if (vao)
    glDeleteVertexArrays(1, &vao);
}

void gl_depth_reader::initialize()
{
  is_initialized = true;
  auto shaderfs = cmrc::shaders::get_filesystem();
  auto vertex_shader = shaderfs.open("shaders/depth_read.vert");
  auto fragment_shader = shaderfs.open("shaders/depth_read.frag");
  program = create_program(vertex_shader.begin(), vertex_shader.end() - vertex_shader.begin(), fragment_shader.begin(), fragment_shader.end() - fragment_shader.begin());
  uniform_depths = glGetUniformLocation(program, "depths");
  uniform_corner = glGetUniformLocation(program, "corner");
  glGenVertexArrays(1, &vao);
}

void gl_depth_reader::begin(int viewport_width, int viewport_height)
{
  if (!is_initialized)
    initialize();
  glGetIntegerv(GL_FRAMEBUFFER_BINDING, &shown_framebuffer);
  glGenFramebuffers(2, framebuffers);
  glGenTextures(2, textures);
  glBindTexture(GL_TEXTURE_2D, textures[0]);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, viewport_width, viewport_height, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glBindTexture(GL_TEXTURE_2D, 0);
  glBindFramebuffer(GL_FRAMEBUFFER, framebuffers[0]);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, textures[0], 0);
  const GLenum no_color = GL_NONE;
  glDrawBuffers(1, &no_color);
}

std::vector<float> gl_depth_reader::end(int x, int y, int width, int height)
{
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_2D, textures[1]);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glBindFramebuffer(GL_FRAMEBUFFER, framebuffers[1]);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, textures[1], 0);
  glViewport(0, 0, width, height);
  glDisable(GL_DEPTH_TEST);
  glDisable(GL_BLEND);
  glDisable(GL_DITHER);
  glBindTexture(GL_TEXTURE_2D, textures[0]);
  glUseProgram(program);
  glUniform1i(uniform_depths, 0);
  glUniform2i(uniform_corner, x, y);
  glBindVertexArray(vao);
  glDrawArrays(GL_TRIANGLES, 0, 3);
  glBindVertexArray(0);
  glBindTexture(GL_TEXTURE_2D, 0);

  std::vector<unsigned char> bytes(size_t(width) * size_t(height) * 4);
  glPixelStorei(GL_PACK_ALIGNMENT, 4);
  glReadPixels(0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, bytes.data());
  std::vector<float> depths(size_t(width) * size_t(height));
  for (size_t i = 0; i < depths.size(); i++)
    depths[i] = std::bit_cast<float>(uint32_t(bytes[i * 4]) | uint32_t(bytes[i * 4 + 1]) << 8 | uint32_t(bytes[i * 4 + 2]) << 16 | uint32_t(bytes[i * 4 + 3]) << 24);

  glEnable(GL_DITHER);
  glEnable(GL_DEPTH_TEST);
  glBindFramebuffer(GL_FRAMEBUFFER, GLuint(shown_framebuffer));
  glDeleteFramebuffers(2, framebuffers);
  glDeleteTextures(2, textures);
  return depths;
}

gl_axis_gizmo_handler::gl_axis_gizmo_handler()
  : is_initialized(false)
{
}

gl_axis_gizmo_handler::~gl_axis_gizmo_handler()
{
  if (program)
    glDeleteProgram(program);
  if (vao)
    glDeleteVertexArrays(1, &vao);
}

void gl_axis_gizmo_handler::initialize()
{
  is_initialized = true;
  auto shaderfs = cmrc::shaders::get_filesystem();
  auto vertex_shader = shaderfs.open("shaders/axis_gizmo.vert");
  auto fragment_shader = shaderfs.open("shaders/axis_gizmo.frag");

  program = create_program(vertex_shader.begin(), vertex_shader.end() - vertex_shader.begin(), fragment_shader.begin(), fragment_shader.end() - fragment_shader.begin());
  glUseProgram(program);
  attrib_position = glGetAttribLocation(program, "position");
  attrib_color = glGetAttribLocation(program, "color");
  uniform_pv = glGetUniformLocation(program, "pv");

  glGenVertexArrays(1, &vao);
  glBindVertexArray(vao);

  GLuint tmp_buffer;
  glGenBuffers(1, &tmp_buffer);
  glBindBuffer(GL_ARRAY_BUFFER, tmp_buffer);
  glEnableVertexAttribArray(attrib_position);
  glEnableVertexAttribArray(attrib_color);
  glBindVertexArray(0);
  glDeleteBuffers(1, &tmp_buffer);
  glBindVertexArray(0);
}

void gl_axis_gizmo_handler::draw(dew_draw_group_t &group, int viewport_width, int viewport_height)
{
  (void)viewport_width;
  (void)viewport_height;
  if (!is_initialized)
    initialize();

  int gizmo_size = 120;
  int margin = 10;

  GLint prev_viewport[4];
  glGetIntegerv(GL_VIEWPORT, prev_viewport);

  glViewport(inset_left + margin, margin, gizmo_size, gizmo_size);
  glDisable(GL_DEPTH_TEST);

  glUseProgram(program);
  glBindVertexArray(vao);
  for (int i = 0; i < group.buffers_size; i++)
  {
    auto &buffer = group.buffers[i];
    auto buffer_mapping = dew_axis_gizmo_buffer_mapping_t(buffer.buffer_mapping);
    switch (buffer_mapping)
    {
    case dew_axis_gizmo_bm_color: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(attrib_color, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_TRUE, 0, 0);
      break;
    }
    case dew_axis_gizmo_bm_position: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(attrib_position, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_FALSE, 0, 0);
      break;
    }
    case dew_axis_gizmo_bm_camera: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glUniformMatrix4fv(uniform_pv, 1, GL_FALSE, (const GLfloat *)gl_buffer->data);
      break;
    }
    }
  }

  glLineWidth(2.0f);
  glDrawArrays(GL_LINES, 0, group.draw_size);
  glLineWidth(1.0f);
  glBindVertexArray(0);

  glEnable(GL_DEPTH_TEST);
  glViewport(prev_viewport[0], prev_viewport[1], prev_viewport[2], prev_viewport[3]);
}

gl_node_bbox_handler::gl_node_bbox_handler()
{
}

gl_node_bbox_handler::~gl_node_bbox_handler()
{
  if (program)
    glDeleteProgram(program);
  if (vao)
    glDeleteVertexArrays(1, &vao);
}

void gl_node_bbox_handler::initialize()
{
  is_initialized = true;
  auto shaderfs = cmrc::shaders::get_filesystem();
  auto vertex_shader = shaderfs.open("shaders/node_bbox.vert");
  auto fragment_shader = shaderfs.open("shaders/node_bbox.frag");

  program = create_program(vertex_shader.begin(), vertex_shader.end() - vertex_shader.begin(), fragment_shader.begin(), fragment_shader.end() - fragment_shader.begin());
  glUseProgram(program);
  attrib_position = glGetAttribLocation(program, "position");
  attrib_color = glGetAttribLocation(program, "color");
  uniform_pv = glGetUniformLocation(program, "pv");

  glGenVertexArrays(1, &vao);
  glBindVertexArray(vao);

  GLuint tmp_buffer;
  glGenBuffers(1, &tmp_buffer);
  glBindBuffer(GL_ARRAY_BUFFER, tmp_buffer);
  glEnableVertexAttribArray(attrib_position);
  glEnableVertexAttribArray(attrib_color);
  glBindVertexArray(0);
  glDeleteBuffers(1, &tmp_buffer);
  glBindVertexArray(0);
}

void gl_node_bbox_handler::draw(dew_draw_group_t &group)
{
  if (!is_initialized)
    initialize();

  glUseProgram(program);
  glBindVertexArray(vao);
  for (int i = 0; i < group.buffers_size; i++)
  {
    auto &buffer = group.buffers[i];
    auto buffer_mapping = dew_node_bbox_buffer_mapping_t(buffer.buffer_mapping);
    switch (buffer_mapping)
    {
    case dew_node_bbox_bm_color: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(attrib_color, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_TRUE, 0, 0);
      break;
    }
    case dew_node_bbox_bm_position: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(attrib_position, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_FALSE, 0, 0);
      break;
    }
    case dew_node_bbox_bm_camera: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glUniformMatrix4fv(uniform_pv, 1, GL_FALSE, (const GLfloat *)gl_buffer->data);
      break;
    }
    }
  }

  glDisable(GL_DEPTH_TEST);
  glLineWidth(1.0f);
  glDrawArrays(GL_LINES, 0, group.draw_size);
  glEnable(GL_DEPTH_TEST);
  glBindVertexArray(0);
}

gl_origin_anchor_handler::gl_origin_anchor_handler()
  : is_initialized(false)
{
}

gl_origin_anchor_handler::~gl_origin_anchor_handler()
{
  if (program)
    glDeleteProgram(program);
  if (vao)
    glDeleteVertexArrays(1, &vao);
}

void gl_origin_anchor_handler::initialize()
{
  is_initialized = true;
  auto shaderfs = cmrc::shaders::get_filesystem();
  auto vertex_shader = shaderfs.open("shaders/origin_anchor.vert");
  auto fragment_shader = shaderfs.open("shaders/origin_anchor.frag");

  program = create_program(vertex_shader.begin(), vertex_shader.end() - vertex_shader.begin(), fragment_shader.begin(), fragment_shader.end() - fragment_shader.begin());
  glUseProgram(program);
  attrib_position = glGetAttribLocation(program, "position");
  attrib_color = glGetAttribLocation(program, "color");
  uniform_pv = glGetUniformLocation(program, "pv");

  glGenVertexArrays(1, &vao);
  glBindVertexArray(vao);

  GLuint tmp_buffer;
  glGenBuffers(1, &tmp_buffer);
  glBindBuffer(GL_ARRAY_BUFFER, tmp_buffer);
  glEnableVertexAttribArray(attrib_position);
  glEnableVertexAttribArray(attrib_color);
  glBindVertexArray(0);
  glDeleteBuffers(1, &tmp_buffer);
  glBindVertexArray(0);
}

void gl_origin_anchor_handler::draw(dew_draw_group_t &group)
{
  if (!is_initialized)
    initialize();

  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

  glUseProgram(program);
  glBindVertexArray(vao);
  int index_buffer_type = GL_UNSIGNED_INT;
  for (int i = 0; i < group.buffers_size; i++)
  {
    auto &buffer = group.buffers[i];
    auto buffer_mapping = dew_origin_anchor_buffer_mapping_t(buffer.buffer_mapping);
    switch (buffer_mapping)
    {
    case dew_origin_anchor_bm_color: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(attrib_color, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_TRUE, 0, 0);
      break;
    }
    case dew_origin_anchor_bm_position: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ARRAY_BUFFER, gl_buffer->id);
      glVertexAttribPointer(attrib_position, gl_buffer->components, type_to_glformat(gl_buffer->type), GL_FALSE, 0, 0);
      break;
    }
    case dew_origin_anchor_bm_camera: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glUniformMatrix4fv(uniform_pv, 1, GL_FALSE, (const GLfloat *)gl_buffer->data);
      break;
    }
    case dew_origin_anchor_bm_index: {
      gl_buffer_t *gl_buffer = static_cast<gl_buffer_t *>(buffer.user_ptr);
      glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, gl_buffer->id);
      index_buffer_type = type_to_glformat(gl_buffer->type);
      break;
    }
    }
  }

  glDrawElements(GL_TRIANGLES, group.draw_size, index_buffer_type, 0);
  glBindVertexArray(0);

  glDisable(GL_BLEND);
}

gl_renderer::gl_renderer(dew_renderer_t *renderer_handle, dew_camera_t *camera_handle)
  : renderer(renderer_handle)
  , camera(camera_handle)
{
  dew_renderer_callbacks_t callbacks = {};
  callbacks.dirty = &static_dirty_callback;
  callbacks.create_buffer = &static_create_buffer;
  callbacks.initialize_buffer = &static_initialize_buffer;
  callbacks.modify_buffer = &static_modify_buffer;
  callbacks.destroy_buffer = &static_destroy_buffer;
  callbacks.create_texture = &static_create_texture;
  callbacks.initialize_texture = &static_initialize_texture;
  callbacks.modify_texture = &static_modify_texture;
  callbacks.destroy_texture = &static_destroy_texture;
  dew_renderer_set_callback(renderer, callbacks, this);
}

static void create_index_buffer(gl_buffer_t *buffer, std::vector<gl_buffer_t *> &index_buffers)
{
  index_buffers.emplace_back(buffer);
  glGenBuffers(1, &buffer->id);
}

void create_vertex_buffer(gl_buffer_t *buffer, std::vector<gl_buffer_t *> &vertex_buffers)
{
  vertex_buffers.emplace_back(buffer);
  glGenBuffers(1, &buffer->id);
}

void create_uniform_buffer(gl_buffer_t *buffer, std::vector<gl_buffer_t *> &uniform_buffers)
{
  uniform_buffers.emplace_back(buffer);
}

static void initialize_index_buffer(gl_buffer_t *buffer, int data_size, void *data)
{
  assert(data_size > 0);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, buffer->id);
  glBufferData(GL_ELEMENT_ARRAY_BUFFER, data_size, data, GL_STATIC_DRAW);
  dew_buffer_release_data(buffer->buffer);
}

static void initialize_vertex_buffer(gl_buffer_t *buffer, int data_size, void *data)
{
  assert(data_size > 0);
  glBindBuffer(GL_ARRAY_BUFFER, buffer->id);
  glBufferData(GL_ARRAY_BUFFER, data_size, data, GL_STATIC_DRAW);
  dew_buffer_release_data(buffer->buffer);
}

static void initialize_uniform_buffer(gl_buffer_t *buffer, int data_size, void *data)
{
  buffer->data = data;
  buffer->data_size = data_size;
  buffer->data_needs_upload = true;
}
void update_index_buffer(gl_buffer_t *buffer, int offset, int data_size, void *data)
{
  if (data_size)
  {
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, buffer->id);
    glBufferSubData(GL_ELEMENT_ARRAY_BUFFER, offset, data_size, data);
    dew_buffer_release_data(buffer->buffer);
  }
}

void update_vertex_buffer(gl_buffer_t *buffer, int offset, int data_size, void *data)
{
  if (data_size)
  {
    glBindBuffer(GL_ARRAY_BUFFER, buffer->id);
    glBufferSubData(GL_ARRAY_BUFFER, offset, data_size, data);
    dew_buffer_release_data(buffer->buffer);
  }
}

void update_uniform_buffer(gl_buffer_t *buffer, int offset, int data_size, void *data)
{
  if (buffer->data_is_update)
  {
    fmt::print(stderr, "Detecting multiple buffer update within the same frame! Illigal state\n");
    return;
  }
  if (data_size)
  {
    if (buffer->data_needs_upload)
    {
      memcpy((uint8_t *)buffer->data + offset, data, data_size);
    }
    else
    {
      buffer->data = data;
      buffer->data_size = data_size;
    }
  }
}

void destroy_index_buffer(gl_buffer_t *buffer, std::vector<gl_buffer_t *> &index_buffers)
{
  auto it = std::find(index_buffers.begin(), index_buffers.end(), buffer);
  if (it == index_buffers.end())
  {
    fmt::print(stderr, "illegal state. Trying to delete ibo {} but its not registed in index list.\n", buffer->id);
    return;
  }

  index_buffers.erase(it);
  glDeleteBuffers(1, &buffer->id);
}

void destroy_vertex_buffer(gl_buffer_t *buffer, std::vector<gl_buffer_t *> &vertex_buffers)
{
  auto it = std::find(vertex_buffers.begin(), vertex_buffers.end(), buffer);
  if (it == vertex_buffers.end())
  {
    fmt::print(stderr, "illegal state. Trying to delete vbo {} but its not registed in vertex list.\n", buffer->id);
    return;
  }

  vertex_buffers.erase(it);
  glDeleteBuffers(1, &buffer->id);
}

void destroy_uniform_buffer(gl_buffer_t *buffer, std::vector<gl_buffer_t *> &uniform_buffers)
{
  auto it = std::find(uniform_buffers.begin(), uniform_buffers.end(), buffer);
  if (it == uniform_buffers.end())
  {
    fmt::print(stderr, "illegal state. Trying to delete vbo {} but its not registed in uniform list.\n", buffer->id);
    return;
  }
  uniform_buffers.erase(it);
}

void gl_renderer::draw(clear clear, int viewport_width, int viewport_height)
{
  glEnable(GL_DEPTH_TEST);

  glClearColor(0.5, 0.5, 0.0, 1.0);

  GLbitfield clear_mask = 0;
  if (int(clear) & int(clear::depth))
    clear_mask |= GL_DEPTH_BUFFER_BIT;
  if (int(clear) & int(clear::color))
    clear_mask |= GL_COLOR_BUFFER_BIT;
  if (clear_mask)
    glClear(clear_mask);

  glViewport(0, 0, viewport_width, viewport_height);

  double fov_rad = 0;
  dew_camera_perspective_properties(camera, &fov_rad, nullptr, nullptr, nullptr);
  float base_point_scale = float(point_world_size * (1.0 / tan(fov_rad / 2.0)) * viewport_height / 2.0);

  auto frame = dew_renderer_frame(renderer, camera);
  for (int i = 0; i < frame.to_render_size; i++)
  {
    auto &to_render = frame.to_render[i];
    if (points_only && to_render.draw_type != dew_flat_points && to_render.draw_type != dew_dyn_points_1 && to_render.draw_type != dew_dyn_points_3 && to_render.draw_type != dew_dyn_points_crossfade)
      continue;
    switch (to_render.draw_type)
    {
    case dew_aabb_triangle_mesh:
      aabb_handler.draw(to_render);
      break;
    case dew_skybox_triangle:
      skybox_handler.draw(to_render);
      break;
    case dew_flat_points:
      points_handler.draw(to_render);
      break;
    case dew_dyn_points_1:
    case dew_dyn_points_3: {
      auto color = to_render.draw_type == dew_dyn_points_1 ? gl_dyn_points_handler::color_1 : gl_dyn_points_handler::color_3;
      dynpoints_handler.draw(to_render, color, base_point_scale, gap_fill);
      break;
    }
    case dew_dyn_points_crossfade: {
      dynpoints_handler.draw_crossfade(to_render, base_point_scale, gap_fill);
      break;
    }
    case dew_axis_gizmo_lines:
      axis_gizmo_handler.inset_left = inset_left;
      axis_gizmo_handler.draw(to_render, viewport_width, viewport_height);
      break;
    case dew_origin_anchor_mesh:
      origin_anchor_handler.draw(to_render);
      break;
    case dew_environment_bg:
      environment_handler.draw(to_render);
      break;
    case dew_node_bbox_lines:
      node_bbox_handler.draw(to_render);
      break;
    default:
      fmt::print(stderr, "Missing gl handler!.");
      abort();
    }
  }
}

void gl_renderer::draw_plane(const double (&center)[3], const double (&up)[3], double radius)
{
  glm::dmat4 view, projection;
  dew_camera_get_view_matrix(camera, glm::value_ptr(view));
  dew_camera_get_perspective_matrix(camera, glm::value_ptr(projection));
  const glm::dvec3 normal = glm::normalize(glm::make_vec3(up));
  // The grid's lines follow the dataset's axes where the plane is level.
  const glm::dvec3 reference = std::abs(normal.x) > 0.9 ? glm::dvec3(0, 1, 0) : glm::dvec3(1, 0, 0);
  const glm::dvec3 x = glm::normalize(reference - normal * glm::dot(reference, normal));
  const glm::dvec3 y = glm::cross(normal, x);
  const glm::dmat4 placed(glm::dvec4(x * radius, 0), glm::dvec4(y * radius, 0), glm::dvec4(normal * radius, 0), glm::dvec4(glm::make_vec3(center), 1));
  const glm::mat4 to_clip(projection * view * placed);
  float columns[16];
  memcpy(columns, glm::value_ptr(to_clip), sizeof(columns));
  plane_handler.draw(columns);
}

std::vector<double> gl_renderer::point_depths(int x, int y, int width, int height, int viewport_width, int viewport_height, float point_size)
{
  const float shown_size = std::exchange(point_world_size, point_size);
  const float shown_fill = std::exchange(gap_fill, 0.0f);
  points_only = true;
  depth_reader.begin(viewport_width, viewport_height);
  draw(clear::depth, viewport_width, viewport_height);
  const std::vector<float> stored = depth_reader.end(x, y, width, height);
  points_only = false;
  point_world_size = shown_size;
  gap_fill = shown_fill;

  double projection[16];
  dew_camera_get_perspective_matrix(camera, projection);
  std::vector<double> depths(stored.size());
  std::transform(stored.begin(), stored.end(), depths.begin(), [&projection](float depth) {
    return depth < 1.0f ? projection[14] / (2.0 * double(depth) - 1.0 + projection[10]) : std::numeric_limits<double>::infinity();
  });
  return depths;
}

void gl_renderer::static_dirty_callback(struct dew_renderer_t *renderer, void *renderer_user_ptr)
{
  (void)renderer;
  static_cast<gl_renderer *>(renderer_user_ptr)->dirty_callback();
}
void gl_renderer::static_create_buffer(struct dew_renderer_t *renderer, void *renderer_user_ptr, enum dew_buffer_type_t buffer_type, void **buffer_user_ptr)
{
  (void)renderer;
  static_cast<gl_renderer *>(renderer_user_ptr)->create_buffer(buffer_type, buffer_user_ptr);
}
void gl_renderer::static_initialize_buffer(struct dew_renderer_t *renderer, void *renderer_user_ptr, struct dew_buffer_t *buffer, void *buffer_user_ptr, enum dew_type_t type,
                                           enum dew_components_t components, int buffer_size, void *data)
{
  (void)renderer;
  static_cast<gl_renderer *>(renderer_user_ptr)->initialize_buffer(buffer, buffer_user_ptr, type, components, buffer_size, data);
}
void gl_renderer::static_modify_buffer(struct dew_renderer_t *renderer, void *renderer_user_ptr, struct dew_buffer_t *buffer, void *buffer_user_ptr, int offset, int buffer_size, void *data)
{
  (void)renderer;
  static_cast<gl_renderer *>(renderer_user_ptr)->modify_buffer(buffer, buffer_user_ptr, offset, buffer_size, data);
}
void gl_renderer::static_destroy_buffer(struct dew_renderer_t *renderer, void *renderer_user_ptr, void *buffer_user_ptr)
{
  (void)renderer;
  static_cast<gl_renderer *>(renderer_user_ptr)->destroy_buffer(buffer_user_ptr);
}
void gl_renderer::static_create_texture(struct dew_renderer_t *renderer, void *renderer_user_ptr, enum dew_texture_type_t buffer_texture_type, void **buffer_user_ptr)
{
  (void)renderer;
  static_cast<gl_renderer *>(renderer_user_ptr)->create_texture(buffer_texture_type, buffer_user_ptr);
}
void gl_renderer::static_initialize_texture(struct dew_renderer_t *renderer, void *renderer_user_ptr, struct dew_buffer_t *buffer, void *texture_user_ptr,
                                            enum dew_texture_type_t buffer_texture_type, enum dew_type_t type, enum dew_components_t components, int size[3], void *data)
{
  (void)renderer;
  static_cast<gl_renderer *>(renderer_user_ptr)->initialize_texture(buffer, texture_user_ptr, buffer_texture_type, type, components, size, data);
}
void gl_renderer::static_modify_texture(struct dew_renderer_t *renderer, void *renderer_user_ptr, struct dew_buffer_t *buffer, void *texture_user_ptr,
                                        enum dew_texture_type_t buffer_texture_type, int offset[3], int size[3], void *data)
{
  (void)renderer;
  static_cast<gl_renderer *>(renderer_user_ptr)->modify_texture(buffer, texture_user_ptr, buffer_texture_type, offset, size, data);
}
void gl_renderer::static_destroy_texture(struct dew_renderer_t *renderer, void *renderer_user_ptr, void *texture_user_ptr)
{
  (void)renderer;
  static_cast<gl_renderer *>(renderer_user_ptr)->destroy_texture(texture_user_ptr);
}

void gl_renderer::dirty_callback()
{
}

void gl_renderer::create_buffer(enum dew_buffer_type_t buffer_type, void **buffer_user_ptr)
{
  gl_buffer_t *buffer = new gl_buffer_t;
  buffer->buffer_type = buffer_type;
  *buffer_user_ptr = buffer;
  switch (buffer_type)
  {
  case dew_buffer_type_index:
    create_index_buffer(buffer, index_buffers);
    break;
  case dew_buffer_type_vertex:
    create_vertex_buffer(buffer, vertex_buffers);
    break;
  case dew_buffer_type_uniform:
    create_uniform_buffer(buffer, uniform_buffers);
    break;
  default:
    fmt::print(stderr, "unexpected create_buffer\n");
  }
}

void gl_renderer::initialize_buffer(struct dew_buffer_t *buffer, void *buffer_user_ptr, enum dew_type_t type, enum dew_components_t components, int data_size, void *data)
{
  auto gl_buffer = static_cast<gl_buffer_t *>(buffer_user_ptr);
  gl_buffer->buffer = buffer;
  gl_buffer->type = type;
  gl_buffer->components = components;
  switch (gl_buffer->buffer_type)
  {
  case dew_buffer_type_index:
    initialize_index_buffer(gl_buffer, data_size, data);
    break;
  case dew_buffer_type_vertex:
    initialize_vertex_buffer(gl_buffer, data_size, data);
    break;
  case dew_buffer_type_uniform:
    initialize_uniform_buffer(gl_buffer, data_size, data);
    break;
  default:
    fmt::print(stderr, "Unexpected dew_buffer_type_t in initialize buffer\n.");
  }
}

void gl_renderer::modify_buffer(struct dew_buffer_t *buffer, void *buffer_user_ptr, int offset, int data_size, void *data)
{
  (void)buffer;
  auto *gl_buffer = static_cast<gl_buffer_t *>(buffer_user_ptr);

  switch (gl_buffer->buffer_type)
  {
  case dew_buffer_type_index:
    update_index_buffer(gl_buffer, offset, data_size, data);
    break;
  case dew_buffer_type_vertex:
    update_vertex_buffer(gl_buffer, offset, data_size, data);
    break;
  case dew_buffer_type_uniform:
    update_uniform_buffer(gl_buffer, offset, data_size, data);
    break;
  default:
    fmt::print(stderr, "Modify buffer callback, unsupported buffer_type\n");
  }
}

void gl_renderer::destroy_buffer(void *buffer_user_ptr)
{
  auto *gl_buffer = static_cast<gl_buffer_t *>(buffer_user_ptr);
  switch (gl_buffer->buffer_type)
  {
  case dew_buffer_type_index:
    destroy_index_buffer(gl_buffer, index_buffers);
    break;
  case dew_buffer_type_vertex:
    destroy_vertex_buffer(gl_buffer, vertex_buffers);
    break;
  case dew_buffer_type_uniform:
    destroy_uniform_buffer(gl_buffer, uniform_buffers);
    break;
  default:
    fmt::print(stderr, "Modify buffer callback, unsupported buffer_type\n");
  }
  delete gl_buffer;
}
void gl_renderer::create_texture(enum dew_texture_type_t buffer_texture_type, void **buffer_user_ptr)
{
  auto gl_texture = new gl_texture_t();
  gl_texture->texture_type = buffer_texture_type;
  glGenTextures(1, &gl_texture->id);
  *buffer_user_ptr = gl_texture;
}

void gl_renderer::initialize_texture(struct dew_buffer_t *buffer, void *texture_user_ptr, enum dew_texture_type_t buffer_texture_type, enum dew_type_t type,
                                     enum dew_components_t components, int size[3], void *data)
{
  auto gl_texture = static_cast<gl_texture_t *>(texture_user_ptr);
  gl_texture->buffer = buffer;
  gl_texture->type = type;
  gl_texture->components = components;
  memcpy(&gl_texture->size, size, sizeof(gl_texture->size));
  GLenum tex_format = component_to_tex_format(components);
  GLenum data_format = type_to_glformat(type);
  GLenum bind_target;
  GLenum image_target;
  if (gl_texture->texture_type == dew_texture_type_2d)
  {
    if (buffer_texture_type != dew_texture_type_2d)
    {
      fmt::print(stderr, "Illigal state, initializing a 2d texture with non 2d texture data\n.");
      return;
    }
    bind_target = GL_TEXTURE_2D;
    image_target = GL_TEXTURE_2D;
  }
  else if (buffer_texture_type == dew_texture_type_cubemap)
  {
    fmt::print(stderr, "Illigal state, initializing a cubemap with cubemap: must specify buffer_texture_type_t that "
                       "specifies direction.\n");
    return;
  }
  else
  {
    bind_target = GL_TEXTURE_CUBE_MAP;
    int diff = int(buffer_texture_type) - int(dew_texture_type_cubemap_positive_x);
    image_target = GL_TEXTURE_CUBE_MAP_POSITIVE_X + diff;
  }

  glBindTexture(bind_target, gl_texture->id);
  (void)data;
  (void)data_format;
  (void)tex_format;
  glTexImage2D(image_target, 0, GL_RGB, size[0], size[1], 0, tex_format, data_format, data);
  dew_buffer_release_data(buffer);
}

void gl_renderer::modify_texture(struct dew_buffer_t *buffer, void *texture_user_ptr, enum dew_texture_type_t buffer_texture_type, int offset[3], int size[3], void *data)
{
  auto gl_texture = static_cast<gl_texture_t *>(texture_user_ptr);
  GLenum tex_format = component_to_tex_format(gl_texture->components);
  GLenum data_format = type_to_glformat(gl_texture->type);
  GLenum bind_target;
  GLenum image_target;

  if (gl_texture->texture_type == dew_texture_type_2d)
  {
    if (buffer_texture_type != dew_texture_type_2d)
    {
      fmt::print(stderr, "Illigal state, modifying a 2d texture with non 2d texture data.\n");
      return;
    }
    bind_target = GL_TEXTURE_2D;
    image_target = GL_TEXTURE_2D;
  }
  else if (buffer_texture_type == dew_texture_type_cubemap)
  {
    fmt::print(stderr, "Illigal state, initializing a cubemap with cubemap: must specify buffer_texture_type_t that "
                       "specifies direction.\n");
    return;
  }
  else
  {
    bind_target = GL_TEXTURE_CUBE_MAP;
    int diff = int(buffer_texture_type) - int(dew_texture_type_cubemap_positive_x);
    image_target = GL_TEXTURE_CUBE_MAP_POSITIVE_X + diff;
  }

  glBindTexture(bind_target, gl_texture->id);
  glTexSubImage2D(image_target, 0, offset[0], offset[1], size[0], size[1], tex_format, data_format, data);
  dew_buffer_release_data(buffer);
}

void gl_renderer::destroy_texture(void *texture_user_ptr)
{
  gl_texture_t *texture = static_cast<gl_texture_t *>(texture_user_ptr);
  auto it = std::find(texture_buffers.begin(), texture_buffers.end(), texture);
  if (it == texture_buffers.end())
  {
    fmt::print(stderr, "illegal state. Trying to delete texture {} but its not registed in texture list.\n", texture->id);
    return;
  }

  texture_buffers.erase(it);
  glDeleteTextures(1, &texture->id);
  delete texture;
}
