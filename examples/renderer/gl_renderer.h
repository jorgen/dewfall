#ifndef FRUSTUM_GL_RENDERER_H
#define FRUSTUM_GL_RENDERER_H

#include <dew/render/camera.h>
#include <dew/render/renderer.h>

#ifdef __EMSCRIPTEN__
// Emscripten links the WebGL2 (GLES3) entry points directly; glad's runtime loader is meaningless here.
#include <GLES3/gl3.h>
#else
#include "include/glad/glad.h"
#endif

#include <vector>

struct gl_buffer_t
{
  GLuint id = 0;
  dew_buffer_t *buffer;
  dew_buffer_type_t buffer_type;
  dew_type_t type;
  dew_components_t components;
  void *data = nullptr;
  int data_size = 0;
  bool data_needs_upload = false;
  bool data_is_update = false;
};

struct gl_texture_t
{
  GLuint id = 0;
  dew_buffer_t *buffer;
  dew_texture_type_t texture_type;
  dew_type_t type;
  dew_components_t components;
  int size[3];
};

class gl_frame_handler
{
public:
  virtual ~gl_frame_handler();

  virtual void initialize() = 0;
};

class gl_aabb_handler : public gl_frame_handler
{
public:
  gl_aabb_handler();
  ~gl_aabb_handler();
  void initialize() override;
  void draw(dew_draw_group_t &group);

  GLuint vao;
  GLuint program;
  GLint attrib_position;
  GLint attrib_color;
  GLint uniform_pv;
  bool is_initialized;
};

class gl_flat_points_handler : public gl_frame_handler
{
public:
  gl_flat_points_handler();
  ~gl_flat_points_handler();
  void initialize() override;
  void draw(dew_draw_group_t &group);

  GLuint vao;
  GLuint program;
  GLint attrib_position;
  GLint attrib_color;
  GLint uniform_camera;
  bool is_initialized;
};

class gl_dyn_points_handler : public gl_frame_handler
{
public:
  enum color_components_t
  {
    color_1 = 0,
    color_3 = 1
  };
  struct gap_uniforms_t
  {
    GLint gap_fill = -1;
    GLint point_gap = -1;
    GLint lod_density_px = -1;
    GLint octant_center = -1;
    GLint octant_open = -1;
  };

  gl_dyn_points_handler();
  ~gl_dyn_points_handler();
  void initialize() override;
  void draw(dew_draw_group_t &group, color_components_t color_components, float point_scale, float gap_fill);
  void draw_crossfade(dew_draw_group_t &group, float point_scale, float gap_fill);

  bool is_initialized;

  struct
  {
    GLuint vao = 0;
    GLuint program = 0;
    GLint vertex_position = 0;
    GLint rgb_position = 0;
    GLint rep_level_position = 0;
    GLint uniform_camera = 0;
    GLint uniform_point_scale = 0;
    GLint uniform_lod_px_scale = 0;
    GLint uniform_lod_density_scale = 0;
    gap_uniforms_t gap;
  } gl_handles[2];

  struct
  {
    GLuint vao = 0;
    GLuint program = 0;
    GLint vertex_position = 0;
    GLint rgb_position = 0;
    GLint old_rgb_position = 0;
    GLint rep_level_position = 0;
    GLint uniform_camera = 0;
    GLint uniform_point_scale = 0;
    GLint uniform_params = 0;
    GLint uniform_lod_px_scale = 0;
    GLint uniform_lod_density_scale = 0;
    gap_uniforms_t gap;
  } crossfade_handle;
};

class gl_skybox_handler : public gl_frame_handler
{
public:
  gl_skybox_handler();
  ~gl_skybox_handler();
  void initialize() override;
  void draw(dew_draw_group_t &group);

  GLuint vao;
  GLuint program;
  GLint attrib_vertex;
  GLint uniform_inverse_vp;
  GLint uniform_skybox;
  GLint uniform_camera_pos;
  bool is_initialized;
};

class gl_axis_gizmo_handler : public gl_frame_handler
{
public:
  gl_axis_gizmo_handler();
  ~gl_axis_gizmo_handler();
  void initialize() override;
  void draw(dew_draw_group_t &group, int viewport_width, int viewport_height);

  // Pixels at the viewport's left edge that something else covers: the gizmo is drawn clear of them.
  int inset_left = 0;

  GLuint vao;
  GLuint program;
  GLint attrib_position;
  GLint attrib_color;
  GLint uniform_pv;
  bool is_initialized;
};

class gl_environment_handler : public gl_frame_handler
{
public:
  gl_environment_handler();
  ~gl_environment_handler();
  void initialize() override;
  void draw(dew_draw_group_t &group);

  GLuint vao;
  GLuint program;
  GLint attrib_vertex;
  GLint uniform_inverse_vp;
  GLint uniform_camera_pos;
  GLint uniform_params;
  bool is_initialized;
};

class gl_node_bbox_handler : public gl_frame_handler
{
public:
  gl_node_bbox_handler();
  ~gl_node_bbox_handler();
  void initialize() override;
  void draw(dew_draw_group_t &group);

  GLuint vao = 0;
  GLuint program = 0;
  GLint attrib_position = 0;
  GLint attrib_color = 0;
  GLint uniform_pv = 0;
  bool is_initialized = false;
};

class gl_origin_anchor_handler : public gl_frame_handler
{
public:
  gl_origin_anchor_handler();
  ~gl_origin_anchor_handler();
  void initialize() override;
  void draw(dew_draw_group_t &group);

  GLuint vao;
  GLuint program;
  GLint attrib_position;
  GLint attrib_color;
  GLint uniform_pv;
  bool is_initialized;
};

// A see-through disc with a grid on it, and its normal: the plane that the arcball orbits in. The application's own, and so not one
// of the renderer's draw groups.
class gl_plane_handler : public gl_frame_handler
{
public:
  ~gl_plane_handler() override;
  void initialize() override;
  // `to_clip` takes the disc, of radius 1 in the xy plane, to clip space. What is behind something is drawn faintly.
  void draw(const float (&to_clip)[16]);

  GLuint vao = 0;
  GLuint program = 0;
  GLint uniform_to_clip = 0;
  GLint uniform_shape = 0;
  GLint uniform_strength = 0;
  bool is_initialized = false;
};

class gl_depth_reader : public gl_frame_handler
{
public:
  ~gl_depth_reader() override;
  void initialize() override;
  void begin(int viewport_width, int viewport_height);
  std::vector<float> end(int x, int y, int width, int height);

  GLuint vao = 0;
  GLuint program = 0;
  GLint uniform_depths = 0;
  GLint uniform_corner = 0;
  GLuint framebuffers[2] = {};
  GLuint textures[2] = {};
  GLint shown_framebuffer = 0;
  bool is_initialized = false;
};

enum class clear
{
  none = 0,
  color = 1 << 0,
  depth = 1 << 1
};

class gl_renderer
{

public:
  gl_renderer(dew_renderer_t *renderer, dew_camera_t *camera);

  void draw(clear clear, int viewport_width, int viewport_height);
  // A plane through `center` that `up` is the normal of, as far as `radius`, over what draw() drew.
  void draw_plane(const double (&center)[3], const double (&up)[3], double radius);
  // The depths in front of each pixel of a part of the picture, bottom row first, with only the points drawn and each
  // `point_size` large; infinite where there are none. What was drawn before stays as it is.
  std::vector<double> point_depths(int x, int y, int width, int height, int viewport_width, int viewport_height, float point_size);

  float point_world_size = 0.05f;
  // Dots cover the gaps between the points shown, and are this many gaps wide. 0: every point is point_world_size.
  float gap_fill = 1.5f;
  // Pixels at the viewport's left edge that the application draws its own controls over. The scene
  // still fills them; what is pinned to that edge, the axis gizmo, moves clear of them.
  int inset_left = 0;

private:
  static void static_dirty_callback(struct dew_renderer_t *renderer, void *renderer_user_ptr);
  static void static_create_buffer(struct dew_renderer_t *renderer, void *renderer_user_ptr, enum dew_buffer_type_t buffer_type, void **buffer_user_ptr);
  static void static_initialize_buffer(struct dew_renderer_t *renderer, void *renderer_user_ptr, struct dew_buffer_t *buffer, void *buffer_user_ptr, enum dew_type_t type,
                                       enum dew_components_t components, int buffer_size, void *data);
  static void static_modify_buffer(struct dew_renderer_t *renderer, void *renderer_user_ptr, struct dew_buffer_t *buffer, void *buffer_user_ptr, int offset, int buffer_size, void *data);
  static void static_destroy_buffer(struct dew_renderer_t *renderer, void *renderer_user_ptr, void *buffer_user_ptr);
  static void static_create_texture(struct dew_renderer_t *renderer, void *renderer_user_ptr, enum dew_texture_type_t buffer_texture_type, void **buffer_user_ptr);
  static void static_initialize_texture(struct dew_renderer_t *renderer, void *renderer_user_ptr, struct dew_buffer_t *buffer, void *texture_user_ptr,
                                        enum dew_texture_type_t buffer_texture_type, enum dew_type_t type, enum dew_components_t components, int size[3], void *data);
  static void static_modify_texture(struct dew_renderer_t *renderer, void *renderer_user_ptr, struct dew_buffer_t *buffer, void *texture_user_ptr,
                                    enum dew_texture_type_t buffer_texture_type, int offset[3], int size[3], void *data);
  static void static_destroy_texture(struct dew_renderer_t *renderer, void *renderer_user_ptr, void *texture_user_ptr);
  void dirty_callback();
  void create_buffer(enum dew_buffer_type_t buffer_type, void **buffer_user_ptr);
  void initialize_buffer(struct dew_buffer_t *buffer, void *buffer_user_ptr, enum dew_type_t type, enum dew_components_t components, int buffer_size, void *data);
  void modify_buffer(struct dew_buffer_t *buffer, void *buffer_user_ptr, int offset, int buffer_size, void *data);
  void destroy_buffer(void *buffer_user_ptr);
  void create_texture(enum dew_texture_type_t buffer_texture_type, void **buffer_user_ptr);
  void initialize_texture(struct dew_buffer_t *buffer, void *texture_user_ptr, enum dew_texture_type_t buffer_texture_type, enum dew_type_t type, enum dew_components_t components,
                          int size[3], void *data);
  void modify_texture(struct dew_buffer_t *buffer, void *texture_user_ptr, enum dew_texture_type_t buffer_texture_type, int offset[3], int size[3], void *data);
  void destroy_texture(void *texture_user_ptr);

  // Leave out all that is not points.
  bool points_only = false;
  dew_renderer_t *renderer;
  dew_camera_t *camera;
  std::vector<gl_frame_handler *> frame_handlers;
  std::vector<gl_buffer_t *> index_buffers;
  std::vector<gl_buffer_t *> vertex_buffers;
  std::vector<gl_buffer_t *> uniform_buffers;
  std::vector<gl_texture_t *> texture_buffers;
  gl_aabb_handler aabb_handler;
  gl_skybox_handler skybox_handler;
  gl_flat_points_handler points_handler;
  gl_dyn_points_handler dynpoints_handler;
  gl_axis_gizmo_handler axis_gizmo_handler;
  gl_node_bbox_handler node_bbox_handler;
  gl_origin_anchor_handler origin_anchor_handler;
  gl_environment_handler environment_handler;
  gl_plane_handler plane_handler;
  gl_depth_reader depth_reader;
};

#endif // FRUSTUM_GL_RENDERER_H
