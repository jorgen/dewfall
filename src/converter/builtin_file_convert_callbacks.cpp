/************************************************************************
** dewfall - point cloud management software.
** Copyright (C) 2026  Jørgen Lind
**
** This program is free software: you can redistribute it and/or modify
** it under the terms of the GNU Affero General Public License as published by
** the Free Software Foundation, either version 3 of the License, or
** (at your option) any later version.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
** GNU Affero General Public License for more details.
**
** You should have received a copy of the GNU Affero General Public License
** along with this program.  If not, see <https://www.gnu.org/licenses/>.
************************************************************************/
#include <dew/converter/builtin_file_convert_callbacks.h>
#include <dew/converter/laszip_file_convert_callbacks.h>

#include "input_dataset.hpp"
#include "ply_file_convert_callbacks.hpp"

#include <memory>
#include <string>

namespace
{

// The converter hands back only the per-file pointer, so it has to say which reader the file is with.
struct builtin_handle_t
{
  dew_converter_file_convert_callbacks_t callbacks;
  void *user_ptr = nullptr;
};

dew_converter_file_convert_callbacks_t callbacks_for(const char *filename, size_t filename_size)
{
  // A dataset comes as its parts. One that comes whole was not opened by the converter, and is refused.
  const std::string name(filename, filename_size);
  if (dew::converter::dataset_part_name_t part; dew::converter::parse_dataset_part_name(name, part) || dew::converter::is_dataset_file(name))
    return dew::converter::dataset_part_callbacks();
  return dew::converter::is_ply_file(filename, filename_size) ? dew::converter::ply_callbacks() : dew_laszip_callbacks();
}

dew_converter_file_pre_init_info_t builtin_pre_init(const char *filename, size_t filename_size, dew_error_t **error)
{
  return callbacks_for(filename, filename_size).pre_init(filename, filename_size, error);
}

void builtin_init(const char *filename, size_t filename_size, dew_converter_header_t *header, dew_attributes_t *attributes, void **user_ptr, dew_error_t **error)
{
  auto handle = std::make_unique<builtin_handle_t>();
  handle->callbacks = callbacks_for(filename, filename_size);
  handle->callbacks.init(filename, filename_size, header, attributes, &handle->user_ptr, error);
  *user_ptr = handle.release();
}

void builtin_convert_data(void *user_ptr, const dew_converter_header_t *header, const dew_attribute_t *attributes, uint32_t attributes_size, uint32_t max_points_to_convert, dew_blob_t *buffers,
                          uint32_t buffers_size, uint32_t *points_read, uint8_t *done, dew_error_t **error)
{
  auto *handle = static_cast<builtin_handle_t *>(user_ptr);
  handle->callbacks.convert_data(handle->user_ptr, header, attributes, attributes_size, max_points_to_convert, buffers, buffers_size, points_read, done, error);
}

void builtin_destroy_user_ptr(void *user_ptr)
{
  std::unique_ptr<builtin_handle_t> handle(static_cast<builtin_handle_t *>(user_ptr));
  if (handle->user_ptr)
    handle->callbacks.destroy_user_ptr(handle->user_ptr);
}

} // namespace

struct dew_converter_file_convert_callbacks_t dew_builtin_callbacks()
{
  dew_converter_file_convert_callbacks_t ret;
  ret.pre_init = &builtin_pre_init;
  ret.init = &builtin_init;
  ret.convert_data = &builtin_convert_data;
  ret.destroy_user_ptr = &builtin_destroy_user_ptr;
  return ret;
}
