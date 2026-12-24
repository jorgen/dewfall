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
#pragma once

#include "attributes_configs.hpp"
#include "dataset_types.hpp"

#include <dew/converter/converter.h>

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace dew::converter
{
using namespace dew::core;

// A finished .dew file as input: the points of its leaves, which are all of its points once each.
//
// The converter reads an input front to back on one thread, which for a dataset of a billion points is
// not good enough. So a dataset goes in as many inputs, its parts: subtrees of a few million points, each
// with a name of its own that says which dataset, in which state, and which part of it. What a part's
// callbacks get is only that name.

struct dataset_part_t
{
  // Points that lie together in one storage unit.
  struct run_t
  {
    std::vector<storage_location_t> locations; // of the unit's attributes, the position first
    attributes_id_t attributes_id;
    uint32_t offset;
    uint32_t count;
  };
  std::vector<run_t> runs; // in morton order. All have the same attributes.
  uint64_t point_count = 0;
  double min[3] = {}; // no point lies below it
};

struct input_dataset_t
{
  std::string filename;
  // Changes with every commit to the file.
  uint64_t fingerprint = 0;
  // Everything the points are from: the inputs of the conversions it was made by, the datasets among them
  // and the inputs of those.
  std::vector<std::string> sources;
  tree_config_t config;
  attributes_configs_t attributes;
  std::vector<dataset_part_t> parts;
  uint64_t point_count = 0;
  uint64_t file_size = 0;

  [[nodiscard]] std::string part_name(size_t index) const;
};

struct dataset_part_name_t
{
  std::string_view filename;
  uint64_t fingerprint;
  uint32_t index;
};
// Whether an input's name is that of a part of a dataset.
bool parse_dataset_part_name(std::string_view name, dataset_part_name_t &out);

// Whether the file should be read as a dataset: it starts as one, or it is named .dew (so that one which
// is damaged, or was never finished, is reported as a dataset).
bool is_dataset_file(const std::string &filename);

// Whether both names lead to one file, however they are spelled.
bool is_same_file(const std::string &a, const std::string &b);

// What a dataset is made from, without looking at its trees. The file is only read.
struct dataset_origin_t
{
  bool finished = false;
  uint64_t fingerprint = 0;
  std::vector<std::string> sources;
};
[[nodiscard]] dew_error_t read_dataset_origin(const std::string &filename, dataset_origin_t &out);

// Reads all but the points. The dataset is shared with whoever has it open already, which the callbacks
// below rely on: keep it for as long as its parts are read. Null with an error if the dataset is
// unfinished or cannot be read.
std::shared_ptr<input_dataset_t> open_input_dataset(const std::string &filename, dew_error_t &error);

// Reads one part of a dataset, by the part's name.
dew_converter_file_convert_callbacks_t dataset_part_callbacks();

} // namespace dew::converter
