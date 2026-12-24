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
#include "convert_common.hpp"
#include "tool_common.hpp"

#include "input_dataset.hpp"

#include <fmt/format.h>
#include <fmt/printf.h>

#include <algorithm>
#include <fstream>
#include <set>
#include <sstream>

namespace tool
{

static void converter_progress_callback_t(void *user_data, float progress)
{
  (void)progress;
  auto *data = static_cast<callback_data_t *>(user_data);
  dew_converter_perf_stats_t stats;
  dew_converter_get_live_perf_stats(data->converter, &stats);
  fmt::print(stderr, "\r[{:.1f}s] read: {} ops  sort: {} ops  write: {} ops  {:.1f} MB/s",
             stats.total_time_seconds,
             stats.source_read.operation_count,
             stats.sort.operation_count,
             stats.source_write.operation_count,
             stats.overall_mbps);
  // Destination mode only (returns false otherwise): the incremental-upload side of the pipeline.
  dew_converter_upload_state_t upload = {};
  if (dew_converter_get_upload_state(data->converter, &upload))
  {
    fmt::print(stderr, "  up: {:.1f} MB / {} bands{}", double(upload.bytes_uploaded) / (1024.0 * 1024.0), upload.bands_committed, upload.upload_parked ? " [PARKED]" : "");
    if (upload.cache_max_bytes)
      fmt::print(stderr, "  cache: {:.0f}/{:.0f} MB", double(upload.cache_resident_bytes) / (1024.0 * 1024.0), double(upload.cache_max_bytes) / (1024.0 * 1024.0));
  }
}

static void converter_warning_callback_t(void *user_data, const char *message)
{
  (void)user_data;
  fmt::print("Warning: {}\n", message);
}

static void converter_error_callback_t(void *user_data, const struct dew_error_t *error)
{
  auto *data = static_cast<callback_data_t *>(user_data);
  data->had_errors = true;
  auto error_str = get_error_string(error);
  fmt::print("Error: {}\n", error_str);
}

static void converter_done_callback_t(void *user_data)
{
  (void)user_data;
  fmt::print(stderr, "\n");
}

void install_callbacks(dew_converter_t *converter, callback_data_t &data)
{
  data.converter = converter;
  dew_converter_runtime_callbacks_t callbacks = {&converter_progress_callback_t, &converter_warning_callback_t, &converter_error_callback_t, &converter_done_callback_t};
  dew_converter_set_runtime_callbacks(converter, callbacks, &data);
}

bool add_input(const std::string &name, std::vector<std::string> &input)
{
  if (!name.starts_with('@'))
  {
    input.push_back(name);
    return true;
  }
  std::ifstream list(name.substr(1));
  if (!list)
  {
    fmt::print(stderr, "Error: cannot read the list of inputs '{}'\n", name.substr(1));
    return false;
  }
  for (std::string line; std::getline(list, line);)
  {
    if (line.ends_with('\r'))
      line.pop_back();
    if (!line.empty())
      input.push_back(line);
  }
  return true;
}

bool check_inputs(const std::vector<std::string> &input, const std::vector<std::string> &outputs, std::vector<std::string> present, bool allow_repeated)
{
  std::set<std::string> known(std::make_move_iterator(present.begin()), std::make_move_iterator(present.end()));
  for (const auto &name : input)
  {
    if (std::ranges::any_of(outputs, [&name](const std::string &output) { return dew::converter::is_same_file(name, output); }))
    {
      fmt::print(stderr, "Error: the input '{}' is the file to write to. To add to a dataset use 'dew add <dataset.dew> <inputs>', without the dataset among the inputs\n", name);
      return false;
    }
    const bool is_new = known.insert(name).second;
    if (!dew::converter::is_dataset_file(name))
      continue;
    dew::converter::dataset_origin_t origin;
    if (auto error = dew::converter::read_dataset_origin(name, origin); error.code != 0)
    {
      fmt::print(stderr, "Error: {}\n", error.msg);
      return false;
    }
    if (!origin.finished)
    {
      fmt::print(stderr, "Error: '{}' is from a conversion that was not finished, or by a version that did not say. Convert its inputs again\n", name);
      return false;
    }
    std::vector<std::string> repeated;
    std::ranges::copy_if(origin.sources, std::back_inserter(repeated), [&known](const std::string &source) { return known.contains(source); });
    // One with all of its inputs here is skipped, like any input that is.
    if (is_new && !allow_repeated && !repeated.empty() && repeated.size() < origin.sources.size())
    {
      fmt::print(stderr, "Error: {} of the {} inputs that '{}' is made from are there already, by name, and their points would be there twice:\n", repeated.size(), origin.sources.size(), name);
      for (size_t i = 0; i < std::min<size_t>(repeated.size(), 5); i++)
        fmt::print(stderr, "  {}\n", repeated[i]);
      if (repeated.size() > 5)
        fmt::print(stderr, "  ...\n");
      fmt::print(stderr, "Use --allow-repeated if they are other files of the same name, or if that is what you want\n");
      return false;
    }
    known.insert(std::make_move_iterator(origin.sources.begin()), std::make_move_iterator(origin.sources.end()));
  }
  return true;
}

std::vector<std::string> split_names(const std::string &list)
{
  std::vector<std::string> out;
  std::stringstream names(list);
  for (std::string name; std::getline(names, name, ',');)
  {
    if (!name.empty())
      out.push_back(name);
  }
  return out;
}

bool drop_attributes(dew_converter_t *converter, const std::vector<std::string> &names)
{
  for (const auto &name : names)
  {
    if (!dew_converter_drop_attribute(converter, name.data(), uint32_t(name.size())))
    {
      fmt::print(stderr, "Error: '{}' cannot be left out\n", name);
      return false;
    }
  }
  return true;
}

static std::string format_str(dew_type_t type, dew_components_t components)
{
  return fmt::format("{}x{}", type_name(type), static_cast<int>(components));
}

void print_compression_stats(const dew_converter_stats_t &stats)
{
  fmt::print("\nCompression Statistics:\n");
  fmt::print("  Input files:    {}\n", format_number(stats.input_file_count));
  if (stats.input_file_size_bytes > 0)
  {
    double size_gb = double(stats.input_file_size_bytes) / (1024.0 * 1024.0 * 1024.0);
    fmt::print("  Source size:    {:.2f} GB\n", size_gb);
  }
  fmt::print("  Total buffers:  {}\n", format_number(stats.total_buffer_count));
  fmt::print("  Method:         {}\n", method_name(stats.compression_method));
  fmt::print("\n");

  fmt::print("  {:<20s} {:<8s} {:>10s} {:>16s} {:>16s} {:>8s}\n", "Attribute", "Format", "Buffers", "Uncompressed", "Compressed", "Ratio");

  uint64_t total_buffers = 0, total_uncompressed = 0, total_compressed = 0;
  for (uint32_t i = 0; i < stats.attribute_count; i++)
  {
    auto &a = stats.attributes[i];
    double ratio = a.compressed_bytes > 0 ? static_cast<double>(a.uncompressed_bytes) / static_cast<double>(a.compressed_bytes) : 0.0;
    fmt::print("  {:<20s} {:<8s} {:>10s} {:>16s} {:>16s} {:>7.2f}x\n",
               a.name, format_str(a.type, a.components),
               format_number(a.buffer_count), format_number(a.uncompressed_bytes),
               format_number(a.compressed_bytes), ratio);
    total_buffers += a.buffer_count;
    total_uncompressed += a.uncompressed_bytes;
    total_compressed += a.compressed_bytes;
  }

  fmt::print("  {:-<87s}\n", "");
  double total_ratio = total_compressed > 0 ? static_cast<double>(total_uncompressed) / static_cast<double>(total_compressed) : 0.0;
  fmt::print("  {:<20s} {:<8s} {:>10s} {:>16s} {:>16s} {:>7.2f}x\n",
             "Total", "", format_number(total_buffers), format_number(total_uncompressed),
             format_number(total_compressed), total_ratio);
}

static void print_perf_stats(const dew_converter_perf_stats_t &ps)
{
  double overall = ps.total_time_seconds > 0 ? ps.total_bytes_written_mb / ps.total_time_seconds : 0;

  fmt::print(stderr, "\n--- Performance Summary ---\n");
  fmt::print(stderr, "  Total time:          {:.2f}s\n", ps.total_time_seconds);
  fmt::print(stderr, "  Total written:       {:.2f} MB ({:.2f} MB/s)\n", ps.total_bytes_written_mb, overall);

  if (ps.source_read.operation_count > 0)
  {
    double read_mb = double(ps.source_read.total_bytes) / 1e6;
    double read_s = double(ps.source_read.total_time_us) / 1e6;
    fmt::print(stderr, "  Source reading:      {:.2f} MB in {:.2f}s ({:.2f} MB/s)\n", read_mb, read_s, ps.source_read.avg_mbps);
  }

  if (ps.sort.operation_count > 0)
    fmt::print(stderr, "  Sorting:             avg {:.2f} MB/s, peak {:.2f} MB/s, low {:.2f} MB/s\n", ps.sort.avg_mbps, ps.sort.peak_mbps, ps.sort.low_mbps);

  if (ps.source_write.operation_count > 0)
    fmt::print(stderr, "  Source write IO:     avg {:.2f} MB/s, peak {:.2f} MB/s, low {:.2f} MB/s\n", ps.source_write.avg_mbps, ps.source_write.peak_mbps, ps.source_write.low_mbps);

  if (ps.tree_build_seconds > 0)
    fmt::print(stderr, "  Tree building:       {:.2f}s\n", ps.tree_build_seconds);

  if (ps.lod_generation_seconds > 0)
  {
    fmt::print(stderr, "  LOD generation:      {:.2f}s\n", ps.lod_generation_seconds);
    if (ps.lod_read.operation_count > 0)
      fmt::print(stderr, "    LOD read IO:       avg {:.2f} MB/s, peak {:.2f} MB/s, low {:.2f} MB/s\n", ps.lod_read.avg_mbps, ps.lod_read.peak_mbps, ps.lod_read.low_mbps);
    if (ps.lod_write.operation_count > 0)
      fmt::print(stderr, "    LOD write IO:      avg {:.2f} MB/s, peak {:.2f} MB/s, low {:.2f} MB/s\n", ps.lod_write.avg_mbps, ps.lod_write.peak_mbps, ps.lod_write.low_mbps);
  }
  fmt::print(stderr, "---\n");
}

void print_run_stats(dew_converter_t *converter)
{
  dew_converter_perf_stats_t perf_stats;
  dew_converter_get_live_perf_stats(converter, &perf_stats);
  print_perf_stats(perf_stats);

  dew_converter_stats_t stats;
  dew_converter_get_compression_stats(converter, &stats);
  print_compression_stats(stats);
}

} // namespace tool
