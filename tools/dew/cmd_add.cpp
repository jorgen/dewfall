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
#include "commands.hpp"
#include "convert_common.hpp"
#include "tool_common.hpp"

#include <argh.h>
#include <fmt/format.h>

#include <dew/converter/converter.h>

#include "input_dataset.hpp"

#include <algorithm>
#include <filesystem>
#include <string>
#include <vector>

namespace
{

void print_add_usage()
{
  fmt::print(stderr, "Usage: dew add -o <dataset.dew> [options] <input.las|laz|ply|dew> [more inputs ...]\n\n");
  fmt::print(stderr, "Add point cloud input to a local .dew dataset. Only the parts of it that get points are\n");
  fmt::print(stderr, "written again. The inputs are added together at the end: if one of them fails or the run is\n");
  fmt::print(stderr, "interrupted, the dataset is what it was. An input it has already, by name, is skipped.\n\n");
  fmt::print(stderr, "Another .dew file as input is merged into the dataset: all of its points come along, and it\n");
  fmt::print(stderr, "is only read. It is skipped if the dataset has all of the inputs it was made from, and\n");
  fmt::print(stderr, "refused if it has some of them.\n\n");
  fmt::print(stderr, "An input @<file> stands for the inputs that file names, one a line.\n\n");
  fmt::print(stderr, "Options:\n");
  fmt::print(stderr, "  -o, --out <dataset.dew>  the dataset to add to, which has to exist\n");
  fmt::print(stderr, "  -a, --all-attributes     take the attributes the dataset does not have, too\n");
  fmt::print(stderr, "  -x, --drop <a,b,...>     attributes to leave out, such as gps_time\n");
  fmt::print(stderr, "      --allow-repeated     add a .dew file even if the dataset has some of its inputs already\n");
}

} // namespace

int cmd_add(int argc, char **argv)
{
  argh::parser cmdl;
  cmdl.add_params({"-o", "--out", "-x", "--drop"});
  cmdl.parse(argc, argv);
  if (cmdl[{"-h", "--help"}])
  {
    print_add_usage();
    return 0;
  }
  if (!tool::check_options(cmdl, {"a", "all-attributes", "allow-repeated"}, {"o", "out", "x", "drop"}))
    return 1;
  // Named by an option and not by its place, so that `dew add *.dew` does not change whichever comes first.
  const std::string dataset = cmdl({"-o", "--out"}).str();
  if (dataset.empty())
  {
    fmt::print(stderr, "Error: no dataset to add to. Name it with -o: dew add -o <dataset.dew> <input> [more inputs ...]\n");
    return 1;
  }
  std::vector<std::string> input;
  for (size_t i = 1; i < cmdl.pos_args().size(); i++)
  {
    if (!tool::add_input(cmdl[i], input))
      return 1;
  }
  if (input.empty())
  {
    fmt::print(stderr, "Error: nothing to add to '{}'\n\n", dataset);
    print_add_usage();
    return 1;
  }

  if (dataset.find("://") != std::string::npos)
  {
    fmt::print(stderr, "Error: '{}' is not a local .dew file. Copy it to one with 'dew copy' first\n", dataset);
    return 1;
  }
  std::error_code file_error;
  if (!std::filesystem::is_regular_file(dataset, file_error))
  {
    fmt::print(stderr, "Error: there is no dataset '{}'. Make one with 'dew convert'\n", dataset);
    return 1;
  }
  // Of a conversion that was interrupted, the inputs it did not finish would be read again as soon as the
  // dataset is opened for writing, and be added with the new ones.
  dew::converter::dataset_origin_t origin;
  if (const auto error = dew::converter::read_dataset_origin(dataset, origin); error.code != 0)
  {
    fmt::print(stderr, "Error: failed to read {}\n", error.msg);
    return 1;
  }
  if (!origin.finished)
  {
    fmt::print(stderr, "Error: '{}' is from a conversion that was not finished, or by a version that did not say. Convert its inputs again\n", dataset);
    return 1;
  }

  if (!tool::check_inputs(input, {dataset}, std::move(origin.sources), cmdl["--allow-repeated"], "Leave it out of the inputs: nothing was added"))
    return 1;

  dew_error_t *create_error = nullptr;
  tool::converter_handle_t converter(dew_converter_create(dataset.data(), dataset.size(), dew_open_file_semantics_open_existing, &create_error));
  if (!converter)
  {
    fmt::print(stderr, "Error: failed to open '{}': {}\n", dataset, create_error ? tool::get_error_string(create_error) : "unknown error");
    if (create_error)
      dew_error_destroy(create_error);
    return 1;
  }
  tool::callback_data_t cb_data;
  tool::install_callbacks(converter, cb_data);
  if (!tool::drop_attributes(converter, tool::split_names(cmdl({"-x", "--drop"}).str())))
    return 1;
  if (!cmdl[{"-a", "--all-attributes"}])
    dew_converter_set_known_attributes_only(converter, 1);

  std::vector<dew_converter_str_buffer> buffers(input.size());
  std::ranges::transform(input, buffers.begin(), [](const std::string &str) -> dew_converter_str_buffer { return {str.c_str(), uint32_t(str.size())}; });
  dew_converter_add_data_file(converter, buffers.data(), uint32_t(buffers.size()));
  dew_converter_wait_idle(converter);

  tool::print_run_stats(converter);
  return cb_data.had_errors ? 1 : 0;
}
