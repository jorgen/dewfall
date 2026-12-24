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

// What `dew convert` and `dew add` share: the inputs and attributes they are given, and what they print.

#include <dew/converter/converter.h>

#include <string>
#include <vector>

namespace tool
{

struct callback_data_t
{
  bool had_errors = false;
  dew_converter_t *converter = nullptr;
};

// Progress, warnings and errors to the terminal. `data` has to outlive the converter's work.
void install_callbacks(dew_converter_t *converter, callback_data_t &data);

// More files than fit in a command line, which on Windows is 32 KB, come in a file of their names: @<file>.
bool add_input(const std::string &name, std::vector<std::string> &input);

// "a,b" as two names.
std::vector<std::string> split_names(const std::string &list);
// What can be known of the inputs before anything is written: that none of them is a file that is, that a
// dataset among them is finished, and that no points come twice because datasets have inputs in common with
// each other or with what is in `present` already. Prints what is wrong. `outputs` need not exist.
// `advice` says what to do about the first.
bool check_inputs(const std::vector<std::string> &input, const std::vector<std::string> &outputs, std::vector<std::string> present, bool allow_repeated, const char *advice);

bool drop_attributes(dew_converter_t *converter, const std::vector<std::string> &names);

void print_compression_stats(const dew_converter_stats_t &stats);
// At the end of a run.
void print_run_stats(dew_converter_t *converter);

} // namespace tool
