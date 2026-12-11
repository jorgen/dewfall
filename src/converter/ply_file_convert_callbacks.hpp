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

#include <dew/converter/converter.h>

#include <cstddef>

namespace dew::converter
{

// Whether the PLY reader should have this file: it starts as a PLY file does, or it is named .ply (so
// that one which is missing or damaged is reported as a PLY file and not as a LAS one).
bool is_ply_file(const char *filename, size_t filename_size);

// Reads the points of a PLY file: ascii, or binary of either byte order.
//
// The points are the records of the "vertex" element; other elements (faces, cameras) are passed over.
// x, y and z become "xyz", red/green/blue "rgb", nx/ny/nz "normal", and every other scalar property an
// attribute of its own name and type. List properties have no fixed size per point and are left out, as
// are points whose position is not finite: scanners write those where they measured nothing.
dew_converter_file_convert_callbacks_t ply_callbacks();

} // namespace dew::converter
