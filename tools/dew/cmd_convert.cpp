#include "commands.hpp"
#include "convert_common.hpp"
#include "tool_common.hpp"

#include <argh.h>
#include <fmt/printf.h>
#include <fmt/format.h>
#include <memory>
#include <string>
#include <vector>
#include <cstring>
#include <cstdlib>
#include <string_view>

#include <dew/converter/connection_cli.h>
#include <dew/converter/converter.h>

namespace
{

using namespace tool;

void upload_error_callback_t(void *user_data, const struct dew_error_t *error, uint8_t parked)
{
  auto *data = static_cast<callback_data_t *>(user_data);
  if (parked)
    data->had_errors = true; // parked = upload gave up (resume by reopening later)
  auto error_str = get_error_string(error);
  fmt::print(stderr, "\nUpload error{}: {}\n", parked ? " (parked)" : "", error_str);
}

void upload_done_callback_t(void *user_data)
{
  (void)user_data;
  fmt::print(stderr, "\nUpload complete\n");
}

template <typename T, typename Deleter>
std::unique_ptr<T, Deleter> create_unique_ptr(T *t, Deleter d)
{
  return std::unique_ptr<T, Deleter>(t, d);
}

dew_converter_compression_t parse_compression(const char *str)
{
  if (std::strcmp(str, "none") == 0)
    return dew_converter_compression_none;
  if (std::strcmp(str, "zstd") == 0)
    return dew_converter_compression_zstd;
  if (std::strcmp(str, "huff0") == 0)
    return dew_converter_compression_huff0;
  fmt::print(stderr, "Unknown compression '{}', using zstd\n", str);
  return dew_converter_compression_zstd;
}

struct args_t
{
  std::vector<std::string> input;
  std::vector<std::string> drop; // --drop: attributes to leave out
  std::string output;
  std::string connection;        // --connection spec (inline / @file / env:VAR) for a cloud output URL
  std::string cache;             // --cache: explicit local cache file for a cloud output (destination mode)
  uint64_t cache_max_bytes = 0;  // --cache-max-bytes: resident cap for the cache file; 0 = unlimited
  dew_converter_compression_t compression;
  bool inspect = false;
  bool all_levels = false;       // --all-levels: store the LOD nodes that are nearly copies too
  bool allow_repeated = false;   // --allow-repeated: datasets with inputs in common
  uint32_t node_point_limit = 0; // points per node / blob-size lever; 0 = converter default
};

// Byte counts accept an optional K/M/G suffix (binary units).
uint64_t parse_byte_size(const char *str)
{
  char *end = nullptr;
  uint64_t value = std::strtoull(str, &end, 10);
  if (end && *end)
  {
    switch (*end)
    {
    case 'k': case 'K': value <<= 10; break;
    case 'm': case 'M': value <<= 20; break;
    case 'g': case 'G': value <<= 30; break;
    default: break;
    }
  }
  return value;
}

void print_convert_usage()
{
  fmt::print(stderr, "Usage: dew convert [options] <input.las|laz|ply|dew> [more inputs ...]\n\n");
  fmt::print(stderr, "Convert point cloud input into a .dew dataset -- a local packed file or, with a cloud\n");
  fmt::print(stderr, "URL, uploaded incrementally while the conversion runs.\n\n");
  fmt::print(stderr, "An input @<file> stands for the inputs that file names, one a line.\n\n");
  fmt::print(stderr, "Several .dew files as input are merged into the new one, with other input if there is any.\n");
  fmt::print(stderr, "To merge into one of them, use 'dew add -o' with that one.\n\n");
  fmt::print(stderr, "Options:\n");
  fmt::print(stderr, "  -o, --out <url>          output: file path, dir://, s3://, az:// (default: out.dew)\n");
  fmt::print(stderr, "  -C, --connection <spec>  connection string for a cloud output (inline / @file / env:VAR)\n");
  fmt::print(stderr, "  -c, --compression <m>    none | zstd | huff0 (default: zstd)\n");
  fmt::print(stderr, "  -n, --node-points <N>    points per octree node (the blob-size lever)\n");
  fmt::print(stderr, "  -x, --drop <a,b,...>     attributes to leave out, such as gps_time\n");
  fmt::print(stderr, "      --all-levels         store coarse levels that are nearly copies of the next one too\n");
  fmt::print(stderr, "      --allow-repeated     take .dew files that are made from some of the same inputs\n");
  fmt::print(stderr, "      --cache <path>       explicit local cache file for a cloud output\n");
  fmt::print(stderr, "      --cache-max-bytes <N[K|M|G]>  resident cap for the cache file\n");
  fmt::print(stderr, "  -i, --inspect            print a dataset's stats instead of converting\n");
}

bool parse_arguments(int argc, char **argv, args_t &args, int &exit_code)
{
  argh::parser cmdl;
  cmdl.add_params({"-o", "--out", "-u", "--url", "-C", "--connection", "-c", "--compression", "-n", "--node-points", "-x", "--drop", "--cache", "--cache-max-bytes"});
  cmdl.parse(argc, argv);

  if (cmdl[{"-h", "--help"}])
  {
    print_convert_usage();
    exit_code = 0; // help is not an error
    return false;
  }
  if (!tool::check_options(cmdl, {"i", "inspect", "all-levels", "allow-repeated"}, {"o", "out", "u", "url", "C", "connection", "c", "compression", "n", "node-points", "x", "drop", "cache", "cache-max-bytes"}))
    return false;

  for (size_t i = 1; i < cmdl.pos_args().size(); i++)
  {
    if (!add_input(cmdl[i], args.input))
      return false;
  }

  if (auto v = cmdl({"-o", "--out", "-u", "--url"}))
    args.output = v.str();
  args.connection = cmdl({"-C", "--connection"}).str();
  if (auto v = cmdl({"-c", "--compression"}))
    args.compression = parse_compression(v.str().c_str());
  if (auto v = cmdl({"-n", "--node-points"}))
  {
    if (!tool::parse_u32(v.str(), args.node_point_limit))
    {
      fmt::print(stderr, "Error: --node-points requires a non-negative integer\n");
      return false;
    }
  }
  args.drop = split_names(cmdl({"-x", "--drop"}).str());
  args.cache = cmdl("--cache").str();
  if (auto v = cmdl("--cache-max-bytes"))
    args.cache_max_bytes = parse_byte_size(v.str().c_str());
  args.inspect = cmdl[{"-i", "--inspect"}];
  args.all_levels = cmdl["--all-levels"];
  args.allow_repeated = cmdl["--allow-repeated"];

  return true;
}

} // namespace

int cmd_convert(int argc, char **argv)
{
  args_t args;
  args.output = "out.dew";
  args.compression = dew_converter_compression_zstd;
  int parse_exit = 1;
  if (!parse_arguments(argc, argv, args, parse_exit))
    return parse_exit;

  if (args.inspect)
  {
    if (args.input.empty())
    {
      fmt::print(stderr, "No file specified for --inspect\n");
      return 1;
    }
    auto &filename = args.input[0];
    dew_error_t *err = nullptr;
    auto *conv = dew_converter_create(filename.c_str(), filename.size(), dew_open_file_semantics_read_only, &err);
    if (!conv)
    {
      const char *err_str = "unknown";
      size_t err_len = 0;
      if (err)
        dew_error_get_info(err, nullptr, &err_str, &err_len);
      fmt::print(stderr, "Failed to read stats from '{}': {}\n", filename, err_str);
      if (err)
        dew_error_destroy(err);
      return 1;
    }
    dew_converter_stats_t stats;
    dew_converter_get_compression_stats(conv, &stats);
    print_compression_stats(stats);
    dew_converter_destroy(conv);
    return 0;
  }

  if (args.input.empty())
  {
    print_convert_usage();
    return 1;
  }

  // The output is emptied when it is opened, so what is wrong with the inputs has to be known before.
  {
    std::vector<std::string> outputs = {args.output};
    if (constexpr std::string_view scheme = "file://"; args.output.starts_with(scheme))
      outputs[0] = args.output.substr(scheme.size());
    if (!args.cache.empty())
      outputs.push_back(args.cache);
    if (!check_inputs(args.input, outputs, {}, args.allow_repeated, "To add the others to it use 'dew add -o <dataset.dew> <inputs>', without it among the inputs"))
      return 1;
  }

  std::vector<dew_converter_str_buffer> input_str_buf(args.input.size());
  std::transform(args.input.begin(), args.input.end(), input_str_buf.begin(), [](const std::string &str) -> dew_converter_str_buffer { return {str.c_str(), static_cast<uint32_t>(str.size())}; });

  std::string connection;
  {
    std::string conn_error;
    if (!dew::converter::cli::resolve_connection_spec(args.connection, connection, conn_error))
    {
      fmt::print(stderr, "Connection error: {}\n", conn_error);
      return 1;
    }
  }
  dew_error_t *create_error = nullptr;
  // --cache pins an explicit local cache file for a cloud destination; without it a cloud URL still
  // converts through an implicit cache in the OS cache dir (create_with_connection reroutes).
  auto converter = args.cache.empty()
                     ? create_unique_ptr(dew_converter_create_with_connection(args.output.data(), args.output.size(), connection.data(), connection.size(), dew_open_file_semantics_truncate, &create_error), &dew_converter_destroy)
                     : create_unique_ptr(dew_converter_create_with_destination(args.cache.data(), args.cache.size(), args.output.data(), args.output.size(), connection.data(), connection.size(), dew_open_file_semantics_truncate, &create_error),
                                         &dew_converter_destroy);
  if (!converter)
  {
    if (create_error)
    {
      auto error_str = get_error_string(create_error);
      fmt::print(stderr, "Failed to create converter: {}\n", error_str);
      dew_error_destroy(create_error);
    }
    return 1;
  }
  if (args.cache_max_bytes)
    dew_converter_set_cache_max_bytes(converter.get(), args.cache_max_bytes);
  callback_data_t cb_data;
  install_callbacks(converter.get(), cb_data);
  dew_converter_upload_callbacks_t upload_callbacks = {};
  upload_callbacks.error = &upload_error_callback_t;
  upload_callbacks.done = &upload_done_callback_t;
  dew_converter_set_upload_callbacks(converter.get(), upload_callbacks, &cb_data);
  dew_converter_set_compression(converter.get(), args.compression);
  if (args.node_point_limit > 0)
    dew_converter_set_node_point_limit(converter.get(), args.node_point_limit);
  if (args.all_levels)
    dew_converter_set_lod_leave_out(converter.get(), 0);
  if (!drop_attributes(converter.get(), args.drop))
    return 1;
  dew_converter_add_data_file(converter.get(), input_str_buf.data(), int(input_str_buf.size()));
  dew_converter_wait_idle(converter.get());

  print_run_stats(converter.get());
  return cb_data.had_errors ? 1 : 0;
}
