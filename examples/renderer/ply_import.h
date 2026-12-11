#pragma once

// A PLY file on its way to being shown: it is converted to a dataset in the system's temporary folder,
// which is what the scene opens, and which goes away with this. `dew convert` makes one to keep.

#include <dew/dewpp.hpp>

#include <dew/converter/converter.h>

#include <fmt/format.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <system_error>

class ply_import_t
{
public:
  enum class state_t
  {
    running,
    done,
    failed
  };

  static bool is_ply(std::string_view url)
  {
    constexpr std::string_view extension = ".ply";
    return url.size() >= extension.size() && url.find("://") == std::string_view::npos &&
           std::ranges::equal(url.substr(url.size() - extension.size()), extension, [](char a, char b) { return std::tolower((unsigned char)a) == b; });
  }

  // Starts at once, on the converter's own threads.
  explicit ply_import_t(std::string source)
    : _source(std::move(source))
    , _started(std::chrono::steady_clock::now())
  {
    std::error_code error;
    const auto folder = std::filesystem::temp_directory_path(error);
    if (error)
    {
      fail("there is no temporary folder to convert into");
      return;
    }
    _file = folder / fmt::format("dewfall-viewer-{}.dew", std::chrono::system_clock::now().time_since_epoch().count());
    const auto name = _file.u8string();
    _dataset.assign(name.begin(), name.end());

    auto converter = dewpp::converter_t::create(_dataset, dew_open_file_semantics_truncate);
    if (!converter)
    {
      fail(converter.error().message());
      return;
    }
    _converter = std::move(*converter);
    dew_converter_runtime_callbacks_t callbacks{};
    callbacks.error = [](void *self, const dew_error_t *converter_error) {
      const char *message = nullptr;
      size_t size = 0;
      dew_error_get_info(converter_error, nullptr, &message, &size);
      static_cast<ply_import_t *>(self)->fail({message, size});
    };
    dew_converter_set_runtime_callbacks(_converter.handle(), callbacks, this);
    dew_converter_str_buffer input{_source.c_str(), uint32_t(_source.size())};
    dew_converter_add_data_file(_converter.handle(), &input, 1);
  }

  // Waits for a conversion that is still running: there is no stopping one.
  ~ply_import_t()
  {
    finish();
    std::error_code error;
    if (!_file.empty())
      std::filesystem::remove(_file, error);
  }
  ply_import_t(const ply_import_t &) = delete;
  ply_import_t &operator=(const ply_import_t &) = delete;

  // Asked once a frame. Once it is not `running` the dataset is complete, or error() says why not.
  state_t poll()
  {
    if (_converter)
    {
      if (dew_converter_status(_converter.handle()) == dew_conversion_status_in_progress)
        return state_t::running;
      finish();
    }
    return error().empty() ? state_t::done : state_t::failed;
  }

  [[nodiscard]] const std::string &source() const
  {
    return _source;
  }
  [[nodiscard]] const std::string &dataset() const
  {
    return _dataset;
  }
  [[nodiscard]] int seconds() const
  {
    return int(std::chrono::duration_cast<std::chrono::seconds>(std::chrono::steady_clock::now() - _started).count());
  }
  [[nodiscard]] std::string error() const
  {
    std::lock_guard<std::mutex> lock(_mutex);
    return _error;
  }

private:
  // The first error is the one that says what is wrong. Called from the converter's threads.
  void fail(std::string_view why)
  {
    std::lock_guard<std::mutex> lock(_mutex);
    if (_error.empty())
      _error = why;
  }

  void finish()
  {
    if (!_converter)
      return;
    dew_converter_wait_idle(_converter.handle());
    _converter.reset();
  }

  std::string _source;
  std::chrono::steady_clock::time_point _started;
  std::filesystem::path _file;
  std::string _dataset; // _file, in UTF-8
  mutable std::mutex _mutex;
  std::string _error;
  dewpp::converter_t _converter;
};
