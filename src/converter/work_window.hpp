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

#include <vio/thread_pool.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>

namespace dew::converter
{

// Hands jobs to the thread pool a few at a time. A job has its place until its output is written, not
// until its work is done.
//
// The pool takes tasks in the order they come, and the compression that has to run before a write is one
// of its tasks. With all of a pass's jobs in the pool at once it is behind every one of them: nothing is
// written before the last job is done, and the output of all of them, uncompressed, is in memory.
class work_window_t
{
public:
  explicit work_window_t(vio::thread_pool_t &pool, size_t limit = 2 * std::max<size_t>(std::thread::hardware_concurrency(), 2))
    : _pool(pool)
    , _limit(limit)
  {
  }

  // Any thread. Every job has to be followed by one done().
  void run(std::function<void()> &&job)
  {
    std::unique_lock<std::recursive_mutex> lock(_mutex);
    if (_closed)
      return;
    if (_running == _limit)
    {
      _waiting.push_back(std::move(job));
      return;
    }
    _running++;
    _pool.enqueue(std::move(job));
  }

  // Any thread: a job's output is written, or there will be none.
  void done()
  {
    std::unique_lock<std::recursive_mutex> lock(_mutex);
    if (_closed || _waiting.empty())
    {
      _running--;
      _one_less.notify_all();
      return;
    }
    auto next = std::move(_waiting.front());
    _waiting.pop_front();
    _pool.enqueue(std::move(next));
  }

  // Before the pool is joined, as a stopped pool aborts on a new task. The jobs that wait are dropped.
  void close()
  {
    std::unique_lock<std::recursive_mutex> lock(_mutex);
    _closed = true;
    _waiting.clear();
  }

  // After close(), and with the loop that writes still running: until the jobs that had started have their
  // output written, which takes the pool again, to compress it. False if that is not so in time.
  bool wait_written(std::chrono::milliseconds timeout)
  {
#ifdef __EMSCRIPTEN__
    (void)timeout; // the loop that would write it is run by this thread
    return true;
#else
    std::unique_lock<std::recursive_mutex> lock(_mutex);
    return _one_less.wait_for(lock, timeout, [this] { return _running == 0; });
#endif
  }

private:
  vio::thread_pool_t &_pool;
  const size_t _limit;
  // Held while a job goes to the pool, so that none does after close(). Recursive because without threads
  // (wasm) the job runs right there, and may call done().
  std::recursive_mutex _mutex;
  std::condition_variable_any _one_less;
  std::deque<std::function<void()>> _waiting;
  size_t _running = 0;
  bool _closed = false;
};

} // namespace dew::converter
