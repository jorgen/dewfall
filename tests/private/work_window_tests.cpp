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
#include <doctest/doctest.h>

#include "work_window.hpp"

#include <vio/thread_pool.h>

#include <algorithm>
#include <atomic>
#include <future>

using dew::converter::work_window_t;

TEST_CASE("work window: a job waits until the output of an earlier one is written")
{
  std::atomic<int> ran = 0;
  std::promise<void> fourth;
  vio::thread_pool_t pool(1); // one thread runs what is in the pool in order
  work_window_t window(pool, 3);
  for (int i = 0; i < 6; i++)
  {
    window.run([&] {
      if (++ran == 4)
        fourth.set_value();
    });
  }
  // The work of three is over, but nobody said that it is written.
  pool.enqueue([] {}).wait();
  CHECK(ran == 3);
  window.done();
  fourth.get_future().wait();
  pool.enqueue([] {}).wait();
  CHECK(ran == 4);
}

TEST_CASE("work window: every job runs, and never more than the limit at once")
{
  constexpr int job_count = 5000;
  std::atomic<int> running = 0;
  std::atomic<int> most = 0;
  std::atomic<int> finished = 0;
  std::promise<void> all;
  vio::thread_pool_t pool(8);
  work_window_t window(pool, 5);
  for (int i = 0; i < job_count; i++)
  {
    window.run([&] {
      const int now = ++running;
      int seen = most.load();
      while (seen < now && !most.compare_exchange_weak(seen, now)) {}
      // The write is another task of the pool, as compression is.
      pool.enqueue([&] {
        --running;
        const bool last = ++finished == job_count;
        window.done();
        if (last)
          all.set_value();
      });
    });
  }
  all.get_future().wait();
  CHECK(finished == job_count);
  CHECK(most <= 5);
  pool.join();
}

TEST_CASE("work window: nothing goes to the pool once it is closed")
{
  std::atomic<int> ran = 0;
  vio::thread_pool_t pool(2);
  work_window_t window(pool, 2);
  for (int i = 0; i < 10; i++)
    window.run([&] { ++ran; });
  window.close();
  pool.join();
  CHECK(ran == 2);
  // Either would abort the program if it reached the pool.
  window.done();
  window.run([&] { ++ran; });
  CHECK(ran == 2);
}

TEST_CASE("work window: closed, it can be waited for until what had started is written")
{
  vio::thread_pool_t pool(2);
  work_window_t window(pool, 2);
  std::atomic<bool> has_run = false;
  window.run([&] { has_run = true; });
  window.close();
  CHECK(!window.wait_written(std::chrono::milliseconds(20))); // it ran, and nothing says it is written
  window.done();
  CHECK(window.wait_written(std::chrono::seconds(10)));
  pool.join();
  CHECK(has_run);
}
