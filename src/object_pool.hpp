// Copyright (c) 2026 Sun Yat-sen University
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
// this list of conditions and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright notice,
// this list of conditions and the following disclaimer in the documentation
// and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#ifndef _OBJECT_POOL_HPP_
#define _OBJECT_POOL_HPP_

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <mutex>
#include <vector>

template<typename T>
class ObjectPool {
  enum { FreeHighWater = 1024, SpillBatch = 512, RefillBatch = 64 };

  struct Pool {
    std::vector<T *> all;
    std::vector<T *> free;
  };

  static inline thread_local Pool * _pool = nullptr;
  static inline std::vector<Pool *> _pools;
  static inline std::vector<T *> _global_free;
  static inline std::atomic<std::size_t> _pool_count{0};
  static inline std::mutex _mutex;

  static Pool & _GetPool()
  {
    if(!_pool) {
      std::lock_guard<std::mutex> lock(_mutex);
      _pool = new Pool;
      _pools.push_back(_pool);
      _pool_count.store(_pools.size(), std::memory_order_relaxed);
    }
    return *_pool;
  }

  static void _Refill(Pool & pool)
  {
    std::lock_guard<std::mutex> lock(_mutex);
    if(_global_free.empty()) return;
    std::size_t const n = std::min<std::size_t>(RefillBatch, _global_free.size());
    auto const first = _global_free.end() - n;
    pool.free.insert(pool.free.end(), first, _global_free.end());
    _global_free.erase(first, _global_free.end());
  }

  static void _Spill(Pool & pool)
  {
    std::lock_guard<std::mutex> lock(_mutex);
    auto const first = pool.free.end() - SpillBatch;
    _global_free.insert(_global_free.end(), first, pool.free.end());
    pool.free.erase(first, pool.free.end());
  }

public:
  template<typename ResetFn>
  static T * Acquire(ResetFn && reset)
  {
    Pool & pool = _GetPool();
    if(pool.free.empty() && _pool_count.load(std::memory_order_relaxed) > 1) {
      _Refill(pool);
    }
    if(pool.free.empty()) {
      T * const obj = new T();
      pool.all.push_back(obj);
      return obj;
    }
    T * const obj = pool.free.back();
    pool.free.pop_back();
    reset(*obj);
    return obj;
  }

  static void Release(T * obj)
  {
    Pool & pool = _GetPool();
    pool.free.push_back(obj);
    if(pool.free.size() >= FreeHighWater &&
       _pool_count.load(std::memory_order_relaxed) > 1) {
      _Spill(pool);
    }
  }

  // Workers must be joined before FreeAll and idle during OutStanding.
  static void FreeAll()
  {
    _global_free.clear();
    for(Pool * pool : _pools) {
      for(T * obj : pool->all) delete obj;
      delete pool;
    }
    _pools.clear();
    _pool_count.store(0, std::memory_order_relaxed);
    _pool = nullptr;
  }

  static int OutStanding()
  {
    int outstanding = -static_cast<int>(_global_free.size());
    for(Pool const * pool : _pools) {
      outstanding += int(pool->all.size()) - int(pool->free.size());
    }
    return outstanding;
  }
};

#endif
