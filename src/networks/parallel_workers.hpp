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

#ifndef UNICNET_PARALLEL_WORKERS_HPP
#define UNICNET_PARALLEL_WORKERS_HPP

#include <atomic>
#include <cstddef>
#include <deque>
#include <thread>
#include <vector>

#include "channel.hpp"
#include "flit.hpp"
#include "timed_module.hpp"

class ParallelWorkers {
private:
  struct Task {
    TimedModule * module;
    std::vector<Flit *> flits;
  };

  struct alignas(64) State {
    std::atomic<bool> pending{false};
  };

  std::vector<Task> _tasks;
  std::vector<State> _state;
  std::vector<std::thread> _threads;
  std::atomic<bool> _stop;
  void (TimedModule::*_phase)();
  TimedChannels * _channels;

  void _Stop()
  {
    _stop.store(true, std::memory_order_relaxed);
    for(std::thread & thread : _threads) thread.join();
  }

  static void _Wait(unsigned & spins)
  {
    if(++spins < 256) {
#if defined(__i386__) || defined(__x86_64__)
      __builtin_ia32_pause();
#endif
    } else {
      std::this_thread::yield();
      spins = 0;
    }
  }

  void _Run(std::size_t worker)
  {
    if(_channels) {
      _channels->Run(_phase, worker, _state.size() + 1);
      return;
    }
    for(std::size_t i = worker; i < _tasks.size(); i += _state.size() + 1) {
      Flit::DeferIDs(&_tasks[i].flits);
      (_tasks[i].module->*_phase)();
      Flit::DeferIDs(NULL);
    }
  }

  void _Execute(void (TimedModule::*method)(), TimedChannels * schedule = NULL)
  {
    _phase = method;
    _channels = schedule;
    // Release publishes inputs; completion acquires each module's results.
    for(State & worker : _state) worker.pending.store(true, std::memory_order_release);
    _Run(0);
    for(State & worker : _state) {
      unsigned spins = 0;
      while(worker.pending.load(std::memory_order_acquire)) _Wait(spins);
    }
  }

public:
  ParallelWorkers(std::deque<TimedModule *> const & modules, int count)
    : _state(count - 1), _stop(false), _phase(NULL), _channels(NULL)
  {
    _tasks.reserve(modules.size());
    for(TimedModule * module : modules) _tasks.push_back({module, {}});
    try {
      for(std::size_t i = 0; i < _state.size(); ++i) _threads.emplace_back([this, i] {
        unsigned spins = 0;
        while(!_stop.load(std::memory_order_relaxed)) {
          if(!_state[i].pending.load(std::memory_order_acquire)) {
            _Wait(spins);
            continue;
          }
          _Run(i + 1);
          _state[i].pending.store(false, std::memory_order_release);
        }
      });
    } catch(...) {
      _Stop();
      throw;
    }
  }

  ~ParallelWorkers() { _Stop(); }

  void ReadInputs(TimedChannels & schedule)
  {
    _Execute(&TimedModule::ReadInputs, &schedule);
    _Execute(&TimedModule::ReadInputs);
  }

  void WriteOutputs(TimedChannels & schedule)
  {
    _Execute(&TimedModule::WriteOutputs, &schedule);
    _Execute(&TimedModule::WriteOutputs);
  }

  void Evaluate()
  {
    _Execute(&TimedModule::Evaluate);
    // Keep IDs identical to serial Evaluate, regardless of task scheduling.
    for(Task & task : _tasks) {
      for(Flit * flit : task.flits) flit->id = Flit::NextID();
      task.flits.clear();
    }
  }
};

#endif
