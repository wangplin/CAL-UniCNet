// $Id$

/*
 Copyright (c) 2007-2015, Trustees of The Leland Stanford Junior University
 All rights reserved.

 Redistribution and use in source and binary forms, with or without
 modification, are permitted provided that the following conditions are met:

 Redistributions of source code must retain the above copyright notice, this 
 list of conditions and the following disclaimer.
 Redistributions in binary form must reproduce the above copyright notice, this
 list of conditions and the following disclaimer in the documentation and/or
 other materials provided with the distribution.

 THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE 
 DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR
 ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
 ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

//////////////////////////////////////////////////////////////////////
//
//  File Name: channel.hpp
//
//  The Channel models a generic channel with a multi-cycle 
//   transmission delay. The channel latency can be specified as 
//   an integer number of simulator cycles.
//
/////
#ifndef _CHANNEL_HPP
#define _CHANNEL_HPP

#include <cstddef>
#include <vector>
#include <deque>
#include <queue>
#include <cassert>

#include "globals.hpp"
#include "module.hpp"
#include "timed_module.hpp"

using namespace std;

class TimedChannels {
  std::vector<TimedModule *> _channels;

public:
  void Add(TimedModule * channel) { _channels.push_back(channel); }
  void ReadInputs() { Run(&TimedModule::ReadInputs); }
  void WriteOutputs() { Run(&TimedModule::WriteOutputs); }

  void Run(void (TimedModule::*phase)(), std::size_t worker = 0, std::size_t workers = 1)
  {
    assert(worker < workers);
    for(std::size_t i = worker; i < _channels.size(); i += workers) {
      (_channels[i]->*phase)();
    }
  }
};

template<typename T>
class Channel : public TimedModule {
public:
  Channel(Module * parent, string const & name);
  virtual ~Channel() {}

  void SetSchedule(TimedChannels * schedule);

  // Physical Parameters
  void SetLatency(int cycles);
  int GetLatency() const { return _delay ; }
  
  // Send data 
  virtual void Send(T * data);
  
  // Receive data
  virtual T * Receive(); 
  
  virtual void ReadInputs();
  virtual void Evaluate() {}
  virtual void WriteOutputs();

protected:
  TimedChannels * _timed_channels;
  int _delay;
  deque<T *> _input;
  deque<T *> _output;
  queue<pair<int, T *> > _wait_queue;

};

template<typename T>
Channel<T>::Channel(Module * parent, string const & name)
  : TimedModule(parent, name), _timed_channels(NULL), _delay(1) {
}

template<typename T>
void Channel<T>::SetSchedule(TimedChannels * schedule) {
  assert(schedule && !_timed_channels && _input.empty() && _wait_queue.empty());
  _timed_channels = schedule;
  schedule->Add(this);
}

template<typename T>
void Channel<T>::SetLatency(int cycles) {
  if(cycles <= 0) {
    Error("Channel must have positive delay.");
  }
  _delay = cycles ;
}

template<typename T>
void Channel<T>::Send(T * data) {
  if(data) {
    _input.push_back(data);
  }
}

template<typename T>
T * Channel<T>::Receive() {
  if(_output.empty()) {
    return 0;
  }
  T * const data = _output.front();
  _output.pop_front();
  return data;
}

template<typename T>
void Channel<T>::ReadInputs() {
  if(_input.empty()) {
    return;
  }
  int const ready_time = GetSimTime() + _delay - 1;
  while(!_input.empty()) {
    T * const data = _input.front();
    assert(data);
    _wait_queue.push(make_pair(ready_time, data));
    _input.pop_front();
  }
}

template<typename T>
void Channel<T>::WriteOutputs() {
  if(_wait_queue.empty()) {
    return;
  }
  int const current_time = GetSimTime();
  while(!_wait_queue.empty()) {
    pair<int, T *> const & item = _wait_queue.front();
    int const time = item.first;
    if(current_time < time) {
      break;
    }
    assert(current_time == time);
    assert(item.second);
    _output.push_back(item.second);
    _wait_queue.pop();
  }
}

#endif
