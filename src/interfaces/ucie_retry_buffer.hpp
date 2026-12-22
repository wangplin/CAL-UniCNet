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

#ifndef _UCIE_RETRY_BUFFER_HPP_
#define _UCIE_RETRY_BUFFER_HPP_

#include <array>
#include <deque>

#include "module.hpp"
#include "ucie_type.hpp"

class Configuration;

class UCIeRetryBuffer : public Module {
public:
  using Chunk = UCIeChunk;
  struct ReplayBeat {
    Chunk chunk;
    int sequence = 0;
    int beat = 0;
  };

  UCIeRetryBuffer(Configuration const & config, Module * parent, string const & name);
  void AddBeat(int sequence, Chunk const & chunk);
  int Acknowledge(int sequence);
  void BeginReplay();
  ReplayBeat ReadBeat();
  bool IsReplaying() const { return _replaying; }

  int GetOccupancy() const { return static_cast<int>(_store.size()) - _ack_flit_ptr; }

private:
  struct ReplayFlit {
    int sequence = 0;
    int filled = 0;
    std::array<Chunk, 4> chunks;
  };

  std::deque<ReplayFlit> _store;
  int _size;
  int _ack_flit_ptr = 0;
  int _ack_sequence = 255;
  int _replay_flit_ptr = 0;
  int _replay_beat_ptr = 0;
  bool _replaying = false;

  int _CompleteFlits() const;
  void _ReleaseAcknowledged();
};

#endif
