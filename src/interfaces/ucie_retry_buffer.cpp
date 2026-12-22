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

#include "ucie_retry_buffer.hpp"

#include <cassert>

#include "config_utils.hpp"
#include "misc_utils.hpp"

UCIeRetryBuffer::UCIeRetryBuffer(Configuration const & config, Module * parent,
                                 string const & name)
  : Module(parent, name)
{
  _size = config.GetInt("ucie_retry_buffer_size");
  if(_size <= 0) Error("ucie_retry_buffer_size must be positive.");
}

int UCIeRetryBuffer::_CompleteFlits() const
{
  int const occupancy = GetOccupancy();
  if(!occupancy) return 0;
  return occupancy - (_store.back().filled != 4);
}

void UCIeRetryBuffer::AddBeat(int sequence, Chunk const & chunk)
{
  assert(!_replaying);
  bool const new_flit = _store.empty() || _store.back().filled == 4;
  int const expected = new_flit ?
    ucie_seq_increment(_store.empty() ? _ack_sequence : _store.back().sequence) :
    _store.back().sequence;
  if(sequence != expected) Error("UCIe retry storage sequence mismatch.");

  if(new_flit) {
    if(_store.size() >= static_cast<size_t>(_size)) {
      Error("UCIe replay storage capacity exceeded.");
    }
    _store.emplace_back();
    _store.back().sequence = sequence;
  }
  ReplayFlit & flit = _store.back();
  assert(flit.filled < 4);
  flit.chunks[flit.filled++] = chunk;
}

int UCIeRetryBuffer::Acknowledge(int sequence)
{
  if(sequence < 1 || sequence > 255) Error("UCIe invalid ACK/NAK sequence number.");
  int const count = ucie_seq_distance(sequence, _ack_sequence);
  if(count > _CompleteFlits()) {
    Error("UCIe invalid ACK/NAK sequence number.");
  }
  if(count) {
    assert(_store[_ack_flit_ptr + count - 1].sequence == sequence);
    _ack_sequence = sequence;
    _ack_flit_ptr += count;
    _ReleaseAcknowledged();
  }
  return count;
}

void UCIeRetryBuffer::_ReleaseAcknowledged()
{
  // Pop only entries both acknowledged and no longer needed by replay.
  while(_ack_flit_ptr && (!_replaying || _replay_flit_ptr)) {
    _store.pop_front();
    --_ack_flit_ptr;
    if(_replay_flit_ptr) --_replay_flit_ptr;
  }
}

void UCIeRetryBuffer::BeginReplay()
{
  assert(!_replaying && GetOccupancy() && _CompleteFlits() == GetOccupancy());
  _replay_flit_ptr = _ack_flit_ptr;
  _replay_beat_ptr = 0;
  _replaying = true;
}

UCIeRetryBuffer::ReplayBeat UCIeRetryBuffer::ReadBeat()
{
  assert(_replaying);
  ReplayFlit const & flit = _store[_replay_flit_ptr];
  assert(flit.filled == 4);
  ReplayBeat result{flit.chunks[_replay_beat_ptr], flit.sequence, _replay_beat_ptr};
  if(++_replay_beat_ptr == 4) {
    _replay_beat_ptr = 0;
    ++_replay_flit_ptr;
    _replaying = _replay_flit_ptr < static_cast<int>(_store.size());
    _ReleaseAcknowledged();
  }
  return result;
}
