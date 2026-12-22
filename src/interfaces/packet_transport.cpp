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

#include "packet_transport.hpp"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <utility>

#include "config_utils.hpp"
#include "credit.hpp"
#include "ucie_payload.hpp"

PacketTransport::PacketTransport(Configuration const & config,
                           Configuration const & local_router_config,
                           Configuration const & remote_router_config,
                           Module * parent)
  : UCIeTransport(parent, "packet")
{
  _format = config.GetInt("ucie_flit_format");
  assert(_format == 1 || _format == 5 || _format == 6);
  _raw_mode = _format == 1;
  _tx_vcs = remote_router_config.GetInt("num_vcs");
  _rx_vcs = local_router_config.GetInt("num_vcs");
  _tx_fifo_size = config.GetInt("tx_protocol_fifo_size");
  _rx_fifo_size = config.GetInt("rx_protocol_fifo_size");
  _router_channel_bytes = local_router_config.GetInt("channel_bytes");
  int const packet_bytes = config.GetInt("packet_bytes");
  if(_raw_mode && packet_bytes > 0 &&
     int64_t(_tx_fifo_size) * _router_channel_bytes <
       min(packet_bytes, int(UCIeFdiBeat::Bytes))) {
    Error(
      "UCIe TX Protocol FIFO cannot buffer enough bytes to start this packet.");
  }
  _tx_buffers.resize(_tx_vcs);
  _tx_consume_flits.resize(_tx_vcs);
  _rx_buffers.resize(_rx_vcs);
}

PacketTransport::~PacketTransport()
{
  for(deque<Flit *> const & buffer : _tx_buffers) {
    for(Flit * flit : buffer) {
      flit->Free();
    }
  }
  for(deque<Flit *> const & buffer : _rx_buffers) {
    for(Flit * flit : buffer) {
      flit->Free();
    }
  }
  for(Flit * flit : _rx_unpacker_flits) {
    flit->Free();
  }
  while(!_tx_credits.empty()) {
    _tx_credits.front()->Free();
    _tx_credits.pop();
  }
}

int PacketTransport::_ValidBytes(Flit const * flit)
{
  return flit->payload_valid_bytes > 0 ? flit->payload_valid_bytes :
                                         flit->channel_bytes;
}

void PacketTransport::ReceiveFlit(Flit * flit)
{
  assert(flit);
  int const vc = flit->vc;
  assert(vc >= 0 && vc < _tx_vcs);
  if(int(_tx_buffers[vc].size()) >= _tx_fifo_size) {
    Error("UCIe TX Protocol input buffer overflow.");
  }
  if(flit->pid < 0 || flit->packet_bytes <= 0 ||
     flit->channel_bytes != _router_channel_bytes ||
     _ValidBytes(flit) > flit->channel_bytes) {
    Error("Invalid UCIe payload metadata.");
  }
  _tx_buffers[vc].push_back(flit);
}

Credit * PacketTransport::PopTxCredit()
{
  if(_tx_credits.empty()) {
    return nullptr;
  }
  Credit * const credit = _tx_credits.front();
  _tx_credits.pop();
  return credit;
}

bool PacketTransport::_IsPackAvailable(int vc, int index, int space) const
{
  deque<Flit *> const & buffer = _tx_buffers[vc];
  if(index >= int(buffer.size()) || !buffer[index]->head) return false;
  if(!_raw_mode) return true;

  Flit const * const head_flit = buffer[index];
  int const required_bytes = min(space, head_flit->packet_bytes);

  int64_t buffered_bytes = 0;
  for(int i = index; i < int(buffer.size()) && buffered_bytes < required_bytes; ++i) {
    if(buffer[i]->pid != head_flit->pid) break;
    buffered_bytes += _ValidBytes(buffer[i]);
  }
  return buffered_bytes >= required_bytes;
}

int PacketTransport::_TxSelectVC(int space, int & offset)
{
  for(int i = 0; i < _tx_vcs; ++i) {
    int const vc = (offset + i) % _tx_vcs;
    if(_IsPackAvailable(vc, _tx_consume_flits[vc], space)) {
      offset = (vc + 1) % _tx_vcs;
      return vc;
    }
  }
  return -1;
}

void PacketTransport::EvaluateTx(bool fdi_can_accept)
{
  if(!fdi_can_accept) return;

  std::fill(_tx_consume_flits.begin(), _tx_consume_flits.end(), 0);
  UCIeFdiBeat pack;
  TxPackerContext context = _tx_packer_context;
  UCIePayloadRange const range =
    ucie_payload_range(_format, _tx_packer_beat_index);
  int offset = range.begin;
  int packets = 0;
  int vc_rr_offset = _tx_vc_rr_offset;

  std::shared_ptr<UCIePayloadMetadata> payload;
  while(offset < range.end && packets < MaxPackets) {
    if(context.vc < 0) {
      context.vc = _TxSelectVC(range.end - offset, vc_rr_offset);
      if(context.vc < 0) {
        break;
      }
      Flit const * const head_flit =
        _tx_buffers[context.vc][_tx_consume_flits[context.vc]];
      context.pid = head_flit->pid;
      context.packet_bytes = head_flit->packet_bytes;
    }

    int const vc = context.vc;
    deque<Flit *> const & buffer = _tx_buffers[vc];
    int & consumed_flits = _tx_consume_flits[vc];
    if(consumed_flits >= int(buffer.size())) {
      break;
    }

    Flit const * const flit = buffer[consumed_flits];
    if(flit->pid != context.pid || flit->packet_bytes != context.packet_bytes) {
      Error("UCIe TX Protocol packet changes before its tail.");
    }

    int const flit_bytes = _ValidBytes(flit);
    int const available = flit_bytes - context.flit_offset;
    assert(available > 0);
    int const take = min({
      range.end - offset,
      available,
      context.packet_bytes - context.packet_offset
    });
    assert(take > 0);

    if(!payload) payload = std::make_shared<UCIePayloadMetadata>();
    if(context.flit_offset == 0) context.source = ucie_payload::Snapshot(*flit);

    payload->spans.push_back({context.source, context.packet_offset, offset, take});

    offset += take;
    context.packet_offset += take;
    context.flit_offset += take;

    if(context.flit_offset == flit_bytes) {
      ++consumed_flits;
      context.flit_offset = 0;
      context.source.reset();
    }

    if(context.packet_offset == context.packet_bytes) {
      if(context.flit_offset != 0) {
        Error("UCIe source flit crosses a packet tail.");
      }
      context = TxPackerContext{};
      ++packets;
    }
  }

  bool valid;
  if(!_raw_mode) {
    valid = bool(payload) || _tx_packer_beat_index != 0;
  } else {
    valid = bool(payload) && (context.vc < 0 || offset == range.end);
  }

  if(valid) {
    if(!_raw_mode && _tx_packer_beat_index == 0) {
      pack.data[0] = 0x40; // Payload PID 01.
    }

    pack.payload = std::move(payload);
    _tx_packer_beat = std::move(pack);

    _tx_packer_context = std::move(context);
    _tx_vc_rr_offset = vc_rr_offset;
  }
}

std::optional<UCIeFdiBeat> PacketTransport::UpdateTx()
{
  if(_tx_packer_beat) {
    Credit * credit = nullptr;
    for(int vc = 0; vc < _tx_vcs; ++vc) {
      for(int count = 0; count < _tx_consume_flits[vc]; ++count) {
        Flit * const flit = _tx_buffers[vc].front();
        _tx_buffers[vc].pop_front();
        flit->Free();

        if(!credit) credit = Credit::New();
        credit->vc.push_back(vc);
      }
    }
    if(credit) _tx_credits.push(credit);

    if(!_raw_mode) _tx_packer_beat_index = (_tx_packer_beat_index + 1) & 3;
  }

  return std::exchange(_tx_packer_beat, std::nullopt);
}

Flit * PacketTransport::_CreateRxFlit() const
{
  RxUnpackerContext const & context = _rx_unpacker_context;
  assert(context.source && context.flit_bytes > 0);
  int const offset = context.packet_offset - context.flit_bytes;

  Flit * const flit = Flit::New();
  *flit = *context.source;
  flit->AssignID();
  flit->fid = offset / _router_channel_bytes;
  flit->head = offset == 0;
  flit->tail = context.packet_offset == context.packet_bytes;
  flit->channel_bytes = _router_channel_bytes;
  flit->payload_valid_bytes = context.flit_bytes;

  if(!flit->head) {
    flit->dest = -1;
  }

  return flit;
}

void PacketTransport::EvaluateRx(UCIeFdiBeat const * input)
{
  assert(_rx_unpacker_flits.empty());
  if(!input || !input->payload) return;

  RxUnpackerContext & context = _rx_unpacker_context;

  for(UCIePayloadSpan const & span : input->payload->spans) {
    Flit const * const source = span.flit.get();

    if(context.pid < 0) {
      assert(span.packet_byte_offset == 0 && source->head);
      context.pid = source->pid;
      context.vc = source->vc;
      context.packet_bytes = source->packet_bytes;
      assert(context.vc >= 0 && context.vc < _rx_vcs);
    }

    assert(source->pid == context.pid && source->vc == context.vc &&
           source->packet_bytes == context.packet_bytes &&
           span.packet_byte_offset == context.packet_offset);

    int remaining = span.bytes;
    while(remaining > 0) {
      if(!context.source) {
        context.source = span.flit;
      }

      int const take = min(remaining, _router_channel_bytes - context.flit_bytes);
      context.flit_bytes += take;
      context.packet_offset += take;
      remaining -= take;

      bool const packet_complete =
        context.packet_offset == context.packet_bytes;

      if(context.flit_bytes == _router_channel_bytes || packet_complete) {
        _rx_unpacker_flits.push_back(_CreateRxFlit());
        context.flit_bytes = 0;
        context.source.reset();
      }

      if(packet_complete) {
        assert(remaining == 0);
        context = RxUnpackerContext();
      }
    }
  }
}

void PacketTransport::UpdateRx()
{
  for(Flit * flit : _rx_unpacker_flits) {
    if(_rx_fifo_size > 0 && _rx_occupancy >= _rx_fifo_size) {
      Error("UCIe structural RX Protocol FIFO overflow; "
            "increase rx_protocol_fifo_size.");
    }
    _rx_buffers[flit->vc].push_back(flit);
    ++_rx_occupancy;
  }
  _rx_unpacker_flits.clear();
}

UCIeFdiBeat const * PacketTransport::TxBeat() const
{
  return _tx_packer_beat ? &*_tx_packer_beat : nullptr;
}

Flit const * PacketTransport::PeekRxFlit(int vc) const
{
  return _rx_buffers[vc].empty() ? nullptr : _rx_buffers[vc].front();
}

Flit * PacketTransport::PopRxFlit(int vc)
{
  assert(!_rx_buffers[vc].empty());
  Flit * const flit = _rx_buffers[vc].front();
  _rx_buffers[vc].pop_front();
  --_rx_occupancy;
  return flit;
}

bool PacketTransport::Active() const
{
  if(_tx_packer_context.vc >= 0 || _tx_packer_beat_index != 0 ||
     !_tx_credits.empty()) {
    return true;
  }
  for(deque<Flit *> const & buffer : _tx_buffers) {
    if(!buffer.empty()) return true;
  }
  return _rx_occupancy > 0 || _rx_unpacker_context.pid >= 0;
}
