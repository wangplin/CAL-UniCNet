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

#include "ucie_protocol.hpp"

#include <cassert>
#include <utility>

#include "buffer_state.hpp"
#include "config_utils.hpp"
#include "roundrobin_arb.hpp"
#include "flit.hpp"
#include "ucie_transport.hpp"

UCIeProtocol::UCIeProtocol(Configuration const & config,
                           Configuration const & local_router_config,
                           Configuration const & remote_router_config,
                           Module * parent, string const & name)
  : Module(parent, name),
    _transport(UCIeTransport::New(config, local_router_config, remote_router_config, this))
{
  _raw_mode = config.GetInt("ucie_flit_format") == 1;
  _rx_vcs = local_router_config.GetInt("num_vcs");
  _tx_pipe.resize(config.GetInt("ucie_tx_pipe_delay"));
  _rx_pipe.resize(config.GetInt("ucie_rx_pipe_delay"));
  _next_buf =
    new BufferState(local_router_config, this, "downstream_router_buffer");
  _rx_arbiter = new RoundRobinArbiter(this, "rx_vc_arb", _rx_vcs);
}

UCIeProtocol::~UCIeProtocol()
{
  delete _next_buf;
  delete _rx_arbiter;
}

void UCIeProtocol::ReceiveFlit(Flit * flit)
{
  _transport->ReceiveFlit(flit);
}

Credit * UCIeProtocol::PopTxCredit()
{
  return _transport->PopTxCredit();
}

void UCIeProtocol::EvaluateTx(bool fdi_pl_trdy)
{
  bool const fdi_can_accept = _TxFdiReady(fdi_pl_trdy);
  _transport->EvaluateTx(fdi_can_accept);
  _TxFdiEvaluate(fdi_can_accept);
}

void UCIeProtocol::EvaluateRx(UCIeFdiBeat const * rx_fdi_beat, bool cancel)
{
  _RxFdiEvaluate(rx_fdi_beat, cancel);
  UCIeFdiBeat const * const beat = _RxPipeEvaluate();
  _transport->EvaluateRx(beat);
}

void UCIeProtocol::UpdateTx()
{
  std::optional<UCIeFdiBeat> beat = _transport->UpdateTx();
  _TxFdiUpdate(std::move(beat));
}

void UCIeProtocol::UpdateRx()
{
  _RxPipeUpdate();
  _transport->UpdateRx();
}

//------------------------------------------------------------------------------
// TX FDI
//------------------------------------------------------------------------------

UCIeFdiBeat const * UCIeProtocol::TxFdiBeat() const
{
  if(_tx_pipe.empty()) {
    return _transport->TxBeat();
  } else {
    return _tx_pipe[_tx_pipe_ptr] ? &*_tx_pipe[_tx_pipe_ptr] : nullptr;
  }
}

bool UCIeProtocol::_TxFdiReady(bool fdi_pl_trdy) const
{
  return fdi_pl_trdy || (!_tx_pipe.empty() && !_tx_pipe[_tx_pipe_ptr]);
}

void UCIeProtocol::_TxFdiEvaluate(bool fdi_can_accept)
{
  _tx_fdi_advance = fdi_can_accept;
}

void UCIeProtocol::_TxFdiUpdate(std::optional<UCIeFdiBeat> beat)
{
  if(_tx_fdi_advance && !_tx_pipe.empty()) {
    _tx_pipe[_tx_pipe_ptr] = std::move(beat);
    _tx_pipe_ptr = (_tx_pipe_ptr + 1) % _tx_pipe.size();
  }
}

//------------------------------------------------------------------------------
// RX FDI
//------------------------------------------------------------------------------

void UCIeProtocol::_RxFdiEvaluate(UCIeFdiBeat const * input, bool cancel)
{
  _rx_fdi_beat.reset();

  if(_raw_mode) {
    assert(!cancel);
    if(input) {
      _rx_fdi_beat = *input;
    }
    return;
  }

  if(cancel) {
    _rx_fdi_slots = {};
  } else {
    _rx_fdi_beat = _rx_fdi_slots[1];
  }

  if(input) {
    _rx_fdi_slots[1] = std::move(_rx_fdi_slots[0]);
    _rx_fdi_slots[0] = *input;

    _rx_fdi_half_complete = !_rx_fdi_half_complete;
  } else if(!cancel) {
    if(_rx_fdi_half_complete) {
      _rx_fdi_slots[1] = std::move(_rx_fdi_slots[0]);
      _rx_fdi_slots[0].reset();
    } else {
      _rx_fdi_slots[1].reset();
    }
  }
}

//------------------------------------------------------------------------------
// RX Pipe
//------------------------------------------------------------------------------

UCIeFdiBeat const * UCIeProtocol::_RxPipeEvaluate()
{
  if(_rx_pipe.empty()) {
    return _rx_fdi_beat ? &*_rx_fdi_beat : nullptr;
  } else {
    return _rx_pipe[_rx_pipe_ptr] ? &*_rx_pipe[_rx_pipe_ptr] : nullptr;
  }
}

void UCIeProtocol::_RxPipeUpdate()
{
  if(!_rx_pipe.empty()) {
    _rx_pipe[_rx_pipe_ptr] = std::move(_rx_fdi_beat);
    _rx_pipe_ptr = (_rx_pipe_ptr + 1) % _rx_pipe.size();
  }
}

//------------------------------------------------------------------------------
// RX Output
//------------------------------------------------------------------------------

void UCIeProtocol::ProcessRxCredit(Credit const * credit)
{
  assert(credit);
  _next_buf->ProcessCredit(credit);
}

void UCIeProtocol::SetRxBufferMinLatency(int min_latency)
{
  assert(min_latency >= 0);
  _next_buf->SetMinLatency(min_latency);
}

int UCIeProtocol::_RxSelectVC()
{
  _rx_arbiter->Clear();
  for(int vc = 0; vc < _rx_vcs; ++vc) {
    Flit const * const flit = _transport->PeekRxFlit(vc);
    if(!flit || _next_buf->IsFullFor(vc)) {
      continue;
    }
    if(!flit->head || _next_buf->IsAvailableFor(vc)) {
      _rx_arbiter->AddRequest(vc, vc, 0);
    }
  }
  return _rx_arbiter->Arbitrate();
}

Flit * UCIeProtocol::PopRxFlit()
{
  int const vc = _RxSelectVC();
  if(vc < 0) {
    return nullptr;
  }

  Flit * const flit = _transport->PopRxFlit(vc);
  if(flit->head) {
    _next_buf->TakeBuffer(vc, flit->pid);
  }
  _next_buf->SendingFlit(flit);
  _rx_arbiter->UpdateState();
  return flit;
}

bool UCIeProtocol::Active() const
{
  if(_transport->Active()) return true;
  for(std::optional<UCIeFdiBeat> const & pending : _tx_pipe) {
    if(pending) return true;
  }
  for(std::optional<UCIeFdiBeat> const & pending : _rx_pipe) {
    if(pending) return true;
  }
  return _rx_fdi_slots[0] || _rx_fdi_slots[1];
}
