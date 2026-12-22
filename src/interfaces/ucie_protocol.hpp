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

#ifndef _UCIE_PROTOCOL_HPP_
#define _UCIE_PROTOCOL_HPP_

#include <array>
#include <memory>
#include <optional>
#include <vector>

#include "module.hpp"
#include "ucie_type.hpp"

class Configuration;
class Flit;
class BufferState;
class Credit;
class RoundRobinArbiter;
class UCIeTransport;

class UCIeProtocol : public Module {
public:

  UCIeProtocol(Configuration const & config,
               Configuration const & local_router_config,
               Configuration const & remote_router_config,
               Module * parent, string const & name);
  ~UCIeProtocol();

  void ReceiveFlit(Flit * flit);

  void EvaluateTx(bool fdi_pl_trdy);
  // cancel discards the preceding half-flit, not a simultaneous new beat.
  void EvaluateRx(UCIeFdiBeat const * rx_fdi_beat, bool cancel = false);
  void UpdateTx();
  void UpdateRx();

  UCIeFdiBeat const * TxFdiBeat() const;
  void SetRxBufferMinLatency(int min_latency);
  void ProcessRxCredit(Credit const * credit);

  Credit * PopTxCredit();
  Flit * PopRxFlit();
  bool Active() const;

private:

  std::unique_ptr<UCIeTransport> _transport;
  bool _raw_mode;
  int _rx_vcs;

  // TX FDI
  vector<std::optional<UCIeFdiBeat>> _tx_pipe;
  int _tx_pipe_ptr = 0;
  bool _tx_fdi_advance = false;

  // RX FDI
  bool _rx_fdi_half_complete = true;
  std::array<std::optional<UCIeFdiBeat>, 2> _rx_fdi_slots;
  std::optional<UCIeFdiBeat> _rx_fdi_beat;

  // RX Pipe
  vector<std::optional<UCIeFdiBeat>> _rx_pipe;
  int _rx_pipe_ptr = 0;

  // RX Output
  RoundRobinArbiter * _rx_arbiter;
  BufferState * _next_buf;

  bool _TxFdiReady(bool fdi_pl_trdy) const;
  void _TxFdiEvaluate(bool fdi_can_accept);
  void _TxFdiUpdate(std::optional<UCIeFdiBeat> beat);

  void _RxFdiEvaluate(UCIeFdiBeat const * input, bool cancel);

  UCIeFdiBeat const * _RxPipeEvaluate();
  void _RxPipeUpdate();

  int _RxSelectVC();
};

#endif
