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

#ifndef _UCIE_PHY_HPP_
#define _UCIE_PHY_HPP_

#include <optional>
#include <vector>

#include "module.hpp"
#include "ucie_phy_beat.hpp"

class Configuration;

class UCIePhy : public Module {
public:

  UCIePhy(Configuration const & config, Module * parent,
          string const & name);
  ~UCIePhy();

  void EvaluateTx(UCIeRdiBeat const * tx_rdi_beat);
  void EvaluateRx();
  void UpdateTx();
  void UpdateRx();

  bool RdiPlTrdy() const;
  UCIeRdiBeat const * RxRdiBeat() const;

  UCIePhyBeat * PopTxBeat();
  void AcceptRxBeat(UCIePhyBeat * beat);
  bool Active() const;

private:

  int _bytes_per_cycle;

  // TX Serializer
  UCIePhyBeat * _tx_input_beat = nullptr;
  int _tx_bytes_remaining = 0;
  int _tx_service_bytes = 0;

  // TX Pipe
  std::vector<UCIePhyBeat *> _tx_pipe;
  int _tx_pipe_ptr = 0;
  UCIePhyBeat * _tx_output_beat = nullptr;

  // RX Pipe
  std::vector<UCIePhyBeat *> _rx_pipe;
  int _rx_pipe_ptr = 0;
  UCIePhyBeat * _rx_input_beat = nullptr;

  // RX Deserializer
  UCIePhyBeat * _rx_deserial_input = nullptr;
  UCIePhyBeat * _rx_deserial_beat = nullptr;
  int _rx_bytes_remaining = 0;
  int _rx_service_bytes = 0;
  std::optional<UCIeRdiBeat> _rx_rdi_beat;

  void _TxSerializerEvaluate(UCIeRdiBeat const * tx_rdi_beat);
  UCIePhyBeat * _TxSerializerUpdate();

  void _TxPipeUpdate(UCIePhyBeat * tx_phy_beat);

  UCIePhyBeat * _RxPipeEvaluate();
  void _RxPipeUpdate();

  void _RxDeserializerEvaluate(UCIePhyBeat * received_beat);
  void _RxDeserializerUpdate();
};

#endif
