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

#ifndef _PACKET_TRANSPORT_HPP_
#define _PACKET_TRANSPORT_HPP_

#include <deque>
#include <queue>
#include <vector>

#include "ucie_transport.hpp"

class PacketTransport : public UCIeTransport {
public:
  PacketTransport(Configuration const & config,
                     Configuration const & local_router_config,
                     Configuration const & remote_router_config,
                     Module * parent);
  ~PacketTransport() override;

  void ReceiveFlit(Flit * flit) override;
  Credit * PopTxCredit() override;
  void EvaluateTx(bool ready) override;
  std::optional<UCIeFdiBeat> UpdateTx() override;
  UCIeFdiBeat const * TxBeat() const override;
  void EvaluateRx(UCIeFdiBeat const * beat) override;
  void UpdateRx() override;
  Flit const * PeekRxFlit(int vc) const override;
  Flit * PopRxFlit(int vc) override;
  bool Active() const override;

private:
  enum { MaxPackets = 2 };

  struct TxPackerContext {
    int pid = -1;
    int vc = -1;
    int packet_bytes = 0;
    int packet_offset = 0;
    int flit_offset = 0;
    std::shared_ptr<Flit const> source;
  };

  struct RxUnpackerContext {
    int pid = -1;
    int vc = -1;
    int packet_bytes = 0;
    int packet_offset = 0;
    int flit_bytes = 0;
    std::shared_ptr<Flit const> source;
  };

  int _format;
  bool _raw_mode;
  int _tx_vcs;
  int _rx_vcs;
  int _tx_fifo_size;
  int _rx_fifo_size;
  int _router_channel_bytes;

  // TX Packer
  vector<deque<Flit *> > _tx_buffers;
  int _tx_packer_beat_index = 0;
  TxPackerContext _tx_packer_context;
  std::optional<UCIeFdiBeat> _tx_packer_beat;
  vector<int> _tx_consume_flits;
  queue<Credit *> _tx_credits;
  int _tx_vc_rr_offset = 0;

  // RX Unpacker
  vector<Flit *> _rx_unpacker_flits;
  RxUnpackerContext _rx_unpacker_context;

  // RX Output
  vector<deque<Flit *> > _rx_buffers;
  int _rx_occupancy = 0;

  static int _ValidBytes(Flit const * flit);
  bool _IsPackAvailable(int vc, int index, int space) const;
  int _TxSelectVC(int space, int & offset);
  Flit * _CreateRxFlit() const;
};

#endif
