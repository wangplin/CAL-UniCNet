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

#ifndef _UCIE_INTERFACE_HPP_
#define _UCIE_INTERFACE_HPP_

#include <deque>
#include <queue>

#include "interface.hpp"
#include "phy_channel.hpp"
#include "ucie_adapter.hpp"
#include "ucie_phy.hpp"
#include "ucie_phy_beat.hpp"
#include "ucie_protocol.hpp"

class Configuration;

class UCIeInterface : public Interface {
public:
  UCIeInterface(Configuration const & config,
                Configuration const & local_router_config,
                Configuration const & remote_router_config,
                Module * parent, string const & name, int id);
  ~UCIeInterface();

  void AddOutputChannel(FlitChannel * channel,
                        CreditChannel * credit) override;
  void AddPhyInputChannel(PhyChannel * channel) override;
  void AddPhyOutputChannel(PhyChannel * channel) override;

  void ReadInputs() override;
  void WriteOutputs() override;

  void ClearStats() override { _adapter.ClearStats(); }
  void UpdateOverallStats() override;
  string StatsHeader() const override { return "UCIe Adapter"; }
  void DisplayOverallStats(ostream & os) const override;

  uint64_t GetCrcMismatches() const {
    return _adapter.GetCrcMismatches();
  }
  uint64_t GetNakFrames() const { return _adapter.GetNakFrames(); }
  uint64_t GetReplayEpisodes() const {
    return _adapter.GetReplayEpisodes();
  }

protected:
  void _InternalStep() override;

private:
  UCIeProtocol _protocol;
  UCIeAdapter _adapter;
  UCIePhy _phy;
  int _router_latency;
  uint64_t _overall_crc_mismatches = 0;
  uint64_t _overall_nak_frames = 0;
  uint64_t _overall_replay_episodes = 0;
  PhyChannel * _phy_input_channel;
  PhyChannel * _phy_output_channel;
  UCIePhyBeat * _rx_phy_beat;

  deque<Flit *> _tx_flits;
  deque<Credit *> _rx_credits;
  queue<Credit *> _tx_credits;
  Flit * _rx_flit = nullptr;
  UCIePhyBeat * _tx_phy_beat = nullptr;
  bool _ReceiveFlits();
  bool _ReceiveCredits();
  bool _ReceivePhyBeat();
  void _SendFlits();
  void _SendCredits();
  void _SendPhyBeat();
  void _InputQueuing();
  void _OutputQueuing();
};

#endif
