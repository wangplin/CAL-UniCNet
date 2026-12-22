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

#include "ucie_interface.hpp"

#include <algorithm>
#include <cassert>

#include "config_utils.hpp"

UCIeInterface::UCIeInterface(Configuration const & config,
                             Configuration const & local_router_config,
                             Configuration const & remote_router_config,
                             Module * parent, string const & name,
                             int id)
  : Interface(config, parent, name, id),
    _protocol(config, local_router_config, remote_router_config, this, "protocol"),
    _adapter(config, this, "adapter"),
    _phy(config, this, "phy"),
    _phy_input_channel(nullptr), _phy_output_channel(nullptr), _rx_phy_beat(nullptr)
{
  int const vc_alloc_delay = local_router_config.GetInt("vc_alloc_delay");
  int const sw_alloc_delay = local_router_config.GetInt("sw_alloc_delay");
  int const alloc_delay = local_router_config.GetInt("speculative") ?
    max(vc_alloc_delay, sw_alloc_delay) :
    (vc_alloc_delay + sw_alloc_delay);
  _router_latency =
    local_router_config.GetInt("routing_delay") + alloc_delay;

  _active = _adapter.Active();
}

UCIeInterface::~UCIeInterface()
{
  while(!_tx_flits.empty()) {
    _tx_flits.front()->Free();
    _tx_flits.pop_front();
  }
  while(!_rx_credits.empty()) {
    _rx_credits.front()->Free();
    _rx_credits.pop_front();
  }
  while(!_tx_credits.empty()) {
    _tx_credits.front()->Free();
    _tx_credits.pop();
  }
  if(_rx_flit) _rx_flit->Free();
  if(_tx_phy_beat) _tx_phy_beat->Free();
  if(_rx_phy_beat) {
    _rx_phy_beat->Free();
  }
}

void UCIeInterface::AddOutputChannel(FlitChannel * channel,
                                     CreditChannel * credit)
{
  Interface::AddOutputChannel(channel, credit);
  int const min_latency = 1 + channel->GetLatency() +
    _router_latency + credit->GetLatency();
  _protocol.SetRxBufferMinLatency(min_latency);
}

void UCIeInterface::AddPhyInputChannel(PhyChannel * channel)
{
  assert(!_phy_input_channel);
  assert(channel);
  _phy_input_channel = channel;
}

void UCIeInterface::AddPhyOutputChannel(PhyChannel * channel)
{
  assert(!_phy_output_channel);
  assert(channel);
  _phy_output_channel = channel;
}

void UCIeInterface::ReadInputs()
{
  bool const have_flits = _ReceiveFlits();
  bool const have_credits = _ReceiveCredits();
  bool const have_phy_beat = _ReceivePhyBeat();
  _active = _active || have_flits || have_credits || have_phy_beat;
}

void UCIeInterface::_InternalStep()
{
  if(!_active) {
    return;
  }

  _InputQueuing();

  // TX: Protocol -> Adapter -> PHY.
  bool const rdi_pl_trdy = _phy.RdiPlTrdy();
  _protocol.EvaluateTx(_adapter.FdiPlTrdy(rdi_pl_trdy));

  UCIeFdiBeat const * const tx_fdi_beat = _protocol.TxFdiBeat();
  _adapter.EvaluateTx(tx_fdi_beat, rdi_pl_trdy);

  UCIeRdiBeat const * const tx_rdi_beat = _adapter.TxRdiBeat();
  _phy.EvaluateTx(tx_rdi_beat);

  // RX: PHY -> Adapter -> Protocol.
  _phy.EvaluateRx();

  UCIeRdiBeat const * const rx_rdi_beat = _phy.RxRdiBeat();
  _adapter.EvaluateRx(rx_rdi_beat);

  UCIeFdiBeat const * const rx_fdi_beat = _adapter.RxFdiBeat();
  _protocol.EvaluateRx(rx_fdi_beat, _adapter.FdiPlFlitCancel());

  _protocol.UpdateTx();
  _adapter.UpdateTx();
  _phy.UpdateTx();

  _phy.UpdateRx();
  _adapter.UpdateRx();
  _protocol.UpdateRx();

  _OutputQueuing();

  _active = _protocol.Active() || _adapter.Active() || _phy.Active() ||
    _rx_flit || _tx_phy_beat || !_tx_credits.empty();
}

void UCIeInterface::WriteOutputs()
{
  _SendPhyBeat();
  _SendFlits();
  _SendCredits();
}

void UCIeInterface::UpdateOverallStats()
{
  _overall_crc_mismatches += _adapter.GetCrcMismatches();
  _overall_nak_frames += _adapter.GetNakFrames();
  _overall_replay_episodes += _adapter.GetReplayEpisodes();
}

void UCIeInterface::DisplayOverallStats(ostream & os) const
{
  os << "ucie_adapter " << _id
     << ": crc_mismatches = " << _overall_crc_mismatches
     << ", nak_frames = " << _overall_nak_frames
     << ", replay_episodes = " << _overall_replay_episodes
     << endl;
}

bool UCIeInterface::_ReceiveFlits()
{
  bool activity = false;
  Flit * flit;
  while((flit = _input_channel->Receive())) {
    _tx_flits.push_back(flit);
    activity = true;
  }
  return activity;
}

bool UCIeInterface::_ReceiveCredits()
{
  bool activity = false;
  Credit * credit;
  while((credit = _output_credit->Receive())) {
    _rx_credits.push_back(credit);
    activity = true;
  }
  return activity;
}

bool UCIeInterface::_ReceivePhyBeat()
{
  assert(_phy_input_channel);
  assert(!_rx_phy_beat);
  bool activity = false;
  PhyBeat * beat;
  while((beat = _phy_input_channel->Receive())) {
    if(activity) {
      beat->Free();
      Error("UCIe PHY received more than one beat in a cycle.");
    }
    _rx_phy_beat = static_cast<UCIePhyBeat *>(beat);
    activity = true;
  }
  return activity;
}

void UCIeInterface::_InputQueuing()
{
  while(!_tx_flits.empty()) {
    Flit * const flit = _tx_flits.front();
    _tx_flits.pop_front();
    _protocol.ReceiveFlit(flit);
  }
  if(_rx_phy_beat) {
    _phy.AcceptRxBeat(_rx_phy_beat);
    _rx_phy_beat = nullptr;
  }

  while(!_rx_credits.empty()) {
    Credit * const credit = _rx_credits.front();
    _rx_credits.pop_front();
    _protocol.ProcessRxCredit(credit);
    credit->Free();
  }
}

void UCIeInterface::_OutputQueuing()
{
  Credit * credit;
  while((credit = _protocol.PopTxCredit())) {
    _tx_credits.push(credit);
  }

  if(!_rx_flit) _rx_flit = _protocol.PopRxFlit();
  if(!_tx_phy_beat) _tx_phy_beat = _phy.PopTxBeat();
}

void UCIeInterface::_SendPhyBeat()
{
  if(_tx_phy_beat) {
    _phy_output_channel->Send(_tx_phy_beat);
    _tx_phy_beat = nullptr;
  }
}

void UCIeInterface::_SendFlits()
{
  if(_rx_flit) {
    _output_channel->Send(_rx_flit);
    _rx_flit = nullptr;
  }
}

void UCIeInterface::_SendCredits()
{
  while(!_tx_credits.empty()) {
    _input_credit->Send(_tx_credits.front());
    _tx_credits.pop();
  }
}
