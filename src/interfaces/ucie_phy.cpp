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

#include "ucie_phy.hpp"

#include <algorithm>
#include <cassert>
#include <initializer_list>
#include <utility>

#include "config_utils.hpp"
#include "misc_utils.hpp"

UCIePhy::UCIePhy(Configuration const & config, Module * parent,
                 string const & name)
  : Module(parent, name)
{
  int const nominal_lanes = config.GetInt("ucie_nominal_lanes");
  int const active_lanes = config.GetInt("ucie_active_lanes");
  int const data_rate = config.GetInt("ucie_data_rate");

  std::initializer_list<std::pair<int, int>> const lane_modes = {
    {8, 8}, {8, 4}, {16, 16}, {16, 8}, {32, 32}, {64, 64}, {64, 32}};
  if(std::find(lane_modes.begin(), lane_modes.end(),
               std::make_pair(nominal_lanes, active_lanes)) == lane_modes.end()) {
    Error("Invalid UCIe nominal_lanes/active_lanes operating point.");
  }

  std::initializer_list<int> const data_rates = {4, 8, 12, 16, 24, 32};
  if(std::find(data_rates.begin(), data_rates.end(), data_rate) == data_rates.end()) {
    Error("ucie_data_rate must be 4, 8, 12, 16, 24, or 32 GT/s.");
  }

  _bytes_per_cycle = ucie_link_bytes_per_cycle(active_lanes, data_rate);

  int const tx_latency = config.GetInt("ucie_phy_tx_latency");
  int const rx_latency = config.GetInt("ucie_phy_rx_latency");
  if(tx_latency < 0 || rx_latency < 0) {
    Error("UCIe PHY path delays must be nonnegative.");
  }
  _tx_pipe.resize(tx_latency, nullptr);
  _rx_pipe.resize(rx_latency, nullptr);
}

UCIePhy::~UCIePhy()
{
  if(_tx_input_beat) _tx_input_beat->Free();
  if(_tx_output_beat) _tx_output_beat->Free();
  if(_rx_input_beat) _rx_input_beat->Free();
  if(_rx_deserial_beat) _rx_deserial_beat->Free();
  for(UCIePhyBeat * beat : _tx_pipe) {
    if(beat) beat->Free();
  }
  for(UCIePhyBeat * beat : _rx_pipe) {
    if(beat) beat->Free();
  }
}

void UCIePhy::EvaluateTx(UCIeRdiBeat const * tx_rdi_beat)
{
  _TxSerializerEvaluate(tx_rdi_beat);
}

void UCIePhy::UpdateTx()
{
  UCIePhyBeat * const tx_phy_beat = _TxSerializerUpdate();
  _TxPipeUpdate(tx_phy_beat);
}

void UCIePhy::EvaluateRx()
{
  UCIePhyBeat * const received_beat = _RxPipeEvaluate();
  _RxDeserializerEvaluate(received_beat);
}

void UCIePhy::UpdateRx()
{
  _RxPipeUpdate();
  _RxDeserializerUpdate();
}

bool UCIePhy::RdiPlTrdy() const
{
  return _tx_bytes_remaining <= _bytes_per_cycle;
}

//------------------------------------------------------------------------------
// TX Serializer
//------------------------------------------------------------------------------

void UCIePhy::_TxSerializerEvaluate(
  UCIeRdiBeat const * tx_rdi_beat)
{
  assert(!_tx_output_beat);
  assert(!_tx_input_beat);
  bool const rdi_pl_trdy = RdiPlTrdy();

  _tx_service_bytes = std::min(_tx_bytes_remaining, _bytes_per_cycle);

  if(tx_rdi_beat && rdi_pl_trdy) {
    _tx_input_beat = UCIePhyBeat::New();
    _tx_input_beat->beat = *tx_rdi_beat;
    _tx_service_bytes = _bytes_per_cycle;
  }
}

UCIePhyBeat * UCIePhy::_TxSerializerUpdate()
{
  if(_tx_input_beat) {
    _tx_bytes_remaining += UCIeRdiBeat::Bytes;
  }

  _tx_bytes_remaining -= _tx_service_bytes;
  assert(_tx_bytes_remaining >= 0 &&
         _tx_bytes_remaining <= UCIeRdiBeat::Bytes);

  return std::exchange(_tx_input_beat, nullptr);
}

//------------------------------------------------------------------------------
// TX Pipe
//------------------------------------------------------------------------------

void UCIePhy::_TxPipeUpdate(UCIePhyBeat * tx_phy_beat)
{
  if(_tx_pipe.empty()) {
    _tx_output_beat = tx_phy_beat;
  } else {
    _tx_output_beat = _tx_pipe[_tx_pipe_ptr];
    _tx_pipe[_tx_pipe_ptr] = tx_phy_beat;
    _tx_pipe_ptr = (_tx_pipe_ptr + 1) % _tx_pipe.size();
  }
}

UCIePhyBeat * UCIePhy::PopTxBeat()
{
  UCIePhyBeat * const beat = _tx_output_beat;
  _tx_output_beat = nullptr;
  return beat;
}

//------------------------------------------------------------------------------
// RX Pipe
//------------------------------------------------------------------------------

void UCIePhy::AcceptRxBeat(UCIePhyBeat * beat)
{
  assert(beat);
  if(_rx_input_beat) {
    Error("UCIe RX PHY input overflow.");
  }
  _rx_input_beat = beat;
}

UCIePhyBeat * UCIePhy::_RxPipeEvaluate()
{
  return _rx_pipe.empty() ?
    _rx_input_beat : _rx_pipe[_rx_pipe_ptr];
}

void UCIePhy::_RxPipeUpdate()
{
  if(!_rx_pipe.empty()) {
    _rx_pipe[_rx_pipe_ptr] = _rx_input_beat;
    _rx_pipe_ptr = (_rx_pipe_ptr + 1) % _rx_pipe.size();
  }
  _rx_input_beat = nullptr;
}

//------------------------------------------------------------------------------
// RX Deserializer
//------------------------------------------------------------------------------

void UCIePhy::_RxDeserializerEvaluate(UCIePhyBeat * received_beat)
{
  _rx_deserial_input = received_beat;
  _rx_service_bytes = std::min(_rx_bytes_remaining, _bytes_per_cycle);

  UCIePhyBeat const * completed_beat = nullptr;
  if(_rx_deserial_beat && _rx_service_bytes == _rx_bytes_remaining) {
    completed_beat = _rx_deserial_beat;
  }

  if(received_beat) {
    assert(_rx_service_bytes == _rx_bytes_remaining);
    int const available_bytes = _bytes_per_cycle - _rx_service_bytes;
    _rx_service_bytes = _bytes_per_cycle;
    if(available_bytes == UCIeRdiBeat::Bytes) {
      assert(!completed_beat);
      completed_beat = received_beat;
    }
  }

  if(completed_beat) {
    _rx_rdi_beat = completed_beat->beat;
  }
}

void UCIePhy::_RxDeserializerUpdate()
{
  if(_rx_deserial_beat && _rx_bytes_remaining <= _rx_service_bytes) {
    _rx_deserial_beat->Free();
    _rx_deserial_beat = nullptr;
  }

  if(_rx_deserial_input) {
    _rx_deserial_beat = _rx_deserial_input;
    _rx_bytes_remaining += UCIeRdiBeat::Bytes;
  }

  _rx_bytes_remaining -= _rx_service_bytes;
  assert(_rx_bytes_remaining >= 0 &&
         _rx_bytes_remaining <= UCIeRdiBeat::Bytes);
  if(_rx_deserial_beat && _rx_bytes_remaining == 0) {
    _rx_deserial_beat->Free();
    _rx_deserial_beat = nullptr;
  }
  _rx_deserial_input = nullptr;
  _rx_rdi_beat.reset();
}

UCIeRdiBeat const * UCIePhy::RxRdiBeat() const
{
  return _rx_rdi_beat ? &*_rx_rdi_beat : nullptr;
}

//------------------------------------------------------------------------------
// Activity
//------------------------------------------------------------------------------

bool UCIePhy::Active() const
{
  // TX
  if(_tx_input_beat || _tx_bytes_remaining || _tx_output_beat) {
    return true;
  }
  for(UCIePhyBeat const * pending : _tx_pipe) {
    if(pending) return true;
  }
  // RX
  for(UCIePhyBeat const * pending : _rx_pipe) {
    if(pending) return true;
  }
  return _rx_input_beat || _rx_deserial_beat || _rx_rdi_beat;
}
