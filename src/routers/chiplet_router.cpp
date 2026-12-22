// $Id$

/*
 Copyright (c) 2026 Sun Yat-sen University
 Copyright (c) 2007-2015, Trustees of The Leland Stanford Junior University
 All rights reserved.

 Redistribution and use in source and binary forms, with or without
 modification, are permitted provided that the following conditions are met:

 Redistributions of source code must retain the above copyright notice, this
 list of conditions and the following disclaimer.
 Redistributions in binary form must reproduce the above copyright notice, this
 list of conditions and the following disclaimer in the documentation and/or
 other materials provided with the distribution.

 THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR
 ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
 ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#include "chiplet_router.hpp"

#include <algorithm>
#include <cassert>
#include <iostream>
#include <sstream>

#include "allocator.hpp"
#include "buffer_state.hpp"
#include "globals.hpp"
#include "outputset.hpp"
#include "routefunc.hpp"

ChipletRouter::ChipletRouter(Configuration const & config, Module * parent,
                             string const & name, int id, int inputs, int outputs)
  : IQRouter(config, parent, name, id, inputs, outputs),
    _chiplet_id(-1), _rf_chiplet(0),
    _vc_alloc_type(config.GetStr("vc_allocator"))
{
  assert(config.GetInt("noq") <= 0);

  string routing = config.GetStr("routing_function_chiplet");
  if(!routing.empty()) {
    routing += "_" + config.GetStr("topology");
    auto const rf = gChipletRoutingFunctionMap.find(routing);
    if(rf == gChipletRoutingFunctionMap.end()) {
      Error("Invalid chiplet-level routing function: " + routing);
    }
    _rf_chiplet = rf->second;
  }
}

void ChipletRouter::Route(Flit const * flit, int in_channel,
                          OutputSet * outputs, bool inject) const
{
  _rf(this, flit, in_channel, outputs, inject);
}

void ChipletRouter::ConfigureOutput(int output,
                                    Configuration const & downstream_config)
{
  assert(output >= 0 && output < int(_output_channels.size()));

  int const old_vcs = _OutputVCs(output);
  ostringstream name;
  name << "next_vc_o" << output;

  _RemoveChild(_next_buf[output]);
  delete _next_buf[output];
  _next_buf[output] = new BufferState(downstream_config, this, name.str());

  int const vc_alloc_delay = downstream_config.GetInt("vc_alloc_delay");
  int const sw_alloc_delay = downstream_config.GetInt("sw_alloc_delay");
  int const alloc_delay = downstream_config.GetInt("speculative") ?
    max(vc_alloc_delay, sw_alloc_delay) : vc_alloc_delay + sw_alloc_delay;

  int const min_latency = 1 + _crossbar_delay +
    _output_channels[output]->GetLatency() +
    downstream_config.GetInt("routing_delay") + alloc_delay +
    _output_credits[output]->GetLatency() + _credit_delay;
  _next_buf[output]->SetMinLatency(min_latency);

  if(_OutputVCs(output) != old_vcs) {
    _output_vc_offset.resize(_outputs + 1, 0);
    for(int port = 0; port < _outputs; ++port) {
      _output_vc_offset[port + 1] =
        _output_vc_offset[port] + _OutputVCs(port);
    }

    _decoded_output_vc.resize(_output_vc_offset.back());
    for(int port = 0; port < _outputs; ++port) {
      for(int vc = 0; vc < _OutputVCs(port); ++vc) {
        int const encoded = _output_vc_offset[port] + vc;
        _decoded_output_vc[encoded] = make_pair(port, vc);
      }
    }

    if(_vc_allocator) {
      _RemoveChild(_vc_allocator);
      delete _vc_allocator;
      _vc_allocator = Allocator::NewAllocator(
        this, "vc_allocator", _vc_alloc_type, _vcs*_inputs,
        _output_vc_offset.back());

      assert(_vc_allocator);
    }
  }

#ifdef TRACK_FLOWS
  _outstanding_classes[output].resize(_OutputVCs(output));
#endif
}

void ChipletRouter::ReadInputs()
{
  bool const have_flits = _ReceiveFlits();
  bool const have_credits = _ReceiveCredits();
  _active = _active || have_flits || have_credits;
}

void ChipletRouter::WriteOutputs()
{
  _SendFlits();
  _SendCredits();
}

bool ChipletRouter::_ReceiveCredits()
{
  bool activity = false;
  for(int output = 0; output < _outputs; ++output) {
    Credit * c;
    while((c = _output_credits[output]->Receive())) {
      _proc_credits.push_back(make_pair(GetSimTime() + _credit_delay,
					make_pair(c, output)));
      activity = true;
    }
  }
  return activity;
}

void ChipletRouter::_SendCredits()
{
  for(int input = 0; input < _inputs; ++input) {
    while(!_credit_buffer[input].empty()) {
      Credit * const c = _credit_buffer[input].front();
      assert(c);
      _credit_buffer[input].pop();
      _input_credits[input]->Send(c);
    }
  }
}

void ChipletRouter::_UpdateLookahead(Flit * f, int, int, int output)
{
  const FlitChannel * channel = _output_channels[output];
  const Router * router = channel->GetSink();
  int in_channel = channel->GetSinkPort();
  if(!router) {
    router = channel->GetRemoteRouterSink();
    in_channel = channel->GetRemoteRouterSinkPort();
  }

  f->la_route_set.Clear();
  if(router) {
    if(f->watch) {
      *gWatchOut << GetSimTime() << " | " << FullName() << " | "
        << "Updating lookahead routing information for flit " << f->id
        << "." << endl;
    }
    ChipletRouter const * const downstream =
      static_cast<ChipletRouter const *>(router);
    if(downstream->UsesLookaheadRouting()) {
      downstream->Route(f, in_channel, &f->la_route_set, false);
    }
  }
}

int ChipletRouter::_EncodeOutputVC(int output, int vc) const
{
  return _output_vc_offset.empty() ? IQRouter::_EncodeOutputVC(output, vc) :
    _output_vc_offset[output] + vc;
}

void ChipletRouter::_DecodeOutputVC(
  int output_and_vc, int & output, int & vc) const
{
  if(_decoded_output_vc.empty()) {
    IQRouter::_DecodeOutputVC(output_and_vc, output, vc);
  } else {
    output = _decoded_output_vc[output_and_vc].first;
    vc = _decoded_output_vc[output_and_vc].second;
  }
}

vector<int> ChipletRouter::UsedCredits() const
{
  if(_output_vc_offset.empty()) return IQRouter::UsedCredits();

  vector<int> result(_output_vc_offset.back());
  for(int output = 0; output < _outputs; ++output) {
    for(int vc = 0; vc < _OutputVCs(output); ++vc) {
      result[_output_vc_offset[output] + vc] =
	_next_buf[output]->OccupancyFor(vc);
    }
  }
  return result;
}

vector<int> ChipletRouter::FreeCredits() const
{
  if(_output_vc_offset.empty()) return IQRouter::FreeCredits();

  vector<int> result(_output_vc_offset.back());
  for(int output = 0; output < _outputs; ++output) {
    for(int vc = 0; vc < _OutputVCs(output); ++vc) {
      result[_output_vc_offset[output] + vc] =
	_next_buf[output]->AvailableFor(vc);
    }
  }
  return result;
}

vector<int> ChipletRouter::MaxCredits() const
{
  if(_output_vc_offset.empty()) return IQRouter::MaxCredits();

  vector<int> result(_output_vc_offset.back());
  for(int output = 0; output < _outputs; ++output) {
    for(int vc = 0; vc < _OutputVCs(output); ++vc) {
      result[_output_vc_offset[output] + vc] =
	_next_buf[output]->LimitFor(vc);
    }
  }
  return result;
}
