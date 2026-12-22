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

#include "boundary_router.hpp"

#include "globals.hpp"

BoundaryRouter::BoundaryRouter(Configuration const & config, Module * parent,
			       string const & name, int id, int inputs,
			       int outputs)
  : ChipletRouter(config, parent, name, id, inputs, outputs),
    _boundary_inputs(inputs, false), _boundary_outputs(outputs, false)
{
  _send_rate = config.GetFloat("send_rate");
  _receive_rate = config.GetFloat("receive_rate");
}

void BoundaryRouter::SetInputPortRate()
{
  _boundary_inputs[_input_channels.size() - 1] = true;
}

void BoundaryRouter::SetOutputPortRate()
{
  _boundary_outputs[_output_channels.size() - 1] = true;
}

void BoundaryRouter::ReadInputs()
{
  bool const have_flits = _ReceiveFlits();
  bool const have_credits = _ReceiveCredits();
  _active = _active || have_flits || have_credits;
}

void BoundaryRouter::WriteOutputs()
{
  _SendFlits();
  _SendCredits();
}

bool BoundaryRouter::_ReceiveFlits()
{
  _input_remainder += _receive_rate;
  int const receive_quota = int(_input_remainder);
  _input_remainder -= receive_quota;

  bool activity = false;
  for(int input = 0; input < _inputs; ++input) {
    int quota = _boundary_inputs[input] ? receive_quota : 1;

    Flit * f;
    while(quota-- > 0 && (f = _input_channels[input]->Receive())) {
#ifdef TRACK_FLOWS
      ++_received_flits[f->cl][input];
#endif

      if(f->watch) {
        *gWatchOut << GetSimTime() << " | " << FullName() << " | "
                   << "Received flit " << f->id
                   << " from channel at input " << input << "." << endl;
      }
      _in_queue_flits.insert(make_pair(input, f));
      activity = true;
    }
  }
  return activity;
}

void BoundaryRouter::_SendFlits()
{
  _output_remainder += _send_rate;
  int const send_quota = int(_output_remainder);
  _output_remainder -= send_quota;

  for(int output = 0; output < _outputs; ++output) {
    int quota = _boundary_outputs[output] ? send_quota : 1;

    while(quota-- > 0 && !_output_buffer[output].empty()) {
      Flit * const f = _output_buffer[output].front();
      _output_buffer[output].pop();

#ifdef TRACK_FLOWS
      ++_sent_flits[f->cl][output];
#endif

      if(f->watch) {
        *gWatchOut << GetSimTime() << " | " << FullName() << " | "
                   << "Sending flit " << f->id
                   << " to channel at output " << output << "." << endl;
      }
      if(gTrace) {
        cout << "Outport " << output << endl << "Stop Mark" << endl;
      }
      _output_channels[output]->Send(f);
    }
  }
}
