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

#include "interface.hpp"

#include <cassert>

#include "config_utils.hpp"
#include "ucie_interface.hpp"
#include "ucie_phy_beat.hpp"

Interface::Interface(Configuration const &, Module * parent,
                     string const & name, int id)
  : TimedModule(parent, name), _id(id), _active(false),
    _input_channel(nullptr), _input_credit(nullptr),
    _output_channel(nullptr), _output_credit(nullptr)
{
}

Interface * Interface::NewInterface(Configuration const & config,
                                    Configuration const & local_router_config,
                                    Configuration const & remote_router_config,
                                    Module * parent, string const & name,
                                    int id)
{
  string const interface = config.GetStr("interface");
  if(interface == "ucie") {
    return new UCIeInterface(config, local_router_config,
                             remote_router_config, parent, name, id);
  }
  config.ParseError("Unknown interface: " + interface);
  return nullptr;
}

int Interface::OutStanding()
{
  return UCIePhyBeat::OutStanding();
}

void Interface::FreePools()
{
  UCIePhyBeat::FreeAll();
}

void Interface::AddInputChannel(FlitChannel * channel,
                                CreditChannel * credit)
{
  assert(channel && credit && !_input_channel && !_input_credit);
  _input_channel = channel;
  _input_credit = credit;
}

void Interface::AddOutputChannel(FlitChannel * channel,
                                 CreditChannel * credit)
{
  assert(channel && credit && !_output_channel && !_output_credit);
  _output_channel = channel;
  _output_credit = credit;
}

void Interface::Evaluate()
{
  _InternalStep();
}
