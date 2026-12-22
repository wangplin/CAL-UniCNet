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

#ifndef _INTERFACE_HPP_
#define _INTERFACE_HPP_

#include <ostream>

#include "channel.hpp"
#include "credit.hpp"
#include "flitchannel.hpp"
#include "timed_module.hpp"

typedef Channel<Credit> CreditChannel;

class Configuration;
class PhyChannel;

class Interface : public TimedModule {
public:
  Interface(Configuration const & config, Module * parent,
            string const & name, int id);
  virtual ~Interface() { }

  static Interface * NewInterface(Configuration const & config,
                                  Configuration const & local_router_config,
                                  Configuration const & remote_router_config,
                                  Module * parent, string const & name,
                                  int id);
  static int OutStanding();
  static void FreePools();

  int GetID() const { return _id; }
  bool Active() const { return _active; }

  virtual void ClearStats() {}
  virtual void UpdateOverallStats() {}
  virtual string StatsHeader() const { return ""; }
  virtual void DisplayOverallStats(ostream &) const {}

  virtual void AddInputChannel(FlitChannel * channel,
                               CreditChannel * credit);
  virtual void AddOutputChannel(FlitChannel * channel,
                                CreditChannel * credit);
  virtual void AddPhyInputChannel(PhyChannel * channel) = 0;
  virtual void AddPhyOutputChannel(PhyChannel * channel) = 0;

  virtual void ReadInputs() = 0;
  virtual void Evaluate();
  virtual void WriteOutputs() = 0;

protected:
  virtual void _InternalStep() = 0;

  int _id;
  bool _active;
  FlitChannel * _input_channel;
  CreditChannel * _input_credit;
  FlitChannel * _output_channel;
  CreditChannel * _output_credit;
};

#endif
