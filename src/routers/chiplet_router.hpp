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

#ifndef _CHIPLET_ROUTER_HPP_
#define _CHIPLET_ROUTER_HPP_

#include "iq_router.hpp"

class ChipletRouter : public IQRouter {
  int _chiplet_id;
  tChipletRoutingFunction _rf_chiplet;
  string _vc_alloc_type;
  vector<int> _output_vc_offset;
  vector<pair<int, int> > _decoded_output_vc;

  void _UpdateLookahead(Flit * f, int input, int vc, int output) override;

  int _EncodeOutputVC(int output, int vc) const override;
  void _DecodeOutputVC(int output_and_vc, int & output, int & vc) const override;

protected:
  bool _ReceiveCredits();
  void _SendCredits();

public:
  ChipletRouter(Configuration const & config, Module * parent,
		string const & name, int id, int inputs, int outputs);

  int GetChipletID() const { return _chiplet_id; }
  void SetChipletID(int chiplet) { _chiplet_id = chiplet; }
  int NumVCs() const { return _vcs; }

  void ReadInputs() override;
  void WriteOutputs() override;

  void Route(Flit const * flit, int in_channel, OutputSet * outputs,
             bool inject) const;
  tChipletRoutingFunction GetChipletRF() const { return _rf_chiplet; }
  bool UsesLookaheadRouting() const { return _routing_delay == 0; }
  // Integration only, before simulation starts.
  void ConfigureOutput(int output,
                       Configuration const & downstream_config);
  vector<int> UsedCredits() const override;
  vector<int> FreeCredits() const override;
  vector<int> MaxCredits() const override;
};

#endif
