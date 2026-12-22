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

// $Id$

#ifndef _CHIPLETTRAFFICMANAGER_HPP_
#define _CHIPLETTRAFFICMANAGER_HPP_

#include <cstdint>

#include "trafficmanager.hpp"

class ChipletNetwork;

class ChipletTrafficManager : public TrafficManager {
  struct PhyStats {
    uint64_t beats = 0;
    uint64_t bits = 0;
    uint64_t bit_errors = 0;
    uint64_t errored_beats = 0;
  };

  vector<vector<PhyStats> > _overall_phy_stats;

  void _DisplayPhyStats(ostream & os, int subnet) const;
  void _DisplayInterfaceStats(ostream & os, int subnet) const;

protected:
  int _packet_bytes;

  vector<map<int, int> > _total_in_flight_packets; // Packet ID -> creation time.
  vector<set<int> > _measured_in_flight_packets;

  ChipletNetwork * _ChipletNetwork(int subnet) const;

  void _GeneratePacket(int source, int stype, int cl, int time) override;
  void _RF(Router const * router,
           Flit const * flit, int in_channel,
           OutputSet * outputs, bool inject) const override;
  bool _LookaheadRouting(int source) const override;

  void _RetireInFlight(Flit const * f) override;
  size_t _InFlightCount(int cl, bool measured = false) const override;
  bool _TrafficOutstanding() const override;

  void _AccumulateInFlightLatency(int cl, double & latency,
                                 double & count) const override;
  void _ClearStats() override;
  void _UpdateOverallStats() override;
  void _DisplayRemaining(ostream & os = cout) const override;

public:
  ChipletTrafficManager(Configuration const & config,
                        vector<Network *> const & net);
  ~ChipletTrafficManager() override;

  void DisplayStats(ostream & os = cout) const override;
  void DisplayOverallStats(ostream & os = cout) const override;
};

#endif
