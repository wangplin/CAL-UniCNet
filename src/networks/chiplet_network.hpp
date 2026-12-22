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

#ifndef _CHIPLET_NETWORK_HPP_
#define _CHIPLET_NETWORK_HPP_

#include <map>
#include <string>
#include <utility>
#include <vector>

#include "booksim_config.hpp"
#include "flit.hpp"
#include "network.hpp"
#include "routefunc.hpp"

class Interface;
class PhyChannel;

class ChipletNetwork : public Network {
public:
  ChipletNetwork(Configuration const & config, string const & name);
  ~ChipletNetwork();

  void ReadInputs() override;
  void WriteOutputs() override;

  static void RegisterRoutingFunctions();

  vector<Interface *> const & GetInterfaces() const { return _interfaces; }
  vector<PhyChannel *> const & GetPhyChannels() const { return _phy_chans; }

  int ChipletCount() const { return _chiplet_count; }

  int NodeToRouter(int node) const;
  int NodeToPort(int node) const;
  int RouterToChiplet(int router) const;
  int ChipletRouterOffset(int chiplet) const;
  int ChipletRouterCount(int chiplet) const;
  Configuration const & TerminalConfig(int node) const override;
  int NumVCs(int router) const;

  int MinimalNextRouter(int current, int destination) const;
  int OutputPort(int source, int destination) const;
  ChipletHop PassiveBoundary(int source_chiplet, int destination_chiplet) const;

  void InitializeFlit(Flit * flit, int source, int destination) const;

protected:
  void _ComputeSize(Configuration const & config) override;
  void _Alloc() override;
  void _BuildNet(Configuration const & config) override;

private:
  struct LocalChiplet {
    BookSimConfig config;
    int router_offset;
    int router_count;
    vector<int> minimal_next;
  };

  struct Link {
    int router;
    int latency;
    bool integration;
    int output;
  };

  int _chiplet_count;
  int _phy_channels;
  bool _active_interposer;
  bool _use_interface;

  vector<LocalChiplet> _chiplets;
  vector<vector<Link> > _links;
  vector<vector<pair<int, int> > > _router_nodes;
  vector<Interface *> _interfaces;
  vector<PhyChannel *> _phy_chans;

  vector<vector<ChipletHop> > _outbound_boundary;
  vector<vector<ChipletHop> > _inbound_boundary;
  vector<map<int, ChipletHop> > _passive_boundary;

  void _ConfigureChiplets(Configuration const & config);
  void _ReadChipletFile(int chiplet, string const & filename);
  void _IntegrateChiplets(Configuration const & config);
  void _ReadIntegrationFile(string const & filename);
  void _AddLink(int source, int destination, int latency, bool integration);
  void _ConfigureBoundary(int router, int output, int downstream_router);

  void _BuildRoutingTable();
  void _BuildMinimalRoutes(LocalChiplet & chiplet) const;
  void _BuildBoundaryTables();
  vector<int> _ShortestDistances(LocalChiplet const & chiplet, int source) const;

  Configuration const & _ChipletConfig(int chiplet) const;
  ChipletHop _ActiveBoundary(vector<vector<ChipletHop> > const & table,
                            int chiplet, int router) const;
};

void min_chiplet_network(Router const * router, Flit const * flit,
                        int in_channel, OutputSet * outputs, bool inject);
void dor_mesh_chiplet_network(Router const * router, Flit const * flit,
                             int in_channel, OutputSet * outputs, bool inject);
ChipletHop dor_mesh_chiplet(Router const * router, Flit const * flit);

#endif
