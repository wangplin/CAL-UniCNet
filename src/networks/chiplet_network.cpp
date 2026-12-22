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

#include "chiplet_network.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <queue>
#include <sstream>
#include <tuple>

#include "boundary_router.hpp"
#include "chiplet_router.hpp"
#include "interface.hpp"
#include "outputset.hpp"
#include "phy_channel.hpp"

ChipletNetwork::ChipletNetwork(Configuration const & config,
                                 string const & name)
  : Network(config, name)
{
  _use_interface = config.GetStr("interface") != "none";

  _ComputeSize(config);
  _Alloc();
  _BuildNet(config);
}

ChipletNetwork::~ChipletNetwork()
{
  for(Interface * interface : _interfaces) {
    delete interface;
  }
  for(PhyChannel * channel : _phy_chans) {
    delete channel;
  }
}

void ChipletNetwork::ReadInputs()
{
  Network::ReadInputs();
  for(PhyChannel * channel : _phy_chans) {
    channel->ReadInputs();
  }
}

void ChipletNetwork::WriteOutputs()
{
  Network::WriteOutputs();
  for(PhyChannel * channel : _phy_chans) {
    channel->WriteOutputs();
  }
}

void ChipletNetwork::RegisterRoutingFunctions()
{
  gRoutingFunctionMap["min_chiplet_network"] = &min_chiplet_network;
  gRoutingFunctionMap["dor_mesh_chiplet_network"] =
    &dor_mesh_chiplet_network;
  gChipletRoutingFunctionMap["dor_mesh_chiplet_network"] = &dor_mesh_chiplet;
}

void ChipletNetwork::_ComputeSize(Configuration const & config)
{
  // Independent NoC design, followed by modular chiplet integration.
  _ConfigureChiplets(config);
  _IntegrateChiplets(config);

  _channels = 0;
  _phy_channels = 0;
  for(int router = 0; router < _size; ++router) {
    sort(_links[router].begin(), _links[router].end(),
         [](Link const & lhs, Link const & rhs) {
           return lhs.router < rhs.router;
         });
    _channels += static_cast<int>(_links[router].size());
    for(Link const & link : _links[router]) {
      if(_use_interface && link.integration) {
        ++_phy_channels;
      }
    }
  }
  _channels += _phy_channels;
}

void ChipletNetwork::_ConfigureChiplets(Configuration const & config)
{
  vector<string> config_files = config.GetStrArray("chiplet_configs");
  _chiplet_count = static_cast<int>(config_files.size());

  string const interposer_file = config.GetStr("interposer_config");
  _active_interposer = !interposer_file.empty();
  if(_active_interposer) {
    config_files.push_back(interposer_file);
  }
  _chiplets.resize(config_files.size());

  _size = 0;
  _nodes = 0;
  for(size_t chiplet = 0; chiplet < config_files.size(); ++chiplet) {
    LocalChiplet & current = _chiplets[chiplet];
    current.config.ParseFile(config_files[chiplet]);
    current.config.Assign("classes", _classes);

    string const network_file = current.config.GetStr("network_file");
    if(network_file.empty()) {
      string const name = static_cast<int>(chiplet) == _chiplet_count ?
        "Interposer" : "Chiplet " + to_string(chiplet);
      Error(name + " config is missing network_file.");
    }
    _ReadChipletFile(static_cast<int>(chiplet), network_file);
  }
}

void ChipletNetwork::_ReadChipletFile(int chiplet, string const & filename)
{
  LocalChiplet & current = _chiplets[chiplet];
  ifstream input(filename.c_str());
  if(!input) {
    _config->ParseError(filename + ": cannot open network file");
  }

  map<int, map<int, int> > links;
  map<int, map<int, int> > nodes;
  map<int, int> node_owner;
  string line;

  while(getline(input, line)) {
    istringstream record(line.substr(0, line.find('#')));
    string type;
    if(!(record >> type)) {
      continue;
    }
    int source = -1;
    record >> source;
    assert(record && source >= 0);
    links[source];

    while(record >> type) {
      int destination = -1;
      record >> destination;

      int latency = 1;
      if(!record.eof()) record >> ws;
      if(!record.eof() && record.peek() != 'n' && record.peek() != 'r') {
        record >> latency;
      }
      assert(record && destination >= 0 && latency > 0);

      if(type == "node") {
        assert(node_owner.count(destination) == 0 ||
               node_owner[destination] == source);
        node_owner[destination] = source;
        nodes[source][destination] = latency;
      } else {
        links[source][destination] = latency;
        links[destination].emplace(source, latency);
      }
    }
  }

  current.router_count = static_cast<int>(links.size());
  int const node_count = static_cast<int>(node_owner.size());
  assert(!links.empty() && links.rbegin()->first == current.router_count - 1);
  assert(node_owner.empty() ||
         node_owner.rbegin()->first == node_count - 1);

  current.router_offset = _size;
  int const node_offset = _nodes;
  _size += current.router_count;
  _nodes += node_count;

  _links.resize(_size);
  _router_nodes.resize(_size);

  for(int local_router = 0; local_router < current.router_count; ++local_router) {
    int const router = current.router_offset + local_router;
    for(pair<int const, int> const & edge : links[local_router]) {
      _AddLink(router, current.router_offset + edge.first, edge.second, false);
    }
    for(pair<int const, int> const & attachment : nodes[local_router]) {
      int const node = node_offset + attachment.first;
      _router_nodes[router].push_back(make_pair(node, attachment.second));
    }
  }
}

void ChipletNetwork::_IntegrateChiplets(Configuration const & config)
{
  if(!_use_interface) {
    for(size_t chiplet = 1; chiplet < _chiplets.size(); ++chiplet) {
      assert(_chiplets[chiplet].config.GetInt("channel_bytes") ==
             _chiplets[0].config.GetInt("channel_bytes"));
    }
  }

  if(!_active_interposer) {
    string const routing = config.GetStr("routing_function_chiplet");
    assert(!routing.empty());
    for(LocalChiplet & chiplet : _chiplets) {
      chiplet.config.Assign("routing_function_chiplet", routing);
    }
  }

  string const integration_file = config.GetStr("integration_file");
  assert(!integration_file.empty());
  _ReadIntegrationFile(integration_file);
}

void ChipletNetwork::_ReadIntegrationFile(string const & filename)
{
  ifstream input(filename.c_str());
  if(!input) {
    _config->ParseError(filename + ": cannot open integration file");
  }

  string line;
  while(getline(input, line)) {
    istringstream record(line.substr(0, line.find('#')));
    string type;
    if(!(record >> type)) {
      continue;
    }

    int first_chiplet = -1;
    int first_local_router = -1;
    string router_type;
    record >> first_chiplet >> router_type >> first_local_router;

    int second_chiplet = -1;
    record >> type;
    if(_active_interposer) {
      second_chiplet = _chiplet_count;
    } else {
      record >> second_chiplet;
    }

    int second_local_router = -1;
    int latency = -1;
    record >> router_type >> second_local_router >> latency;
    assert(record);
    assert(first_chiplet >= 0 && first_chiplet < _chiplet_count);
    assert(second_chiplet >= 0 &&
           second_chiplet < static_cast<int>(_chiplets.size()));
    assert(first_chiplet != second_chiplet);
    assert(latency > 0);
    assert(first_local_router >= 0 &&
           first_local_router < _chiplets[first_chiplet].router_count);
    assert(second_local_router >= 0 &&
           second_local_router < _chiplets[second_chiplet].router_count);

    int const first =
      _chiplets[first_chiplet].router_offset + first_local_router;
    int const second =
      _chiplets[second_chiplet].router_offset + second_local_router;
    _AddLink(first, second, latency, true);
    _AddLink(second, first, latency, true);
  }
}

void ChipletNetwork::_AddLink(int source, int destination, int latency,
                               bool integration)
{
  assert(source != destination);

  for(Link const & link : _links[source]) {
    if(link.router == destination) {
      assert(link.latency == latency && link.integration == integration);
      return;
    }
  }
  _links[source].push_back({destination, latency, integration, -1});
}

void ChipletNetwork::_Alloc()
{
  Network::_Alloc();

  _phy_chans.resize(_phy_channels);
  for(int c = 0; c < _phy_channels; ++c) {
    ostringstream name;
    name << Name() << "_phychan_" << c;
    _phy_chans[c] = new PhyChannel(this, name.str(), *_config, c);
  }
}

void ChipletNetwork::_BuildNet(Configuration const & config)
{
  cout << "==========================Node to Router =====================" << endl;
  for(int chiplet = 0; chiplet < static_cast<int>(_chiplets.size()); ++chiplet) {
    LocalChiplet const & current = _chiplets[chiplet];
    if(chiplet == _chiplet_count) {
      cout << "interposer" << endl;
    } else {
      cout << "chiplet " << chiplet << endl;
    }
    for(int local_router = 0; local_router < current.router_count; ++local_router) {
      int const router = current.router_offset + local_router;
      int const radix = _router_nodes[router].size() + _links[router].size();
      Router::RouterRole role = Router::CHIPLET;
      if(chiplet == _chiplet_count) {
        role = Router::INTERPOSER;
      } else {
        for(Link const & link : _links[router]) {
          if(link.integration) {
            role = Router::BOUNDARY;
            break;
          }
        }
      }

      ostringstream name;
      name << "router_" << router;
      ChipletRouter * const chiplet_router = static_cast<ChipletRouter *>(
        Router::NewRouter(current.config, this, name.str(), router,
                          radix, radix, role));
      chiplet_router->SetChipletID(chiplet);
      _routers[router] = chiplet_router;
      _timed_modules.push_back(chiplet_router);
      cout << "router " << router << " radix " << radix << " type "
           << (role == Router::INTERPOSER ? "interposer" :
               role == Router::BOUNDARY ? "boundary" : "chiplet") << endl;

      int output = 0;
      for(pair<int, int> const & attachment : _router_nodes[router]) {
        int const node = attachment.first;
        int const latency = attachment.second;
        _inject[node]->SetLatency(latency);
        _inject_cred[node]->SetLatency(latency);
        _eject[node]->SetLatency(latency);
        _eject_cred[node]->SetLatency(latency);
        chiplet_router->AddInputChannel(_inject[node], _inject_cred[node]);
        chiplet_router->AddOutputChannel(_eject[node], _eject_cred[node]);
        cout << "\t connected to node " << node << " at outport " << output
             << " lat " << latency << endl;
        ++output;
      }
    }
  }

  map<pair<int, int>, Interface *> if_endpoints;
  if(_use_interface) {
    for(int router = 0; router < _size; ++router) {
      for(Link const & link : _links[router]) {
        if(!link.integration || router > link.router) continue;

        Configuration const & src_config =
          _ChipletConfig(RouterToChiplet(router));
        Configuration const & dest_config =
          _ChipletConfig(RouterToChiplet(link.router));
        int const id = static_cast<int>(_interfaces.size());
        ostringstream name;
        name << "interface_" << id;
        Interface * const src_if = Interface::NewInterface(
          config, src_config, dest_config, this, name.str(), id);
        name.str("");
        name << "interface_" << id + 1;
        Interface * const dest_if = Interface::NewInterface(
          config, dest_config, src_config, this, name.str(), id + 1);

        _interfaces.push_back(src_if);
        _interfaces.push_back(dest_if);
        if_endpoints[make_pair(router, link.router)] = src_if;
        if_endpoints[make_pair(link.router, router)] = dest_if;
      }
    }
  }

  cout << "==========================Router to Router =====================" << endl;
  int channel = 0;
  size_t phy_channel = 0;
  for(int router = 0; router < _size; ++router) {
    cout << "router " << router << endl;
    int output = static_cast<int>(_router_nodes[router].size());
    for(Link & link : _links[router]) {
      link.output = output;
      if(!link.integration) {
        int const chan = channel++;
        _chan[chan]->SetLatency(link.latency);
        _chan_cred[chan]->SetLatency(link.latency);
        _routers[router]->AddOutputChannel(
          _chan[chan], _chan_cred[chan]);
        _routers[link.router]->AddInputChannel(
          _chan[chan], _chan_cred[chan]);
        cout << "\t connected to router " << link.router
             << " using link " << chan << " at outport " << output
             << " lat " << link.latency << endl;
      } else {
        if(_use_interface) {
          Interface * const src_if =
            if_endpoints.at(make_pair(router, link.router));
          Interface * const dest_if =
            if_endpoints.at(make_pair(link.router, router));

          int const tx_chan = channel++;
          int const rx_chan = channel++;
          _chan[tx_chan]->SetLatency(1);
          _chan_cred[tx_chan]->SetLatency(1);
          _chan[rx_chan]->SetLatency(1);
          _chan_cred[rx_chan]->SetLatency(1);

          _routers[router]->AddOutputChannel(
            _chan[tx_chan], _chan_cred[tx_chan]);
          src_if->AddInputChannel(
            _chan[tx_chan], _chan_cred[tx_chan]);
          _routers[link.router]->AddInputChannel(
            _chan[rx_chan], _chan_cred[rx_chan]);
          dest_if->AddOutputChannel(
            _chan[rx_chan], _chan_cred[rx_chan]);

          size_t const phy_chan_id = phy_channel++;
          PhyChannel * const phy_chan = _phy_chans[phy_chan_id];
          phy_chan->SetLatency(link.latency);
          cout << "\t connected to router " << link.router
               << " using links " << tx_chan << ", " << rx_chan
               << " and phy channel " << phy_chan_id << " at outport " << output
               << " lat " << link.latency << endl;

          src_if->AddPhyOutputChannel(phy_chan);
          dest_if->AddPhyInputChannel(phy_chan);

          _chan[tx_chan]->SetRemoteRouterSink(
            _routers[link.router], _chan[rx_chan]->GetSinkPort());
        } else {
          int const chan = channel++;
          _chan[chan]->SetLatency(link.latency);
          _chan_cred[chan]->SetLatency(link.latency);
          _routers[router]->AddOutputChannel(
            _chan[chan], _chan_cred[chan]);
          _routers[link.router]->AddInputChannel(
            _chan[chan], _chan_cred[chan]);
          cout << "\t connected to router " << link.router
               << " using link " << chan << " at outport " << output
               << " lat " << link.latency << endl;
        }
        _ConfigureBoundary(router, output, link.router);
      }
      ++output;
    }
  }
  _timed_modules.insert(
    _timed_modules.end(), _interfaces.begin(), _interfaces.end());

  _BuildRoutingTable();
}

void ChipletNetwork::_ConfigureBoundary(int router, int output, int downstream_router)
{
  Configuration const & downstream =
    _ChipletConfig(RouterToChiplet(downstream_router));
  BoundaryRouter * const source = static_cast<BoundaryRouter *>(_routers[router]);
  if(_use_interface) {
    Configuration protocol_config = downstream;
    protocol_config.Assign("buffer_policy", "private");
    protocol_config.Assign("vc_buf_size", _config->GetInt("tx_protocol_fifo_size"));
    protocol_config.Assign("buf_size", -1);
    source->ConfigureOutput(output, protocol_config);
  } else {
    source->ConfigureOutput(output, downstream);
  }

  source->SetOutputPortRate();
  static_cast<BoundaryRouter *>(_routers[downstream_router])->SetInputPortRate();
}

void ChipletNetwork::_BuildRoutingTable()
{
  cout << "========================== Routing table =====================" << endl;
  for(LocalChiplet & chiplet : _chiplets) {
    if(chiplet.config.GetStr("routing_function") == "min") {
      _BuildMinimalRoutes(chiplet);
    }
  }
  _BuildBoundaryTables();
}

void ChipletNetwork::_BuildMinimalRoutes(LocalChiplet & chiplet) const
{
  int const count = chiplet.router_count;
  int const infinity = numeric_limits<int>::max();
  chiplet.minimal_next.assign(count * count, infinity);
  vector<int> distance(count);

  for(int source = 0; source < count; ++source) {
    fill(distance.begin(), distance.end(), infinity);
    int * const first_hop = &chiplet.minimal_next[source * count];
    typedef pair<int, int> QueueItem;
    priority_queue<QueueItem, vector<QueueItem>, greater<QueueItem> > queue;
    distance[source] = 0;
    first_hop[source] = source;
    queue.push(make_pair(0, source));

    while(!queue.empty()) {
      int const current_distance = queue.top().first;
      int const current = queue.top().second;
      queue.pop();
      if(current_distance != distance[current]) {
        continue;
      }
      for(Link const & edge : _links[chiplet.router_offset + current]) {
        if(edge.integration) {
          continue;
        }
        int const next = edge.router - chiplet.router_offset;
        int const candidate_distance = current_distance + edge.latency;
        int const candidate_first =
          (current == source) ? next : first_hop[current];
        if(std::tie(candidate_distance, candidate_first) <
           std::tie(distance[next], first_hop[next])) {
          distance[next] = candidate_distance;
          first_hop[next] = candidate_first;
          queue.push(make_pair(candidate_distance, next));
        }
      }
    }
  }
}

void ChipletNetwork::_BuildBoundaryTables()
{
  if(_active_interposer) {
    _outbound_boundary.resize(_chiplet_count);
    _inbound_boundary.resize(_chiplet_count);
    for(int chiplet = 0; chiplet < _chiplet_count; ++chiplet) {
      LocalChiplet const & current = _chiplets[chiplet];
      _outbound_boundary[chiplet].assign(
        current.router_count, ChipletHop());
      _inbound_boundary[chiplet].assign(
        current.router_count, ChipletHop());
      vector<ChipletHop> candidates;
      for(int local_router = 0; local_router < current.router_count; ++local_router) {
        int const router = current.router_offset + local_router;
        for(Link const & link : _links[router]) {
          if(link.integration &&
             (RouterToChiplet(link.router) == _chiplet_count)) {
            candidates.push_back(ChipletHop(router, link.router));
          }
        }
      }
      assert(!candidates.empty());
      vector<vector<int> > distances(current.router_count);
      for(int source = 0; source < current.router_count; ++source) {
        distances[source] = _ShortestDistances(current, source);
      }

      for(int source = 0; source < current.router_count; ++source) {
        int best_out_dist = numeric_limits<int>::max();
        int best_in_dist = numeric_limits<int>::max();
        ChipletHop & outbound = _outbound_boundary[chiplet][source];
        ChipletHop & inbound = _inbound_boundary[chiplet][source];
        for(ChipletHop const & candidate : candidates) {
          int const boundary = candidate.source - current.router_offset;
          int const out_dist =
            distances[source][boundary];
          if(out_dist < best_out_dist) {
            best_out_dist = out_dist;
            outbound = candidate;
          }
          int const in_dist =
            distances[boundary][source];
          if(in_dist < best_in_dist) {
            best_in_dist = in_dist;
            inbound = ChipletHop(candidate.destination, candidate.source);
          }
        }
      }
    }
  } else {
    _passive_boundary.resize(_chiplet_count);
    for(int source = 0; source < _size; ++source) {
      int const source_chiplet = RouterToChiplet(source);
      for(Link const & link : _links[source]) {
        if(!link.integration) {
          continue;
        }
        int const destination_chiplet = RouterToChiplet(link.router);
        _passive_boundary[source_chiplet].emplace(
          destination_chiplet, ChipletHop(source, link.router));
      }
    }
  }
}

vector<int> ChipletNetwork::_ShortestDistances(
  LocalChiplet const & chiplet, int source) const
{
  int const infinity = numeric_limits<int>::max();
  vector<int> distance(chiplet.router_count, infinity);
  typedef pair<int, int> QueueItem;
  priority_queue<QueueItem, vector<QueueItem>, greater<QueueItem> > queue;
  distance[source] = 0;
  queue.push(make_pair(0, source));
  while(!queue.empty()) {
    int const current_distance = queue.top().first;
    int const current = queue.top().second;
    queue.pop();
    if(current_distance != distance[current]) {
      continue;
    }
    for(Link const & edge : _links[chiplet.router_offset + current]) {
      if(edge.integration) {
        continue;
      }
      int const next = edge.router - chiplet.router_offset;
      int const candidate = current_distance + edge.latency;
      if(candidate < distance[next]) {
        distance[next] = candidate;
        queue.push(make_pair(candidate, next));
      }
    }
  }
  if(source == 0) {
    assert(find(distance.begin(), distance.end(), infinity) == distance.end());
  }
  return distance;
}

int ChipletNetwork::NodeToRouter(int node) const
{
  assert((node >= 0) && (node < _nodes));
  return _inject[node]->GetSink()->GetID();
}

int ChipletNetwork::NodeToPort(int node) const
{
  assert((node >= 0) && (node < _nodes));
  return _eject[node]->GetSourcePort();
}

int ChipletNetwork::RouterToChiplet(int router) const
{
  assert((router >= 0) && (router < _size));
  return static_cast<ChipletRouter const *>(_routers[router])->GetChipletID();
}

int ChipletNetwork::ChipletRouterOffset(int chiplet) const
{
  assert((chiplet >= 0) && (chiplet < static_cast<int>(_chiplets.size())));
  return _chiplets[chiplet].router_offset;
}

int ChipletNetwork::ChipletRouterCount(int chiplet) const
{
  assert((chiplet >= 0) && (chiplet < static_cast<int>(_chiplets.size())));
  return _chiplets[chiplet].router_count;
}

Configuration const & ChipletNetwork::_ChipletConfig(int chiplet) const
{
  assert((chiplet >= 0) && (chiplet < static_cast<int>(_chiplets.size())));
  return _chiplets[chiplet].config;
}

Configuration const & ChipletNetwork::TerminalConfig(int node) const
{
  return _ChipletConfig(RouterToChiplet(NodeToRouter(node)));
}

int ChipletNetwork::NumVCs(int router) const
{
  return static_cast<ChipletRouter *>(_routers[router])->NumVCs();
}

int ChipletNetwork::MinimalNextRouter(int current, int destination) const
{
  LocalChiplet const & chiplet = _chiplets[RouterToChiplet(current)];
  int const local_current = current - chiplet.router_offset;
  int const local_destination = destination - chiplet.router_offset;
  return chiplet.router_offset + chiplet.minimal_next[
    local_current * chiplet.router_count + local_destination];
}

int ChipletNetwork::OutputPort(int source, int destination) const
{
  assert((source >= 0) && (source < _size));
  for(Link const & link : _links[source]) {
    if(link.router == destination) {
      return link.output;
    }
  }
  return -1;
}

ChipletHop ChipletNetwork::PassiveBoundary(
  int source_chiplet, int destination_chiplet) const
{
  assert((source_chiplet >= 0) && (source_chiplet < _chiplet_count));
  assert((destination_chiplet >= 0) &&
         (destination_chiplet < _chiplet_count));
  map<int, ChipletHop>::const_iterator const result =
    _passive_boundary[source_chiplet].find(destination_chiplet);
  return result->second;
}

ChipletHop ChipletNetwork::_ActiveBoundary(
  vector<vector<ChipletHop> > const & table, int chiplet, int router) const
{
  assert((chiplet >= 0) && (chiplet < _chiplet_count));
  int const local_router = router - _chiplets[chiplet].router_offset;
  assert((local_router >= 0) && (local_router < _chiplets[chiplet].router_count));
  return table[chiplet][local_router];
}

void ChipletNetwork::InitializeFlit(Flit * flit, int source,
                                     int destination) const
{
  assert(flit->head);
  flit->src_router = NodeToRouter(source);
  flit->dest_router = NodeToRouter(destination);
  flit->src_chiplet = RouterToChiplet(flit->src_router);
  flit->dest_chiplet = RouterToChiplet(flit->dest_router);
  flit->intm_chiplet.clear();

  if(flit->src_chiplet == flit->dest_chiplet) {
    flit->ph_chiplet = Flit::Intra;
    return;
  }

  flit->ph_chiplet = Flit::Outbound;
  if(_active_interposer) {
    if(flit->src_chiplet != _chiplet_count) {
      ChipletHop const outbound = _ActiveBoundary(
        _outbound_boundary, flit->src_chiplet, flit->src_router);
      flit->intm_chiplet.push_back(outbound);
    }
    if(flit->dest_chiplet != _chiplet_count) {
      ChipletHop const inbound = _ActiveBoundary(
        _inbound_boundary, flit->dest_chiplet, flit->dest_router);
      flit->intm_chiplet.push_back(inbound);
    }
    assert(!flit->intm_chiplet.empty());
  }
}

static ChipletNetwork const * GetChipletNetwork(Router const * router)
{
  return static_cast<ChipletNetwork const *>(router->Parent());
}

static int DORNext2D(int current, int destination, int k)
{
  assert(k > 0);
  assert((current >= 0) && (current < k * k));
  assert((destination >= 0) && (destination < k * k));
  assert(current != destination);
  if((current % k) < (destination % k)) {
    return current + 1;
  }
  if((current % k) > (destination % k)) {
    return current - 1;
  }
  if((current / k) < (destination / k)) {
    return current + k;
  }
  return current - k;
}

static void AddRouteOutput(ChipletNetwork const * network, Router const * router,
                           int next, int output, OutputSet * outputs)
{
  int const current = router->GetID();
  if(output < 0) {
    assert(next >= 0);
    output = network->OutputPort(current, next);
  }
  assert(output >= 0);

  int const vc_router = next >= 0 ? next : current;
  outputs->Clear();
  outputs->AddRange(output, 0, network->NumVCs(vc_router) - 1);
}

void min_chiplet_network(Router const * router, Flit const * flit,
                         int, OutputSet * outputs, bool inject)
{
  ChipletNetwork const * const network = GetChipletNetwork(router);
  if(inject) {
    outputs->Clear();
    outputs->AddRange(-1, 0, network->NumVCs(flit->src_router) - 1);
    return;
  }

  int const current = router->GetID();
  int next = -1;
  int output = -1;

  if((flit->ph_chiplet == Flit::Intra) ||
     (flit->ph_chiplet == Flit::Inbound)) {
    if(current == flit->dest_router) {
      output = network->NodeToPort(flit->dest);
    } else {
      next = network->MinimalNextRouter(current, flit->dest_router);
    }
  } else if(flit->ph_chiplet == Flit::Outbound) {
    if(flit->intm_chiplet.empty()) {
      auto const * const chiplet_router =
        static_cast<ChipletRouter const *>(router);
      auto const rf = chiplet_router->GetChipletRF();
      flit->intm_chiplet.push_back(rf(router, flit));
    }
    assert(!flit->intm_chiplet.empty());

    ChipletHop const hop = flit->intm_chiplet.front();
    if(current == hop.source) {
      next = hop.destination;
      flit->intm_chiplet.pop_front();
      flit->ph_chiplet =
        (network->RouterToChiplet(next) == flit->dest_chiplet) ?
        Flit::Inbound : Flit::Outbound;
    } else {
      next = network->MinimalNextRouter(current, hop.source);
    }
  } else {
    assert(false);
  }
  AddRouteOutput(network, router, next, output, outputs);
}

void dor_mesh_chiplet_network(Router const * router, Flit const * flit,
                              int, OutputSet * outputs, bool inject)
{
  ChipletNetwork const * const network = GetChipletNetwork(router);
  if(inject) {
    outputs->Clear();
    outputs->AddRange(-1, 0, network->NumVCs(flit->src_router) - 1);
    return;
  }

  int const current = router->GetID();
  int const chiplet = network->RouterToChiplet(current);
  int const count = network->ChipletRouterCount(chiplet);
  int const k = static_cast<int>(sqrt(count));
  int const offset = network->ChipletRouterOffset(chiplet);
  int const local_current = current - offset;
  int next = -1;
  int output = -1;

  if((flit->ph_chiplet == Flit::Intra) ||
     (flit->ph_chiplet == Flit::Inbound)) {
    if(current == flit->dest_router) {
      output = network->NodeToPort(flit->dest);
    } else {
      int const local_destination = flit->dest_router - offset;
      next = offset + DORNext2D(local_current, local_destination, k);
    }
  } else if(flit->ph_chiplet == Flit::Outbound) {
    if(flit->intm_chiplet.empty()) {
      auto const * const chiplet_router =
        static_cast<ChipletRouter const *>(router);
      auto const rf = chiplet_router->GetChipletRF();
      flit->intm_chiplet.push_back(rf(router, flit));
    }
    assert(!flit->intm_chiplet.empty());

    ChipletHop const hop = flit->intm_chiplet.front();
    if(current == hop.source) {
      next = hop.destination;
      flit->intm_chiplet.pop_front();
      flit->ph_chiplet =
        (network->RouterToChiplet(next) == flit->dest_chiplet) ?
        Flit::Inbound : Flit::Outbound;
    } else {
      int const local_target = hop.source - offset;
      next = offset + DORNext2D(local_current, local_target, k);
    }
  } else {
    assert(false);
  }
  AddRouteOutput(network, router, next, output, outputs);
}

ChipletHop dor_mesh_chiplet(Router const * router, Flit const * flit)
{
  ChipletNetwork const * const network = GetChipletNetwork(router);
  int const current = network->RouterToChiplet(router->GetID());
  int const k = static_cast<int>(sqrt(network->ChipletCount()));
  int const next = DORNext2D(current, flit->dest_chiplet, k);
  return network->PassiveBoundary(current, next);
}
