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

#include "chiplettrafficmanager.hpp"

#include <sstream>

#include "chiplet_network.hpp"
#include "chiplet_router.hpp"
#include "interface.hpp"
#include "phy_channel.hpp"

ChipletTrafficManager::ChipletTrafficManager(
  Configuration const & config, vector<Network *> const & net)
  : TrafficManager(config, net)
{
  _noq = false;
  _packet_bytes = config.GetInt("packet_bytes");
  if(_interface_mode) {
    _total_in_flight_packets.resize(_classes);
    _measured_in_flight_packets.resize(_classes);
  }

  _overall_phy_stats.resize(_subnets);
  for(int subnet = 0; subnet < _subnets; ++subnet) {
    ChipletNetwork const * const network = _ChipletNetwork(subnet);
    _overall_phy_stats[subnet].resize(network->GetPhyChannels().size());
  }

  for(int source = 0; source < _nodes; ++source) {
    Configuration const & terminal_config = _net[0]->TerminalConfig(source);
    int const vc_alloc_delay = terminal_config.GetInt("vc_alloc_delay");
    int const sw_alloc_delay = terminal_config.GetInt("sw_alloc_delay");
    int const router_latency = terminal_config.GetInt("routing_delay") +
      (terminal_config.GetInt("speculative") ? max(vc_alloc_delay, sw_alloc_delay) :
       vc_alloc_delay + sw_alloc_delay);
    for(int subnet = 0; subnet < _subnets; ++subnet) {
      ostringstream name;
      name << "terminal_buf_state_" << source << "_" << subnet;
      _RemoveChild(_buf_states[source][subnet]);
      delete _buf_states[source][subnet];

      BufferState * const bs = new BufferState(terminal_config, this, name.str());
      int const min_latency = 1 + _net[subnet]->GetInject(source)->GetLatency() +
        router_latency + _net[subnet]->GetInjectCred(source)->GetLatency();
      bs->SetMinLatency(min_latency);
      _buf_states[source][subnet] = bs;
#ifdef TRACK_FLOWS
      _outstanding_classes[source][subnet].resize(bs->NumVCs());
#endif
    }
  }
}

ChipletTrafficManager::~ChipletTrafficManager()
{
  Interface::FreePools();
}

ChipletNetwork * ChipletTrafficManager::_ChipletNetwork(int subnet) const
{
  return static_cast<ChipletNetwork *>(_net[subnet]);
}

void ChipletTrafficManager::_GeneratePacket(int source, int stype,
                                           int cl, int time)
{
  TrafficManager::_GeneratePacket(source, stype, cl, time);

  Flit * const head = _partial_packets[source][cl].front();
  if(_interface_mode) {
    _total_in_flight_packets[cl].insert(make_pair(head->pid, head->ctime));
    if(head->record) {
      _measured_in_flight_packets[cl].insert(head->pid);
    }

    int const channel_bytes = _net[0]->TerminalConfig(source).GetInt("channel_bytes");
    int fid = 0;
    for(Flit * flit : _partial_packets[source][cl]) {
      flit->packet_bytes = _packet_bytes;
      flit->channel_bytes = channel_bytes;
      flit->fid = fid++;
      flit->payload_valid_bytes = min(
        channel_bytes, _packet_bytes - flit->fid * channel_bytes);
    }
  }

  _ChipletNetwork(head->subnetwork)->InitializeFlit(
    head, source, head->dest);
}

void ChipletTrafficManager::_RF(
  Router const * router, Flit const * flit,
  int in_channel, OutputSet * outputs, bool inject) const
{
  router = _net[flit->subnetwork]->GetInject(flit->src)->GetSink();
  ChipletRouter const * const chiplet_router =
    static_cast<ChipletRouter const *>(router);
  chiplet_router->Route(flit, in_channel, outputs, inject);
}

bool ChipletTrafficManager::_LookaheadRouting(int source) const
{
  assert((source >= 0) && (source < _nodes));
  Router const * const router = _net[0]->GetInject(source)->GetSink();
  return static_cast<ChipletRouter const *>(router)->UsesLookaheadRouting();
}

void ChipletTrafficManager::_RetireInFlight(Flit const * f)
{
  if(_interface_mode) {
    if(f->tail) {
      assert(_total_in_flight_packets[f->cl].count(f->pid) == 1);
      _total_in_flight_packets[f->cl].erase(f->pid);
      if(f->record) {
        assert(_measured_in_flight_packets[f->cl].count(f->pid) == 1);
        _measured_in_flight_packets[f->cl].erase(f->pid);
      }
    }
  } else {
    TrafficManager::_RetireInFlight(f);
  }
}

size_t ChipletTrafficManager::_InFlightCount(int cl, bool measured) const
{
  if(_interface_mode) {
    return measured ? _measured_in_flight_packets[cl].size() :
                      _total_in_flight_packets[cl].size();
  } else {
    return TrafficManager::_InFlightCount(cl, measured);
  }
}

bool ChipletTrafficManager::_TrafficOutstanding() const
{
  if(TrafficManager::_TrafficOutstanding() || Interface::OutStanding() != 0) {
    return true;
  }
  for(int subnet = 0; subnet < _subnets; ++subnet) {
    for(Interface const * interface : _ChipletNetwork(subnet)->GetInterfaces()) {
      if(interface->Active()) {
        return true;
      }
    }
  }
  return false;
}

void ChipletTrafficManager::_AccumulateInFlightLatency(
  int cl, double & latency, double & count) const
{
  if(_interface_mode) {
    map<int, int>::const_iterator packet;
    for(packet = _total_in_flight_packets[cl].begin();
        packet != _total_in_flight_packets[cl].end(); ++packet) {
      latency += (double)(_time - packet->second);
      count++;
    }
  } else {
    TrafficManager::_AccumulateInFlightLatency(cl, latency, count);
  }
}

void ChipletTrafficManager::_ClearStats()
{
  TrafficManager::_ClearStats();

  for(int subnet = 0; subnet < _subnets; ++subnet) {
    ChipletNetwork * const network = _ChipletNetwork(subnet);
    for(PhyChannel * channel : network->GetPhyChannels()) {
      channel->ClearStats();
    }
    for(Interface * interface : network->GetInterfaces()) {
      interface->ClearStats();
    }
  }
}

void ChipletTrafficManager::_UpdateOverallStats()
{
  TrafficManager::_UpdateOverallStats();

  for(int subnet = 0; subnet < _subnets; ++subnet) {
    ChipletNetwork const * const network = _ChipletNetwork(subnet);
    vector<PhyChannel *> const & channels = network->GetPhyChannels();
    for(size_t index = 0; index < channels.size(); ++index) {
      PhyChannel const * const channel = channels[index];
      PhyStats & stats = _overall_phy_stats[subnet][index];
      stats.beats += channel->GetBeats();
      stats.bits += channel->GetBits();
      stats.bit_errors += channel->GetBitErrors();
      stats.errored_beats += channel->GetErroredBeats();
    }

    for(Interface * interface : network->GetInterfaces()) {
      interface->UpdateOverallStats();
    }
  }
}

void ChipletTrafficManager::_DisplayRemaining(ostream & os) const
{
  if(_interface_mode) {
    for(int cl = 0; cl < _classes; ++cl) {
      os << "Class " << cl << ":" << endl;
      os << "Remaining packets: ";
      int shown = 0;
      map<int, int>::const_iterator packet;
      for(packet = _total_in_flight_packets[cl].begin();
          packet != _total_in_flight_packets[cl].end() && shown < 10;
          ++packet, ++shown) {
        os << packet->first << " ";
      }
      os << "(" << _total_in_flight_packets[cl].size()
         << " packets)" << endl;
    }
  } else {
    TrafficManager::_DisplayRemaining(os);
  }
}

void ChipletTrafficManager::DisplayStats(ostream & os) const
{
  TrafficManager::DisplayStats(os);
  if(_interface_mode) {
    os << "====== Interface Traffic Statistics ======" << endl
       << "Flit IDs are local to each repacking segment. "
       << "Base in-flight Flit counts are unused; use packet counts below." << endl;
    double const time_delta = _time - _reset_time;
    for(int cl = 0; cl < _classes; ++cl) {
      if(!_measure_stats[cl]) continue;

      int sent_packets, accepted_packets;
      _ComputeStats(_sent_packets[cl], &sent_packets);
      _ComputeStats(_accepted_packets[cl], &accepted_packets);
      os << "Class " << cl << ":" << endl
         << "Injected payload byte rate average = "
         << double(sent_packets) * _packet_bytes / time_delta / _nodes
         << " bytes/cycle/node" << endl
         << "Accepted payload byte rate average = "
         << double(accepted_packets) * _packet_bytes / time_delta / _nodes
         << " bytes/cycle/node" << endl
         << "Total in-flight packets = " << _total_in_flight_packets[cl].size()
         << " (" << _measured_in_flight_packets[cl].size() << " measured)" << endl;
    }
  }
}

void ChipletTrafficManager::_DisplayPhyStats(ostream & os, int subnet) const
{
  vector<PhyStats> const & stats = _overall_phy_stats[subnet];
  if(stats.empty()) {
    return;
  }
  os << "====== Overall Physical Channel Statistics (subnet " << subnet
     << ") ======" << endl;
  for(size_t index = 0; index < stats.size(); ++index) {
    PhyStats const & channel = stats[index];
    uint64_t const bits = channel.bits;
    double const measured_ber = bits ?
      static_cast<double>(channel.bit_errors) / bits : 0.0;
    os << "phy_channel " << index
       << ": phy_beats = " << channel.beats
       << ", phy_bit_errors = " << channel.bit_errors
       << ", phy_errored_beats = " << channel.errored_beats
       << ", measured_ber = " << measured_ber << endl;
  }
}

void ChipletTrafficManager::_DisplayInterfaceStats(ostream & os, int subnet) const
{
  vector<Interface *> const & interfaces =
    _ChipletNetwork(subnet)->GetInterfaces();
  if(interfaces.empty()) {
    return;
  }
  string const header = interfaces.front()->StatsHeader();
  if(!header.empty()) {
    os << "====== Overall " << header << " Statistics (subnet " << subnet
       << ") ======" << endl;
  }
  for(Interface const * interface : interfaces) {
    interface->DisplayOverallStats(os);
  }
}

void ChipletTrafficManager::DisplayOverallStats(ostream & os) const
{
  TrafficManager::DisplayOverallStats(os);
  if(_interface_mode) {
    os << "====== Overall Interface Traffic Statistics ======" << endl;
    for(int cl = 0; cl < _classes; ++cl) {
      if(!_measure_stats[cl]) continue;

      os << "Class " << cl << ":" << endl
         << "Injected payload byte rate average = "
         << _overall_avg_sent_packets[cl] * _packet_bytes / _total_sims
         << " bytes/cycle/node" << endl
         << "Accepted payload byte rate average = "
         << _overall_avg_accepted_packets[cl] * _packet_bytes / _total_sims
         << " bytes/cycle/node" << endl;
    }
  }
  for(int subnet = 0; subnet < _subnets; ++subnet) {
    _DisplayPhyStats(os, subnet);
    _DisplayInterfaceStats(os, subnet);
  }
}
