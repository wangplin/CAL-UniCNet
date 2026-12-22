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

#ifndef _PHY_CHANNEL_HPP_
#define _PHY_CHANNEL_HPP_

#include <cmath>
#include <cassert>
#include <cstdint>
#include <random>

#include "channel.hpp"
#include "config_utils.hpp"
#include "phy_beat.hpp"

class PhyChannel final : public Channel<PhyBeat> {

public:
  PhyChannel(Module * parent, string const & name,
             Configuration const & config, size_t id)
    : Channel<PhyBeat>(parent, name),
      _beats(0), _bits(0), _bit_errors(0), _errored_beats(0)
  {
    double const swing = config.GetFloat("phy_voltage_swing");
    double const sigma = config.GetFloat("phy_sigma_effective");
    assert(swing > 0.0 && sigma >= 0.0);
    if(sigma == 0.0) {
      _ber = 0.0;
    } else {
      _ber = 0.5 * std::erfc(swing / (2.0 * sigma * std::sqrt(2.0)));
    }

    std::seed_seq seed{
      static_cast<uint32_t>(config.GetInt("seed")),
      static_cast<uint32_t>(id)
    };
    _rng.seed(seed);
  }

  void ReadInputs() override
  {
    for(PhyBeat * beat : _input) {
      ++_beats;
      _bits += beat->GetBitCount();
      uint64_t const errors = _InjectErrors(beat);
      _bit_errors += errors;
      if(errors > 0) {
        ++_errored_beats;
      }
    }
    Channel<PhyBeat>::ReadInputs();
  }

  void ClearStats()
  {
    _beats = 0;
    _bits = 0;
    _bit_errors = 0;
    _errored_beats = 0;
  }

  uint64_t GetBeats() const { return _beats; }
  uint64_t GetBitErrors() const { return _bit_errors; }
  uint64_t GetErroredBeats() const { return _errored_beats; }
  uint64_t GetBits() const { return _bits; }

private:
  uint64_t _InjectErrors(PhyBeat * beat)
  {
    if(_ber == 0.0) {
      return 0;
    }

    std::geometric_distribution<uint64_t> gap(_ber);
    uint64_t const bits = beat->GetBitCount();
    uint64_t errors = 0;
    uint64_t bit = 0;
    while(bit < bits) {
      uint64_t const next = gap(_rng);
      if(next >= bits - bit) {
        break;
      }
      bit += next;
      beat->FlipBit(static_cast<int>(bit));
      ++errors;
      ++bit;
    }
    return errors;
  }

  double _ber;
  std::mt19937_64 _rng;
  uint64_t _beats;
  uint64_t _bits;
  uint64_t _bit_errors;
  uint64_t _errored_beats;
};

#endif
