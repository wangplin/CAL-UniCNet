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

#ifndef _UCIE_PAYLOAD_HPP_
#define _UCIE_PAYLOAD_HPP_

#include <memory>
#include <vector>

#include "flit.hpp"

struct UCIePayloadSpan {
  std::shared_ptr<Flit const> flit;
  int packet_byte_offset;
  int beat_byte_offset;
  int bytes;
};

struct UCIePayloadMetadata {
  std::vector<UCIePayloadSpan> spans;

  int GetValidBytes() const
  {
    int bytes = 0;
    for(UCIePayloadSpan const & span : spans) bytes += span.bytes;
    return bytes;
  }
};

namespace ucie_payload {

inline std::shared_ptr<Flit const> Snapshot(Flit const & source)
{
  Flit * const copy = Flit::New();
  *copy = source;
  return std::shared_ptr<Flit const>(copy, [](Flit * flit) { flit->Free(); });
}

}

#endif
