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

#ifndef _UCIE_TYPE_HPP_
#define _UCIE_TYPE_HPP_

#include <array>
#include <cassert>
#include <memory>

struct UCIePayloadRange {
  int begin;
  int end;
};

// Streaming payload byte ranges [begin, end), UCIe 2.0 Figures 3-21 and 3-25.
inline UCIePayloadRange ucie_payload_range(int format, int beat_index)
{
  assert(format == 1 || format == 5 || format == 6);
  assert(beat_index >= 0 && beat_index < 4);
  static UCIePayloadRange const format5[] = {
    {2, 64}, {0, 58}, {0, 64}, {0, 52}};
  static UCIePayloadRange const format6[] = {
    {2, 64}, {0, 62}, {0, 64}, {0, 62}};
  UCIePayloadRange range;
  if(format == 1) {
    range = {0, 64};
  } else if(format == 5) {
    range = format5[beat_index];
  } else {
    range = format6[beat_index];
  }
  return range;
}

struct UCIePayloadMetadata;

using UCIeMetadata = std::shared_ptr<UCIePayloadMetadata const>;

struct UCIeBeat {
  enum { Bytes = 64 };
  std::array<unsigned char, Bytes> data{};
  UCIeMetadata payload;
};

using UCIeChunk = UCIeBeat;
using UCIeFdiBeat = UCIeBeat;
using UCIeRdiBeat = UCIeBeat;

#endif
