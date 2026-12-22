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

#ifndef _UCIE_TRANSPORT_HPP_
#define _UCIE_TRANSPORT_HPP_

#include <memory>
#include <optional>

#include "module.hpp"
#include "ucie_type.hpp"

class Configuration;
class Flit;
class Credit;

class UCIeTransport : public Module {
public:
  UCIeTransport(Module * parent, string const & name) : Module(parent, name) {}
  virtual ~UCIeTransport() = default;

  static std::unique_ptr<UCIeTransport> New(Configuration const & config,
      Configuration const & local, Configuration const & remote, Module * parent);

  virtual void ReceiveFlit(Flit * flit) = 0;
  virtual Credit * PopTxCredit() = 0;

  virtual void EvaluateTx(bool ready) = 0;
  virtual std::optional<UCIeFdiBeat> UpdateTx() = 0;
  virtual UCIeFdiBeat const * TxBeat() const = 0;

  virtual void EvaluateRx(UCIeFdiBeat const * beat) = 0;
  virtual void UpdateRx() = 0;

  virtual Flit const * PeekRxFlit(int vc) const = 0;
  virtual Flit * PopRxFlit(int vc) = 0;

  virtual bool Active() const = 0;
};

#endif
