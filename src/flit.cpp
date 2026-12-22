// $Id$

/*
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

/*flit.cpp
 *
 *flit struct is a flit, carries all the control signals that a flit needs
 *Interface metadata records packet and Flit byte lengths.
 *
 *When adding fields, set their default values in Reset().
 */

#include "booksim.hpp"
#include "flit.hpp"

thread_local std::vector<Flit *> * Flit::_pending_ids = NULL;
int Flit::_next_id = 0;

ostream& operator<<( ostream& os, const Flit& f )
{
  os << "  Flit ID: " << f.id << " (" << &f << ")" 
     << " Packet ID: " << f.pid
     << " Type: " << f.type 
     << " Head: " << f.head
     << " Tail: " << f.tail << endl;
  os << "  Source: " << f.src << "  Dest: " << f.dest << " Intm: "<<f.intm<<endl;
  os << "  Creation time: " << f.ctime << " Injection time: " << f.itime << " Arrival time: " << f.atime << " Phase: "<<f.ph<< endl;
  os << "  VC: " << f.vc << endl;
  return os;
}

Flit::Flit() 
{  
  Reset();
}  

void Flit::Reset() 
{  
  type      = ANY_TYPE ;
  vc        = -1 ;
  cl        = -1 ;
  head      = false ;
  tail      = false ;
  ctime     = -1 ;
  itime     = -1 ;
  atime     = -1 ;
  id        = -1 ;
  pid       = -1 ;
  hops      = 0 ;
  watch     = false ;
  record    = false ;
  intm = 0;
  src = -1;
  dest = -1;
  pri = 0;
  intm =-1;
  ph = -1;
  data = 0;

  packet_bytes = 0;
  channel_bytes = 0;
  payload_valid_bytes = 0;
  fid = -1;

  ph_chiplet = Intra;
  src_router = -1;
  dest_router = -1;
  src_chiplet = -1;
  dest_chiplet = -1;
  intm_chiplet.clear();
}  

Flit * Flit::New() {
  return ObjectPool<Flit>::Acquire([](Flit & f) { f.Reset(); });
}

int Flit::NextID()
{
  return _next_id++;
}

void Flit::ResetIDs()
{
  _next_id = 0;
}

void Flit::AssignID()
{
  if(_pending_ids) {
    id = -1;
    _pending_ids->push_back(this);
  } else id = NextID();
}

void Flit::DeferIDs(std::vector<Flit *> * pending)
{
  assert(!_pending_ids || !pending);
  _pending_ids = pending;
}

void Flit::Free() {
  ObjectPool<Flit>::Release(this);
}

void Flit::FreeAll() {
  // All worker threads must be joined before pool cleanup.
  assert(!_pending_ids);
  ObjectPool<Flit>::FreeAll();
}
