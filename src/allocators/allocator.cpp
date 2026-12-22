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

#include "booksim.hpp"
#include <algorithm>
#include <iostream>
#include <sstream>
#include <cassert>
#include "allocator.hpp"

/////////////////////////////////////////////////////////////////////////
//Allocator types
#include "maxsize.hpp"
#include "pim.hpp"
#include "islip.hpp"
#include "loa.hpp"
#include "wavefront.hpp"
#include "selalloc.hpp"
#include "separable_input_first.hpp"
#include "separable_output_first.hpp"
//
/////////////////////////////////////////////////////////////////////////

namespace {

void InsertOccupied(vector<int> & occupied, int port)
{
  vector<int>::iterator position =
    lower_bound(occupied.begin(), occupied.end(), port);
  assert((position == occupied.end()) || (*position != port));
  occupied.insert(position, port);
}

void EraseOccupied(vector<int> & occupied, int port)
{
  vector<int>::iterator position =
    lower_bound(occupied.begin(), occupied.end(), port);
  assert((position != occupied.end()) && (*position == port));
  occupied.erase(position);
}

}

//==================================================
// Allocator base class
//==================================================

Allocator::Allocator( Module *parent, const string& name,
		      int inputs, int outputs ) :
Module( parent, name ), _inputs( inputs ), _outputs( outputs ), _dirty( false )
{
  _inmatch.resize(_inputs, -1);   
  _outmatch.resize(_outputs, -1);
}

void Allocator::Clear( )
{
  if(_dirty) {
    _inmatch.assign(_inputs, -1);
    _outmatch.assign(_outputs, -1);
    _dirty = false;
  }
}

void Allocator::AddRequest( int in, int out, int label, int in_pri,
			    int out_pri ) {

  assert( ( in >= 0 ) && ( in < _inputs ) );
  assert( ( out >= 0 ) && ( out < _outputs ) );
  assert( label >= 0 );
  _dirty = true;
}

int Allocator::OutputAssigned( int in ) const
{
  assert( ( in >= 0 ) && ( in < _inputs ) );

  return _inmatch[in];
}

int Allocator::InputAssigned( int out ) const
{
  assert( ( out >= 0 ) && ( out < _outputs ) );

  return _outmatch[out];
}

void Allocator::PrintGrants( ostream * os ) const
{
  if(!os) os = &cout;

  *os << "Input grants = [ ";
  for ( int input = 0; input < _inputs; ++input ) {
    if(_inmatch[input] >= 0) {
      *os << input << " -> " << _inmatch[input] << "  ";
    }
  }
  *os << "], output grants = [ ";
  for ( int output = 0; output < _outputs; ++output ) {
    if(_outmatch[output] >= 0) {
      *os << output << " -> " << _outmatch[output] << "  ";
    }
  }
  *os << "]." << endl;
}

//==================================================
// DenseAllocator
//==================================================

DenseAllocator::DenseAllocator( Module *parent, const string& name,
				int inputs, int outputs ) :
  Allocator( parent, name, inputs, outputs )
{
  _request.resize(_inputs);

  for ( int i = 0; i < _inputs; ++i ) {
    _request[i].resize(_outputs);  
    for ( int j = 0; j < _outputs; ++j ) {
      _request[i][j].label = -1;
    }
  }
}

void DenseAllocator::Clear( )
{
  for ( int i = 0; i < _inputs; ++i ) {
    for ( int j = 0; j < _outputs; ++j ) {
      _request[i][j].label = -1;
    }
  }
  Allocator::Clear();
}

int DenseAllocator::ReadRequest( int in, int out ) const
{
  assert( ( in >= 0 ) && ( in < _inputs ) );
  assert( ( out >= 0 ) && ( out < _outputs ) );

  return _request[in][out].label;
}

bool DenseAllocator::ReadRequest( sRequest &req, int in, int out ) const
{
  assert( ( in >= 0 ) && ( in < _inputs ) );
  assert( ( out >= 0 ) && ( out < _outputs ) );

  req = _request[in][out];

  return ( req.label >= 0 );
}

void DenseAllocator::AddRequest( int in, int out, int label, 
				 int in_pri, int out_pri )
{
  Allocator::AddRequest(in, out, label, in_pri, out_pri);
  assert( _request[in][out].label == -1 );

  _request[in][out].label   = label;
  _request[in][out].in_pri  = in_pri;
  _request[in][out].out_pri = out_pri;
}

void DenseAllocator::RemoveRequest( int in, int out, int label )
{
  assert( ( in >= 0 ) && ( in < _inputs ) );
  assert( ( out >= 0 ) && ( out < _outputs ) ); 
  
  _request[in][out].label = -1;
}

bool DenseAllocator::InputHasRequests( int in ) const
{
  for(int out = 0; out < _outputs; ++out) {
    if(_request[in][out].label >= 0) {
      return true;
    }
  }
  return false;
}

bool DenseAllocator::OutputHasRequests( int out ) const
{
  for(int in = 0; in < _inputs; ++in) {
    if(_request[in][out].label >= 0) {
      return true;
    }
  }
  return false;
}

int DenseAllocator::NumInputRequests( int in ) const
{
  int result = 0;
  for(int out = 0; out < _outputs; ++out) {
    if(_request[in][out].label >= 0) {
      ++result;
    }
  }
  return result;
}

int DenseAllocator::NumOutputRequests( int out ) const
{
  int result = 0;
  for(int in = 0; in < _inputs; ++in) {
    if(_request[in][out].label >= 0) {
      ++result;
    }
  }
  return result;
}

void DenseAllocator::PrintRequests( ostream * os ) const
{
  if(!os) os = &cout;

  *os << "Input requests = [ ";
  for ( int input = 0; input < _inputs; ++input ) {
    bool print = false;
    ostringstream ss;
    for ( int output = 0; output < _outputs; ++output ) {
      const sRequest & req = _request[input][output];
      if ( req.label >= 0 ) {
	print = true;
	ss << output << "@" << req.in_pri << " ";
      }
    }
    if(print) {
      *os << input << " -> [ " << ss.str() << "]  ";
    }
  }
  *os << "], output requests = [ ";
  for ( int output = 0; output < _outputs; ++output ) {
    bool print = false;
    ostringstream ss;
    for ( int input = 0; input < _inputs; ++input ) {
      const sRequest & req = _request[input][output];
      if ( req.label >= 0 ) {
	print = true;
	ss << input << "@" << req.out_pri << " ";
      }
    }
    if(print) {
      *os << output << " -> [ " << ss.str() << "]  ";
    }
  }
  *os << "]." << endl;
}

//==================================================
// SparseAllocator
//==================================================

SparseAllocator::SparseAllocator( Module *parent, const string& name,
				  int inputs, int outputs ) :
  Allocator( parent, name, inputs, outputs )
{
  _in_req.resize(_inputs);
  _out_req.resize(_outputs);
}

SparseAllocator::RequestList::const_iterator
SparseAllocator::FindRequest(RequestList const & requests, int port)
{
  return lower_bound(requests.begin(), requests.end(), port,
		     [](sRequest const & request, int target) {
		       return request.port < target;
		     });
}

void SparseAllocator::Clear( )
{
  if(!_dirty) return;

  for ( int input : _in_occ ) {
    _in_req[input].clear( );
  }

  for ( int output : _out_occ ) {
    _out_req[output].clear( );
  }

  _in_occ.clear( );
  _out_occ.clear( );

  Allocator::Clear();
}

int SparseAllocator::ReadRequest( int in, int out ) const
{
  sRequest r;

  if ( ! ReadRequest( r, in, out ) ) {
    r.label = -1;
  } 

  return r.label;
}

bool SparseAllocator::ReadRequest( sRequest &req, int in, int out ) const
{
  assert( ( in >= 0 ) && ( in < _inputs ) );
  assert( ( out >= 0 ) && ( out < _outputs ) );

  RequestList::const_iterator match = FindRequest(_in_req[in], out);
  if((match == _in_req[in].end()) || (match->port != out)) {
    return false;
  }

  req = *match;
  return true;
}

void SparseAllocator::AddRequest( int in, int out, int label, 
				  int in_pri, int out_pri )
{
  Allocator::AddRequest(in, out, label, in_pri, out_pri);
  auto const in_position = FindRequest(_in_req[in], out);
  auto const out_position = FindRequest(_out_req[out], in);
  assert((in_position == _in_req[in].end()) ||
         (in_position->port != out));
  assert((out_position == _out_req[out].end()) ||
         (out_position->port != in));

  if ( _in_req[in].empty( ) ) {
    InsertOccupied(_in_occ, in);
  }

  if ( _out_req[out].empty( ) ) {
    InsertOccupied(_out_occ, out);
  }

  _in_req[in].insert(in_position, {out, label, in_pri, out_pri});
  _out_req[out].insert(out_position, {in, label, in_pri, out_pri});
}

void SparseAllocator::RemoveRequest( int in, int out, int label )
{
  assert( ( in >= 0 ) && ( in < _inputs ) );
  assert( ( out >= 0 ) && ( out < _outputs ) ); 
  
  auto const in_position = FindRequest(_in_req[in], out);
  assert((in_position != _in_req[in].end()) &&
         (in_position->port == out));
  assert(in_position->label == label);
  _in_req[in].erase(in_position);

  if ( _in_req[in].empty( ) ) {
    EraseOccupied(_in_occ, in);
  }

  auto const out_position = FindRequest(_out_req[out], in);
  assert((out_position != _out_req[out].end()) &&
         (out_position->port == in));
  assert(out_position->label == label);
  _out_req[out].erase(out_position);

  if ( _out_req[out].empty( ) ) {
    EraseOccupied(_out_occ, out);
  }
}

bool SparseAllocator::InputHasRequests( int in ) const
{
  return !_in_req[in].empty();
}

bool SparseAllocator::OutputHasRequests( int out ) const
{
  return !_out_req[out].empty();
}

int SparseAllocator::NumInputRequests( int in ) const
{
  // Preserve the original sparse allocator's 0/1 occupancy result.
  return !_in_req[in].empty();
}

int SparseAllocator::NumOutputRequests( int out ) const
{
  return !_out_req[out].empty();
}

void SparseAllocator::PrintRequests( ostream * os ) const
{
  if(!os) os = &cout;
  
  *os << "Input requests = [ ";
  for ( int input = 0; input < _inputs; ++input ) {
    if(!_in_req[input].empty()) {
      *os << input << " -> [ ";
      for ( RequestList::const_iterator iter = _in_req[input].begin( );
	    iter != _in_req[input].end( ); iter++ ) {
	*os << iter->port << "@" << iter->in_pri << " ";
      }
      *os << "]  ";
    }
  }
  *os << "], output requests = [ ";
  for ( int output = 0; output < _outputs; ++output ) {
    if(!_out_req[output].empty()) {
      *os << output << " -> ";
      *os << "[ ";
      for ( RequestList::const_iterator iter = _out_req[output].begin( );
	    iter != _out_req[output].end( ); iter++ ) {
	*os << iter->port << "@" << iter->out_pri << " ";
      }
      *os << "]  ";
    }
  }
  *os << "]." << endl;
}

//==================================================
// Global allocator allocation function
//==================================================

Allocator *Allocator::NewAllocator( Module *parent, const string& name,
				    const string &alloc_type, 
				    int inputs, int outputs, 
				    Configuration const * const config )
{
  Allocator *a = 0;
  
  string alloc_name;
  string param_str;
  size_t left = alloc_type.find_first_of('(');
  if(left == string::npos) {
    alloc_name = alloc_type;
  } else {
    alloc_name = alloc_type.substr(0, left);
    size_t right = alloc_type.find_last_of(')');
    if(right == string::npos) {
      param_str = alloc_type.substr(left+1);
    } else {
      param_str = alloc_type.substr(left+1, right-left-1);
    }
  }
  if ( alloc_name == "max_size" ) {
    a = new MaxSizeMatch( parent, name, inputs, outputs );
  } else if ( alloc_name == "pim" ) {
    int iters = param_str.empty() ? (config ? config->GetInt("alloc_iters") : 1) : atoi(param_str.c_str());
    a = new PIM( parent, name, inputs, outputs, iters );
  } else if ( alloc_name == "islip" ) {
    int iters = param_str.empty() ? (config ? config->GetInt("alloc_iters") : 1) : atoi(param_str.c_str());
    a = new iSLIP_Sparse( parent, name, inputs, outputs, iters );
  } else if ( alloc_name == "loa" ) {
    a = new LOA( parent, name, inputs, outputs );
  } else if ( alloc_name == "wavefront" ) {
    a = new Wavefront( parent, name, inputs, outputs );
  } else if ( alloc_name == "rr_wavefront" ) {
    a = new Wavefront( parent, name, inputs, outputs, true );
  } else if ( alloc_name == "select" ) {
    int iters = param_str.empty() ? (config ? config->GetInt("alloc_iters") : 1) : atoi(param_str.c_str());
    a = new SelAlloc( parent, name, inputs, outputs, iters );
  } else if (alloc_name == "separable_input_first") {
    string arb_type = param_str.empty() ? (config ? config->GetStr("arb_type") : "round_robin") : param_str;
    a = new SeparableInputFirstAllocator( parent, name, inputs, outputs,
					  arb_type );
  } else if (alloc_name == "separable_output_first") {
    string arb_type = param_str.empty() ? (config ? config->GetStr("arb_type") : "round_robin") : param_str;
    a = new SeparableOutputFirstAllocator( parent, name, inputs, outputs,
					   arb_type );
  }

//==================================================
// Insert new allocators here, add another else if 
//==================================================


  return a;
}

