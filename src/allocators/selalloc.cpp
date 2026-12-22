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
#include <iostream>

#include "selalloc.hpp"
#include "random_utils.hpp"

//#define DEBUG_SELALLOC

SelAlloc::SelAlloc( Module *parent, const string& name,
		    int inputs, int outputs, int iters ) :
  SparseAllocator( parent, name, inputs, outputs )
{
  _iter = iters;

  _gptrs.resize(outputs, 0);
  _aptrs.resize(inputs, 0);
  _outmask.resize(outputs, 0);
}

void SelAlloc::Allocate( )
{
  int input_offset;
  int output_offset;

  RequestList::const_iterator p;
  bool wrapped;

  int max_index;
  int max_pri;

  vector<int> grants(_outputs, -1);

  for ( int iter = 0; iter < _iter; ++iter ) {
    // Grant phase

    for ( int output : _out_occ ) {

      if ( ( _outmatch[output] != -1 ) ||
	   ( _outmask[output] != 0 ) ) {
	continue;
      }

      // A round-robin arbiter between input requests
      input_offset = _gptrs[output];

      p = FindRequest(_out_req[output], input_offset);

      max_index = -1;
      max_pri   = 0;

      wrapped = false;
      while( (!wrapped) || 
	     ( ( p != _out_req[output].end() ) && 
	       ( p->port < input_offset ) ) ) {
	if ( p == _out_req[output].end( ) ) {
	  if ( wrapped ) { break; }
	  // Occupied ports always have requests.
	  p = _out_req[output].begin( );
	  wrapped = true;
	}

	int const input = p->port;

	// we know the output is free (above) and
	// if the input is free, check if request is the
	// highest priority so far
	if ( ( _inmatch[input] == -1 ) &&
	     ( ( p->out_pri > max_pri ) || ( max_index == -1 ) ) ) {
	  max_pri   = p->out_pri;
	  max_index = input;
	}

	p++;
      }   

      if ( max_index != -1 ) { // grant
	grants[output] = max_index;
      }
    }

#ifdef DEBUG_SELALLOC
    cout << "grants: ";
    for ( int i = 0; i < _outputs; ++i ) {
      cout << grants[i] << " ";
    }
    cout << endl;

    cout << "aptrs: ";
    for ( int i = 0; i < _inputs; ++i ) {
      cout << _aptrs[i] << " ";
    }
    cout << endl;
#endif 

    // Accept phase

    for ( int input : _in_occ ) {

      // A round-robin arbiter between output grants
      output_offset = _aptrs[input];

      p = FindRequest(_in_req[input], output_offset);

      max_index = -1;
      max_pri   = 0;

      wrapped = false;
      while( (!wrapped) || 
	     ( ( p != _in_req[input].end() ) && 
	       ( p->port < output_offset ) ) ) {
	if ( p == _in_req[input].end( ) ) {
	  if ( wrapped ) { break; }
	  // Occupied ports always have requests.
	  p = _in_req[input].begin( );
	  wrapped = true;
	}

	int const output = p->port;

	// we know the output is free (above) and
	// if the input is free, check if the highest
	// priroity
	if ( ( grants[output] == input ) && 
	     ( ( p->in_pri > max_pri ) || ( max_index == -1 ) ) ) {
	  max_pri   = p->in_pri;
	  max_index = output;
	}

	p++;
      } 

      if ( max_index != -1 ) {
	// Accept
	int const output = max_index;

	_inmatch[input]   = output;
	_outmatch[output] = input;
	
	// Only update pointers if accepted during the 1st iteration
	if ( iter == 0 ) {
	  _gptrs[output] = ( input + 1 ) % _inputs;
	  _aptrs[input]  = ( output + 1 ) % _outputs;
	}
      }
    }
  }

#ifdef DEBUG_SELALLOC
  cout << "input match: ";
  for ( int i = 0; i < _inputs; ++i ) {
    cout << _inmatch[i] << " ";
  }
  cout << endl;

  cout << "output match: ";
  for ( int j = 0; j < _outputs; ++j ) {
    cout << _outmatch[j] << " ";
  }
  cout << endl;
#endif 
}

void SelAlloc::MaskOutput( int out, int mask )
{
  assert( ( out >= 0 ) && ( out < _outputs ) );
  _outmask[out] = mask;
}

void SelAlloc::PrintRequests( ostream * os ) const
{
  RequestList::const_iterator iter;
  
  if(!os) os = &cout;
  
  *os << "Input requests = [ ";
  for ( int input = 0; input < _inputs; ++input ) {
    *os << input << " -> [ ";
    for ( iter = _in_req[input].begin( ); 
	  iter != _in_req[input].end( ); iter++ ) {
      *os << iter->port << " ";
    }
    *os << "]  ";
  }
  *os << "], output requests = [ ";
  for ( int output = 0; output < _outputs; ++output ) {
    *os << output << " -> ";
    if ( _outmask[output] == 0 ) {
      *os << "[ ";
      for ( iter = _out_req[output].begin( ); 
	    iter != _out_req[output].end( ); iter++ ) {
	*os << iter->port << " ";
      }
      *os << "]  ";
    } else {
      *os << "masked  ";
    }
  }
  *os << "]." << endl;
}

