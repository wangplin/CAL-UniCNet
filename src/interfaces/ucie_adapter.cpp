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

#include "ucie_adapter.hpp"

#include <algorithm>
#include <cassert>
#include <utility>

#include "config_utils.hpp"
#include "misc_utils.hpp"

UCIeAdapter::UCIeAdapter(Configuration const & config, Module * parent,
                         string const & name)
  : Module(parent, name), _retry_buffer(config, this, "retry_buffer")
{
  int const format = config.GetInt("ucie_flit_format");
  assert(format == 1 || format == 5 || format == 6);
  _raw_mode = format == 1;

  _retry_enable = !_raw_mode && config.GetInt("ucie_retry_enable");

  _max_retry_attempts = config.GetInt("ucie_max_retry_attempts");
  assert(_max_retry_attempts == -1 || _max_retry_attempts > 0);

  _tx_window = std::min({config.GetInt("ucie_retry_window"),
                       config.GetInt("ucie_retry_buffer_size"), 127});
  assert(_tx_window > 0);

  _retry_buffer_latency = config.GetInt("ucie_retry_buffer_latency");

  _nak_ignore_window = config.GetInt("ucie_nak_ignore_window");

  _link_bytes_per_cycle = ucie_link_bytes_per_cycle(
    config.GetInt("ucie_active_lanes"), config.GetInt("ucie_data_rate"));
}

void UCIeAdapter::EvaluateTx(
  UCIeFdiBeat const * tx_fdi_beat, bool rdi_pl_trdy)
{
  _rdi_pl_trdy = rdi_pl_trdy;
  std::optional<TxBeat> const pack = _TxPackerEvaluate(tx_fdi_beat);

  bool const flit_sent = _TxCrcEvaluate(pack);
  _TxRetryControlEvaluate(pack, tx_fdi_beat, flit_sent);
  _TxRetryBufferEvaluate();
}

void UCIeAdapter::EvaluateRx(UCIeRdiBeat const * rx_rdi_beat)
{
  RxBeat const * const unpacked = _RxUnpackerEvaluate(rx_rdi_beat);
  _RxCrcEvaluate(unpacked);

  _RxRetryControlEvaluate(_RxUnpackerOutput(), _RxCrcOutput());
  _RxOutputEvaluate(_RxUnpackerOutput(), _RxRetryCancel());
}

void UCIeAdapter::UpdateTx()
{
  _TxPackerUpdate();
  _TxCrcUpdate();
  _TxRetryControlUpdate();
  _TxRetryBufferUpdate();
}

void UCIeAdapter::UpdateRx()
{
  _RxUnpackerUpdate();
  _RxCrcUpdate();
  _RxRetryControlUpdate();
  _RxOutputUpdate();
}

//------------------------------------------------------------------------------
// TX Packer
//------------------------------------------------------------------------------

std::optional<UCIeAdapter::Traffic> UCIeAdapter::_TxSelectTraffic(
  TxRetryStatus const & status, bool replay_ready, bool has_input) const
{
  if(_raw_mode) {
    if(has_input) return Payload;
    return std::nullopt;
  }
  if(_tx_packer_context.beat) return _tx_packer_context.traffic;
  if(status.allow_replay && replay_ready) return Replay;
  if(status.allow_data && has_input) {
    return status.command != Explicit &&
      status.data_sequence != ucie_seq_increment(_tx_packer_implicit) ? Nop : Payload;
  }
  if(status.allow_control) return Nop;
  return std::nullopt;
}

bool UCIeAdapter::FdiPlTrdy(bool rdi_pl_trdy) const
{
  return rdi_pl_trdy &&
    _TxSelectTraffic(_TxRetryStatus(), _TxRetryBufferReady()) == Payload;
}

std::optional<UCIeAdapter::TxBeat> UCIeAdapter::_TxPackerEvaluate(
  UCIeFdiBeat const * input)
{
  _tx_packer_prepared.reset();
  if(!_rdi_pl_trdy) return std::nullopt;

  TxBeat pack;

  if(_raw_mode) {
    if(!input) return std::nullopt;
    pack.control.traffic = Payload;
    pack.chunk = *input;
    return pack;
  }

  TxBeatControl & selected = pack.control;
  bool const replay_ready = _TxRetryBufferReady();
  int header_sequence = 0;

  if(_tx_packer_context.beat) {
    selected = _tx_packer_context;
  } else {
    TxRetryStatus const status = _TxRetryStatus();
    std::optional<Traffic> const traffic = _TxSelectTraffic(status, replay_ready, input != nullptr);
    if(!traffic) return std::nullopt;
    selected.traffic = *traffic;

    if(selected.traffic == Payload) {
      selected.sequence = _retry_enable ? status.data_sequence : 0;
    } else if(selected.traffic == Nop) {
      selected.sequence = status.command == Explicit ?
        ucie_seq_decrement(status.data_sequence) : status.reply_sequence;
    }

    selected.command = status.command;
    header_sequence = status.reply_sequence;
  }

  if(selected.traffic == Payload) {
    if(!input) {
      Error("UCIe FDI input missing during a Flit transfer.");
    }
    if(selected.beat == 0 && !(input->data[0] & 0xc0)) {
      Error("UCIe Streaming payload requires a nonzero PID.");
    }

    pack.chunk = *input;
  } else if(selected.traffic == Replay) {
    assert(replay_ready);
    ReplayBeat replay = _retry_buffer.ReadBeat();
    if(selected.beat == 0) selected.sequence = replay.sequence;
    assert(replay.beat == selected.beat);
    assert(replay.sequence == selected.sequence);
    pack.chunk = std::move(replay.chunk);
  }

  if(selected.beat == 0) {
    if(selected.command == Explicit) header_sequence = selected.sequence;
    pack.chunk.data[0] = (pack.chunk.data[0] & 0xc0) | (header_sequence >> 4);
    pack.chunk.data[1] = (selected.command << 4) | (header_sequence & 0x0f);

    if(selected.command != Explicit && selected.traffic != Nop) {
      assert(selected.sequence == ucie_seq_increment(_tx_packer_implicit));
    }
  }

  _tx_packer_prepared = selected;
  return pack;
}

void UCIeAdapter::_TxPackerUpdate()
{
  if(!_tx_packer_prepared) return;
  TxBeatControl const & selected = *_tx_packer_prepared;
  if(selected.beat == 0 &&
     (selected.command == Explicit || selected.traffic != Nop)) {
    _tx_packer_implicit = selected.sequence;
  }
  TxBeatControl & context = _tx_packer_context;
  context = selected;
  context.beat = (selected.beat + 1) & 3;
}

//------------------------------------------------------------------------------
// TX CRC
//------------------------------------------------------------------------------

bool UCIeAdapter::_TxCrcEvaluate(std::optional<TxBeat> const & pack)
{
  _tx_crc_prepared.reset();

  bool const flit_sent = _rdi_pl_trdy && _tx_crc_output &&
    _tx_crc_output->control.beat == 3;

  if(!_rdi_pl_trdy || !pack) return flit_sent;

  _tx_crc_prepared = pack;
  TxBeat & prepared = *_tx_crc_prepared;

  if(!_raw_mode) {
    Bytes & data = prepared.chunk.data;
    if(prepared.control.beat % 2 == 0) {
      _tx_crc_remainder = _Crc(data, false);
    } else {
      // Complete the 128B half-Flit CRC.
      uint16_t const crc = _Crc(data, true, _tx_crc_remainder);
      data[62] = crc & 0xff;
      data[63] = crc >> 8;
      _tx_crc_remainder = 0;
    }
  }

  return flit_sent;
}

void UCIeAdapter::_TxCrcUpdate()
{
  if(!_rdi_pl_trdy) return;

  if(_tx_crc_output && _tx_crc_output->control.beat == 0 &&
     _tx_crc_output->control.command == Nak) ++_nak_frames;

  _tx_crc_output = std::move(_tx_crc_prepared);
}

//------------------------------------------------------------------------------
// TX Retry Control
//------------------------------------------------------------------------------

UCIeAdapter::TxRetryStatus UCIeAdapter::_TxRetryStatus() const
{
  TxRetryStatus status;

  status.data_sequence = _tx_retry.next_sequence;
  status.reply_sequence = _tx_retry.reply_sequence;

  status.allow_data = _tx_retry.recovery_state == TxRetryState::Normal;

  if(!_retry_enable) return status;

  status.allow_data = status.allow_data &&
    _retry_buffer.GetOccupancy() < _tx_window;

  bool const nak = _tx_retry.reply_state == TxRetryState::NakPending;

  // PCIe 6.2 4.2.3.4.2.1.3: do not interrupt the initial three-NAK run
  // with an explicit sequence command while NAK remains scheduled.
  bool const nak_run = _InInitialNakRun();

  // UCIe 2.0 3.8: alternate explicit sequence and ACK/NAK commands, subject
  // to replay priorities. Repeat explicit commands only without feedback
  // or recovery work.
  bool const explicit_command = !nak_run &&
    (!_tx_retry.last_explicit ||
     (_tx_retry.reply_state == TxRetryState::NoPendingReply &&
      !_tx_retry.tail_acks &&
      _tx_retry.recovery_state == TxRetryState::Normal &&
      !_tx_retry.nak_ignore_sequence));

  status.command = explicit_command ? Explicit : nak ? Nak : Ack;

  // PCIe 6.2 4.2.3.4.2.1.3: begin replay with an explicit sequence command.
  status.allow_replay = _tx_retry.recovery_state == TxRetryState::Replaying &&
    (!_tx_retry.first_replay ||
     explicit_command);

  // An ACK/NAK NOP can separate explicit commands before replay.
  // A remembered NAK sequence alone does not request traffic.
  status.allow_control = _tx_retry.tail_acks ||
    _tx_retry.reply_state != TxRetryState::NoPendingReply ||
    (_tx_retry.recovery_state == TxRetryState::Replaying &&
     _tx_retry.first_replay &&
     _tx_retry.last_explicit);

  return status;
}

bool UCIeAdapter::_InInitialNakRun() const
{
  return _tx_retry.reply_state == TxRetryState::NakPending &&
    _tx_retry.consecutive_naks > 0 && _tx_retry.consecutive_naks < 3;
}

void UCIeAdapter::_TxRetryControlEvaluate(std::optional<TxBeat> const & pack,
                                        UCIeFdiBeat const * input, bool flit_sent)
{
  _tx_retry_action = TxRetryAction();
  _replay_timeout = false;
  bool ack_nak_progress = false;
  if(!_retry_enable) return;

  TxRetryAction & action = _tx_retry_action;
  _nak_ignore_remaining_bytes =
    std::max<int64_t>(_nak_ignore_remaining_bytes - _link_bytes_per_cycle, 0);

  // UCIe 2.0 3.8: replay timeout also counts idle Flit Times in Active.
  if(_retry_buffer.GetOccupancy()) {
    int const advance = flit_sent ?
      FlitBytes - _timeout_progress_bytes % FlitBytes :
      _link_bytes_per_cycle;
    _timeout_progress_bytes = std::min(511 * FlitBytes, _timeout_progress_bytes + advance);
  }

  bool const flit_boundary = _tx_packer_context.beat == 0;
  bool last_replay_beat = false;
  if(pack) {
    TxBeatControl const & selected = pack->control;
    if(selected.traffic == Replay) last_replay_beat = !_retry_buffer.IsReplaying();

    if(selected.beat == 0) {
      action.flit_start = selected;

      if(selected.traffic != Nop && selected.command == Explicit &&
         _tx_retry.nak_ignore_sequence &&
         selected.sequence == ucie_seq_increment(_tx_retry.nak_ignore_sequence)) {
        _nak_ignore_remaining_bytes = int64_t(_nak_ignore_window) * FlitBytes;
      }
    }
  }

  std::optional<AckNak> const received_ack_nak = _rx_retry.received_ack_nak;
  bool const received_ack = received_ack_nak && received_ack_nak->command == Ack;
  if(received_ack_nak) {
    ack_nak_progress = _retry_buffer.Acknowledge(received_ack_nak->sequence) != 0;
    if(ack_nak_progress) {
      _timeout_progress_bytes = 0;
      _replay_count = 0;
    }
  }

  bool const outstanding = _retry_buffer.GetOccupancy() != 0;
  bool nak_requires_replay = false;
  if(received_ack_nak) {
    int const sequence = received_ack_nak->sequence;
    if(received_ack || sequence != _tx_retry.nak_ignore_sequence) {
      action.nak_ignore_sequence = 0;
      _nak_ignore_remaining_bytes = 0;
    }
    if(!received_ack) {
      // PCIe 6.2 4.2.3.4.2.1.4: if Nak N == NEXT_TX_FLIT_SEQ_NUM - 1,
      // set NAK_IGNORE_FLIT_SEQ_NUM to N, even if N+1 is not stored yet.
      if(sequence == ucie_seq_decrement(_tx_retry.next_sequence)) {
        action.nak_ignore_sequence = sequence;
      } else {
        nak_requires_replay = outstanding && _nak_ignore_remaining_bytes == 0;
      }
      // UCIe 3.8 recommends two ACKs after receiving a NAK.
      action.repeat_ack = true;
    }
  }

  action.reply_ack_nak = _rx_retry.reply_ack_nak;

  // Same-sequence ACK merging is intentionally disabled: process feedback in
  // event order instead, accepting the extra ACK it can prepare.
  // if(action.flit_start && action.flit_start->command == Ack &&
  //    action.reply_ack_nak && action.reply_ack_nak->command == Ack &&
  //    action.reply_ack_nak->sequence == _tx_retry.reply_sequence) {
  //   action.reply_ack_nak.reset();
  // }

  switch(_tx_retry.recovery_state) {
  case TxRetryState::Normal:
    if(nak_requires_replay) {
      action.recovery_state = TxRetryState::ReplayPending;
      action.nak_ignore_sequence = received_ack_nak->sequence;
    } else if(_timeout_progress_bytes >= TimeoutFlits * FlitBytes &&
              outstanding) {
      action.recovery_state = TxRetryState::ReplayPending;
      _timeout_progress_bytes = 0;
      _replay_timeout = true;
    }
    break;

  case TxRetryState::ReplayPending:
    if(!outstanding || (received_ack && ack_nak_progress)) {
      action.recovery_state = TxRetryState::Normal;
    } else if(flit_boundary && _rdi_pl_trdy &&
              !_InInitialNakRun()) {
      if(_max_retry_attempts != -1 && _replay_count / 2 >= _max_retry_attempts) {
        Error("UCIe maximum retry attempts exceeded.");
      }
      // UCIe 2.0 3.8 recommends PCIe 6.2 4.2.3.4.2.1.7 for <=32 GT/s:
      // increment FLIT_REPLAY_NUM by 2 when a standard replay starts.
      _replay_count += 2;
      action.recovery_state = TxRetryState::Replaying;
    }
    break;

  case TxRetryState::Replaying:
    // ACK must not interrupt replay.
    if(last_replay_beat) {
      action.recovery_state = TxRetryState::Normal;
    }
    break;
  }
  if(action.recovery_state == TxRetryState::Replaying) _retry_buffer.BeginReplay();
  if(pack && pack->control.traffic == Payload) {
    assert(input);
    _retry_buffer.AddBeat(pack->control.sequence,
      {input->data, pack->chunk.payload});
  }
}

void UCIeAdapter::_TxRetryControlUpdate()
{
  _replay_episodes += _tx_retry_action.recovery_state == TxRetryState::Replaying;
  _replay_timeouts += _replay_timeout;
  if(!_retry_enable) return;

  TxRetryAction const & action = _tx_retry_action;
  TxRetryState & retry = _tx_retry;

  if(action.flit_start) {
    TxBeatControl const & started = *action.flit_start;
    retry.last_explicit = started.command == Explicit;

    retry.consecutive_naks = started.command == Nak ?
      std::min(3, retry.consecutive_naks + 1) : 0;

    if(started.traffic == Replay) retry.first_replay = false;
    if(started.traffic == Payload) retry.next_sequence = ucie_seq_increment(retry.next_sequence);

    if(started.command == Ack) {
      if(retry.reply_state == TxRetryState::AckPending)
        retry.reply_state = TxRetryState::NoPendingReply;
      if(retry.tail_acks) --retry.tail_acks;
    }
  }

  if(_replay_timeout) {
    retry.last_explicit = false;
    retry.consecutive_naks = 0;
  }

  if(action.reply_ack_nak) {
    retry.reply_sequence = action.reply_ack_nak->sequence;
    retry.reply_state = action.reply_ack_nak->command == Ack ?
      TxRetryState::AckPending : TxRetryState::NakPending;
  }
  if(action.repeat_ack) retry.tail_acks = 2;

  if(action.nak_ignore_sequence) retry.nak_ignore_sequence = *action.nak_ignore_sequence;

  if(action.recovery_state) {
    retry.recovery_state = *action.recovery_state;
    retry.first_replay = retry.recovery_state == TxRetryState::Replaying;
  }
}

//------------------------------------------------------------------------------
// TX RetryBuffer
//------------------------------------------------------------------------------

void UCIeAdapter::_TxRetryBufferEvaluate()
{
  if(!_retry_buffer.IsReplaying()) {
    _replay_delay = -1;
  } else if(_replay_delay < 0) {
    _replay_delay = _retry_buffer_latency;
  } else if(_replay_delay > 0) {
    --_replay_delay;
  }
}

void UCIeAdapter::_TxRetryBufferUpdate()
{
  _replay_ready = _replay_delay == 0;
}

bool UCIeAdapter::_TxRetryBufferReady() const
{
  return _replay_ready && _retry_buffer.IsReplaying();
}

//------------------------------------------------------------------------------
// RX Unpacker
//------------------------------------------------------------------------------

UCIeAdapter::RxBeat const * UCIeAdapter::_RxUnpackerEvaluate(
  UCIeRdiBeat const * input)
{
  _rx_unpacker_prepared.reset();
  if(!input) return nullptr;

  RxBeat & received = _rx_unpacker_prepared.emplace();
  received.header = _rx_unpacker_header;
  received.chunk = *input;

  if(!_raw_mode) {
    received.beat = _rx_unpacker_phase;
    if(received.beat == 0) {
      received.header.sequence = ((input->data[0] & 0x0f) << 4) |
        (input->data[1] & 0x0f);
      received.header.command = ReplayCommand((input->data[1] >> 4) & 0x03);
      received.header.nop = (input->data[0] & 0xc0) == 0;
    }
  }
  return &received;
}

void UCIeAdapter::_RxUnpackerUpdate()
{
  if(_rx_unpacker_prepared && !_raw_mode) {
    RxBeat const & received = *_rx_unpacker_prepared;
    _rx_unpacker_phase = (received.beat + 1) & 3;
    if(received.beat == 0) _rx_unpacker_header = received.header;
  }
  _rx_unpacker_output = std::move(_rx_unpacker_prepared);
}

UCIeAdapter::RxBeat const * UCIeAdapter::_RxUnpackerOutput() const
{
  return _rx_unpacker_output ? &*_rx_unpacker_output : nullptr;
}

//------------------------------------------------------------------------------
// RX CRC
//------------------------------------------------------------------------------

void UCIeAdapter::_RxCrcEvaluate(
  RxBeat const * input)
{
  _rx_crc_prepared.reset();
  if(!input || _raw_mode) return;

  if(input->beat % 2 == 0) {
    _rx_crc_remainder = _Crc(input->chunk.data, false);
    return;
  }

  // The second beat carries the half-Flit CRC.
  Bytes const & data = input->chunk.data;
  uint16_t const received_crc = data[62] | (data[63] << 8);
  uint16_t const calculated_crc = _Crc(data, true, _rx_crc_remainder);

  _rx_crc_prepared = received_crc != calculated_crc;
  if(!_retry_enable && *_rx_crc_prepared) {
    Error("UCIe unrecoverable RX error with Retry disabled.");
  }
}

void UCIeAdapter::_RxCrcUpdate()
{
  _crc_mismatches += _rx_crc_output.value_or(false);
  _rx_crc_output = _rx_crc_prepared;
}

std::optional<bool> UCIeAdapter::_RxCrcOutput() const
{
  return _rx_crc_output;
}

//------------------------------------------------------------------------------
// RX Retry Control
//------------------------------------------------------------------------------

void UCIeAdapter::_RxRetryControlEvaluate(
  RxBeat const * input, std::optional<bool> crc_error)
{
  _rx_retry_action.reset();
  if(!_retry_enable || !crc_error.has_value()) return;
  assert(input);
  assert(input->beat == 1 || input->beat == 3);

  RxRetryAction & action = _rx_retry_action.emplace();
  action.first_half = input->beat == 1;
  action.is_payload = !input->header.nop;
  bool const error = *crc_error;

  // A corrupt first half advances the implicit sequence without using its Header.
  if(error) {
    if(action.first_half) {
      _rx_retry_implicit = ucie_seq_increment(_rx_retry_implicit);
    }

    action.cancel = action.is_payload;
    action.reply_ack_nak = AckNak{Nak, ucie_seq_decrement(_rx_retry.expected_sequence)};
    _rx_retry.state = RxRetryState::NakScheduled;
  } else {
    if(!action.first_half) {
      action.accepted = _rx_retry.first_half_ok;
      action.cancel = action.is_payload && !action.accepted;
      if(action.is_payload && action.accepted) {
        action.reply_ack_nak = AckNak{Ack, _rx_retry_implicit};
        _rx_retry.state = RxRetryState::Normal;
      }
    } else {
      RxHeader const & header = input->header;
      if(header.command > Nak) {
        Error("UCIe reserved replay command is unsupported.");
      }

      if(header.command == Explicit) {
        if(header.sequence == 0) {
          if(action.is_payload) Error("UCIe invalid explicit payload sequence number.");
          return; // All-zero/IDLE header: discard.
        }
        _rx_retry_implicit = header.sequence;
      } else {
        // ACK/NAK feedback and payload sequence are independent.
        action.received_ack_nak = AckNak{header.command, header.sequence};
        if(action.is_payload) _rx_retry_implicit = ucie_seq_increment(_rx_retry_implicit);
      }

      int const last_accepted = ucie_seq_decrement(_rx_retry.expected_sequence);

      switch(_rx_retry.state) {
      case RxRetryState::Normal:
        if(_rx_retry_implicit == _rx_retry.expected_sequence) {
          action.accepted = true;
          if(action.is_payload) {
            // Do not deliver the retained first half twice.
            action.cancel = _rx_retry.prefix_kept;
          } else {
            // Control at the expected payload sequence indicates missing data.
            action.reply_ack_nak = AckNak{Nak, last_accepted};
            _rx_retry.state = RxRetryState::NakScheduled;
          }
        } else {
          action.cancel = action.is_payload;
          if(ucie_seq_distance(_rx_retry.expected_sequence, _rx_retry_implicit) > 127) {
            // Missing payload: request replay.
            action.reply_ack_nak = AckNak{Nak, last_accepted};
            _rx_retry.state = RxRetryState::NakScheduled;
          } else if(action.is_payload) {
            // Duplicate payload: repeat the ACK.
            action.reply_ack_nak = AckNak{Ack, last_accepted};
          }
        }
        break;

      case RxRetryState::NakScheduled:
        // Resume reception only with an explicit sequence.
        if(header.command == Explicit) {
          action.accepted = (_rx_retry_implicit == _rx_retry.expected_sequence);
          if(!action.is_payload && _rx_retry_implicit == last_accepted) {
            _rx_retry.state = RxRetryState::Normal;
            action.reply_ack_nak = AckNak{Ack, last_accepted};
          }
        }
        action.cancel = action.is_payload && (!action.accepted || _rx_retry.prefix_kept);
        break;
      }
    }
  }
}

void UCIeAdapter::_RxRetryControlUpdate()
{
  if(!_rx_retry_action) {
    _rx_retry.received_ack_nak.reset();
    _rx_retry.reply_ack_nak.reset();
    _rx_retry.cancel = false;
    return;
  }

  RxRetryAction const & action = *_rx_retry_action;
  _rx_retry.received_ack_nak = action.received_ack_nak;
  _rx_retry.reply_ack_nak = action.reply_ack_nak;
  _rx_retry.cancel = action.cancel;

  if(action.first_half) {
    _rx_retry.first_half_ok = action.accepted;
    if(action.is_payload && action.accepted) _rx_retry.prefix_kept = true;
  } else {
    if(action.is_payload && action.accepted) {
      _rx_retry.expected_sequence = ucie_seq_increment(_rx_retry.expected_sequence);
      _rx_retry.prefix_kept = false;
    }
  }
}

bool UCIeAdapter::_RxRetryCancel() const
{
  return _rx_retry.cancel;
}

//------------------------------------------------------------------------------
// RX Output
//------------------------------------------------------------------------------

void UCIeAdapter::_RxOutputEvaluate(RxBeat const * input,
                                  bool fdi_pl_flit_cancel)
{
  // Cancellation is independent of this beat's data validity.
  _fdi_pl_flit_cancel = fdi_pl_flit_cancel;

  _fdi_pl_valid = input && (_raw_mode || !input->header.nop);
  if(!_fdi_pl_valid) return;

  _rx_fdi_beat = input->chunk;
}

void UCIeAdapter::_RxOutputUpdate()
{
  _fdi_pl_valid = false;

  _rx_fdi_beat.payload.reset();
}

//------------------------------------------------------------------------------
// Interface queries
//------------------------------------------------------------------------------

UCIeRdiBeat const * UCIeAdapter::TxRdiBeat() const
{
  return _tx_crc_output ? &_tx_crc_output->chunk : nullptr;
}

UCIeFdiBeat const * UCIeAdapter::RxFdiBeat() const
{
  return _fdi_pl_valid ? &_rx_fdi_beat : nullptr;
}

void UCIeAdapter::ClearStats()
{
  _crc_mismatches = 0;
  _nak_frames = 0;
  _replay_episodes = 0;
  _replay_timeouts = 0;
}

bool UCIeAdapter::Active() const
{
  bool const tx_active =
    _tx_packer_context.beat ||
    _tx_crc_output.has_value() ||
    _tx_retry.tail_acks ||
    _tx_retry.reply_state != TxRetryState::NoPendingReply ||
    _tx_retry.recovery_state != TxRetryState::Normal ||
    _replay_timeout ||
    _retry_buffer.GetOccupancy() ||
    _retry_buffer.IsReplaying();

  bool const rx_active =
    _rx_unpacker_phase ||
    _rx_unpacker_output.has_value() ||
    _rx_crc_output.has_value() ||
    _rx_retry.prefix_kept ||
    _rx_retry.received_ack_nak ||
    _rx_retry.reply_ack_nak ||
    _rx_retry.cancel ||
    _fdi_pl_valid ||
    _fdi_pl_flit_cancel;

  return tx_active || rx_active;
}

//------------------------------------------------------------------------------
// Helpers
//------------------------------------------------------------------------------

uint16_t UCIeAdapter::_Crc(Bytes const & data, bool second, uint16_t crc)
{
  // UCIe 2.0 3.7: CRC calculation.
  static constexpr std::array<std::array<uint16_t, 256>, 16> table = [] {
    std::array<std::array<uint16_t, 256>, 16> t = {};
    for(unsigned value = 0; value < 256; ++value) {
      unsigned value_crc = value;
      for(int bit = 0; bit < 8; ++bit) {
        value_crc = (value_crc >> 1) ^ ((value_crc & 1) ? 0xa001 : 0);
      }
      t[0][value] = value_crc;
    }
    for(int byte = 1; byte < 16; ++byte) {
      for(unsigned value = 0; value < 256; ++value) {
        unsigned value_crc = t[byte - 1][value];
        t[byte][value] = (value_crc >> 8) ^ t[0][value_crc & 0xff];
      }
    }
    return t;
  }();
  for(int base = 0; base < 64; base += 16) {
    unsigned next = 0;
    for(int byte = 0; byte < 16; ++byte) {
      unsigned value = second && base + byte >= 62 ? 0 : data[base + byte];
      if(byte < 2) value ^= (crc >> (8 * byte)) & 0xff;
      next ^= table[15 - byte][value];
    }
    crc = next;
  }
  if(second) {
    crc = ((crc & 0x5555) << 1) | ((crc >> 1) & 0x5555);
    crc = ((crc & 0x3333) << 2) | ((crc >> 2) & 0x3333);
    crc = ((crc & 0x0f0f) << 4) | ((crc >> 4) & 0x0f0f);
    crc = ((crc & 0x00ff) << 8) | (crc >> 8);
  }
  return crc;
}
