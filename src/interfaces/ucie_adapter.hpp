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

#ifndef _UCIE_ADAPTER_HPP_
#define _UCIE_ADAPTER_HPP_

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include "module.hpp"
#include "ucie_type.hpp"
#include "ucie_retry_buffer.hpp"

class Configuration;

class UCIeAdapter : public Module {
public:

  UCIeAdapter(Configuration const & config, Module * parent = nullptr,
              string const & name = "adapter");

  // Format 6: after acceptance begins, offer all remaining beats continuously.
  void EvaluateTx(UCIeFdiBeat const * tx_fdi_beat, bool rdi_pl_trdy);
  void EvaluateRx(UCIeRdiBeat const * rx_rdi_beat = nullptr);
  void UpdateTx();
  void UpdateRx();

  bool FdiPlTrdy(bool rdi_pl_trdy) const;
  UCIeRdiBeat const * TxRdiBeat() const;
  UCIeFdiBeat const * RxFdiBeat() const;
  bool FdiPlFlitCancel() const { return _fdi_pl_flit_cancel; }
  bool Active() const;

  void ClearStats();

  uint64_t GetCrcMismatches() const { return _crc_mismatches; }
  uint64_t GetNakFrames() const { return _nak_frames; }
  uint64_t GetReplayEpisodes() const { return _replay_episodes; }
  uint64_t GetReplayTimeouts() const { return _replay_timeouts; }

private:

  enum { FlitBytes = 256, TimeoutFlits = 375 };
  using Bytes = std::array<unsigned char, UCIeBeat::Bytes>;
  using Chunk = UCIeChunk;
  using ReplayBeat = UCIeRetryBuffer::ReplayBeat;

  enum Traffic { Payload, Replay, Nop };
  enum ReplayCommand { Explicit = 0, Ack = 1, Nak = 2 };

  struct AckNak {
    ReplayCommand command;
    int sequence;
  };

  struct TxRetryStatus {
    ReplayCommand command = Explicit;
    int data_sequence = 1;
    int reply_sequence = 0;
    bool allow_data = false;
    bool allow_replay = false;
    bool allow_control = false;
  };

  struct TxBeatControl {
    Traffic traffic = Payload;
    int beat = 0;
    int sequence = 0;
    ReplayCommand command = Explicit;
  };

  struct TxBeat {
    TxBeatControl control;
    Chunk chunk;
  };

  struct TxRetryState {
    enum RecoveryState { Normal, ReplayPending, Replaying };
    enum ReplyState { NoPendingReply, AckPending, NakPending };

    RecoveryState recovery_state = Normal;
    int next_sequence = 1;
    ReplyState reply_state = NoPendingReply;
    int reply_sequence = 255;
    int tail_acks = 0; // Two ACKs after a peer NAK; independent of RX progress.
    bool last_explicit = false;
    int consecutive_naks = 0;
    bool first_replay = false;
    int nak_ignore_sequence = 0;
  };

  struct TxRetryAction {
    std::optional<TxBeatControl> flit_start;
    std::optional<AckNak> reply_ack_nak;
    std::optional<TxRetryState::RecoveryState> recovery_state;
    bool repeat_ack = false;
    std::optional<int> nak_ignore_sequence;
  };

  struct RxHeader {
    ReplayCommand command = Explicit;
    int sequence = 0;
    bool nop = false;
  };

  struct RxBeat {
    Chunk chunk;
    int beat = 0;
    RxHeader header;
  };

  struct RxRetryState {
    enum State { Normal, NakScheduled };

    State state = Normal;
    int expected_sequence = 1;
    bool prefix_kept = false;
    bool first_half_ok = false;
    bool cancel = false; // Cancels the two previously delivered Protocol beats.
    std::optional<AckNak> received_ack_nak;
    std::optional<AckNak> reply_ack_nak;
  };

  struct RxRetryAction {
    bool first_half = false;
    bool is_payload = false;
    bool accepted = false;
    bool cancel = false;
    std::optional<AckNak> received_ack_nak;
    std::optional<AckNak> reply_ack_nak;
  };

  bool _raw_mode;
  bool _retry_enable;
  int _tx_window;
  int _max_retry_attempts;
  int _link_bytes_per_cycle;
  int _nak_ignore_window;
  bool _rdi_pl_trdy = true;

  TxBeatControl _tx_packer_context;
  int _tx_packer_implicit = 255;
  std::optional<TxBeatControl> _tx_packer_prepared;

  uint16_t _tx_crc_remainder = 0;
  std::optional<TxBeat> _tx_crc_prepared, _tx_crc_output;
  uint64_t _nak_frames = 0;

  TxRetryState _tx_retry;
  TxRetryAction _tx_retry_action;
  int64_t _nak_ignore_remaining_bytes = 0;
  int _timeout_progress_bytes = 0;
  int64_t _replay_count = 0; // +2 per replay episode.
  bool _replay_timeout = false;
  uint64_t _replay_episodes = 0;
  uint64_t _replay_timeouts = 0;

  int _rx_unpacker_phase = 0;
  RxHeader _rx_unpacker_header;
  std::optional<RxBeat> _rx_unpacker_prepared, _rx_unpacker_output;

  uint16_t _rx_crc_remainder = 0;
  std::optional<bool> _rx_crc_prepared, _rx_crc_output;
  uint64_t _crc_mismatches = 0;

  RxRetryState _rx_retry;
  std::optional<RxRetryAction> _rx_retry_action;
  int _rx_retry_implicit = 255;

  UCIeFdiBeat _rx_fdi_beat;
  bool _fdi_pl_valid = false;
  bool _fdi_pl_flit_cancel = false;

  UCIeRetryBuffer _retry_buffer;
  int _retry_buffer_latency;
  int _replay_delay = -1;
  bool _replay_ready = false;

  static uint16_t _Crc(Bytes const & data, bool second, uint16_t crc = 0);

  std::optional<Traffic> _TxSelectTraffic(TxRetryStatus const & status,
                                        bool replay_ready, bool has_input = true) const;
  TxRetryStatus _TxRetryStatus() const;
  bool _InInitialNakRun() const;
  bool _TxRetryBufferReady() const;
  RxBeat const * _RxUnpackerOutput() const;
  std::optional<bool> _RxCrcOutput() const;
  bool _RxRetryCancel() const;

  std::optional<TxBeat> _TxPackerEvaluate(UCIeFdiBeat const * input);
  bool _TxCrcEvaluate(std::optional<TxBeat> const & pack);
  void _TxRetryControlEvaluate(std::optional<TxBeat> const & pack,
                               UCIeFdiBeat const * input, bool flit_sent);
  RxBeat const * _RxUnpackerEvaluate(UCIeRdiBeat const * input);
  void _RxCrcEvaluate(RxBeat const * input);
  void _RxRetryControlEvaluate(RxBeat const * input, std::optional<bool> crc_error);
  void _RxOutputEvaluate(RxBeat const * input, bool fdi_pl_flit_cancel);

  void _TxRetryBufferEvaluate();

  void _TxPackerUpdate();
  void _TxCrcUpdate();
  void _TxRetryControlUpdate();
  void _RxUnpackerUpdate();
  void _RxCrcUpdate();
  void _RxRetryControlUpdate();
  void _RxOutputUpdate();
  void _TxRetryBufferUpdate();
};

#endif
