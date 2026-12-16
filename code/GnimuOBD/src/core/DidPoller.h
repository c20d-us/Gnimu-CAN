// Gnimu-CAN - vehicle CAN telemetry over BLE
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "CanFrame.h"
#include "IsoTp.h"
#include "Obd2.h"
#include "ObdPoller.h"
#include "Uds.h"

namespace gnimu {

struct DidPollerConfig {
  uint32_t timeoutMs;      // a request unanswered this long has timed out
  uint32_t retryMs;        // a DID out of the rotation is asked for alone this often
  uint8_t silentAfter;     // missed answers in a row: silent in a pair, out of the rotation alone
  uint8_t fallBackAfter;   // failed requests for several DIDs in a row before one DID per request
};

// How 0x22 polling is going this session.
struct DidStats {
  bool singles;        // fell back: one DID per request for the rest of the session
  uint32_t requests;
  uint32_t replies;    // complete, split replies
  uint32_t timeouts;   // requests unanswered after timeoutMs
  uint32_t malformed;  // replies that didn't reassemble or split
  uint32_t refused;    // requests answered "not supported"
};

// One DID and what polling has found. The states are ObdPoller's, meaning
// here: Off (not scheduled: every 0), Unknown (not yet asked for alone this session),
// Unsupported (out of the rotation: unanswered alone, asked again every
// retryMs), Refused (answered "not supported": dropped for the session),
// Polling (in the rotation), Silent (in the rotation, but left out of the
// last replies; it keeps its turns).
struct DidChannel {
  uint16_t did;
  uint8_t bytes;   // data bytes in its reply
  uint32_t every;  // its period in the schedule's ticks; 0: not scheduled
  ChannelState state;
  uint32_t requests;
  uint32_t replies;
  uint32_t misses;  // requests that came back without it, or not at all
  uint8_t missesInRow;
  bool valid;  // at least one reply since polling started
  uint32_t lastReplyMs;
  uint8_t data[uds::kMaxDidBytes];  // the latest reply's data
  uint32_t replyMsTotal;  // request to reply, summed over the replies
  uint32_t replyMsMax;

  bool asked() const { return state == ChannelState::Polling || state == ChannelState::Silent; }
  // Out of the rotation, waiting to be asked for alone.
  bool waiting() const { return state == ChannelState::Unknown || state == ChannelState::Unsupported; }
};

// Polls a vehicle profile's 0x22 DIDs (docs/architecture.md, Vehicle
// profiles) on the one schedule (core/PollTicks.h), which says which DIDs go
// in each request (sendDids()), up to the ECU's DIDs per request, one
// request in flight between it and Mode 0x01.
//
// A DID is in the rotation only once it has answered alone. One that isn't
// is asked for alone (joinDue()), after the tick's other requests: at once
// when the session starts, then every retryMs until it answers. In the
// rotation, a DID asked for alone (after the fall back, or the only one due)
// that goes unanswered silentAfter times in a row leaves it again. A DID
// left out of a reply silentAfter times in a row is marked silent and keeps
// its turns: it costs nothing. A request for several DIDs that times out, is
// malformed or refused counts against asking for several at once, since
// each DID answered alone; after fallBackAfter in a row, the DIDs go one per
// request for the rest of the session (takeFellBack). "Not supported" to a
// DID alone drops it for the session.
//
// Requests go to sendId (0x7DF on the M2, as Mode 0x01 found it); replies
// come from physicalId + 8, and flow control goes to physicalId. Its
// failures never touch Mode 0x01's own rules. Pure logic: the caller sends
// the frames it returns and feeds back what arrives.
template <size_t MaxChannels>
class DidPoller {
  static_assert(MaxChannels > 0 && MaxChannels < 255, "DidPoller: 1 to 254 channels");

 public:
  // The DIDs to poll, `n` of them: their decoders (the DID, its data length
  // and its period in ticks).
  DidPoller(const uds::DidDecoder* decoders, size_t n, const DidPollerConfig& c) : c_(c) { setTables(decoders, n); }

  // New DIDs, for the next start(): a vehicle profile's. Stops polling.
  void setTables(const uds::DidDecoder* decoders, size_t n) {
    stop();
    n_ = n < MaxChannels ? n : MaxChannels;
    for (size_t i = 0; i < n_; i++) {
      ch_[i] = DidChannel();
      ch_[i].did = decoders[i].did;
      ch_[i].bytes = decoders[i].bytes <= uds::kMaxDidBytes ? decoders[i].bytes : uds::kMaxDidBytes;
      ch_[i].every = decoders[i].every;
      ch_[i].state = ChannelState::Off;
    }
  }

  // A new vehicle session: the ECU's physical request ID (replies come from
  // it + 8, flow control goes to it) and the ID requests go to. Clears
  // everything learned before. Every DID asks to join at once.
  void start(uint32_t physicalId, uint32_t sendId, uint32_t nowMs) {
    physicalId_ = physicalId;
    sendId_ = sendId;
    stats_ = DidStats();
    active_ = n_ > 0;
    inFlight_ = flowControl_ = fellBack_ = false;
    failuresInRow_ = 0;
    lastAnyReplyMs_ = nowMs;
    for (size_t i = 0; i < n_; i++) {
      DidChannel& c = ch_[i];
      c.state = c.every > 0 ? ChannelState::Unknown : ChannelState::Off;
      c.requests = c.replies = c.misses = 0;
      c.missesInRow = 0;
      c.valid = false;
      c.lastReplyMs = 0;
      memset(c.data, 0, sizeof(c.data));
      c.replyMsTotal = c.replyMsMax = 0;
      askAloneMs_[i] = nowMs;
    }
  }

  // The vehicle session ended: nothing more to send until start().
  void stop() { active_ = inFlight_ = flowControl_ = false; }

  // Mode 0x01 changed where it sends (to 0x7DF, after its physical requests
  // went unanswered): 0x22 follows.
  void setSendId(uint32_t sendId) { sendId_ = sendId; }

  // In the rotation: answered alone, and not refused. Its turns on the
  // schedule are asked.
  bool inRotation(size_t i) const { return active_ && i < n_ && ch_[i].asked(); }
  // The DID due to be asked for alone now, to join the rotation; n if none.
  size_t joinDue(uint32_t nowMs) const {
    if (!active_) return n_;
    for (size_t i = 0; i < n_; i++) {
      if (!ch_[i].waiting() || static_cast<int32_t>(nowMs - askAloneMs_[i]) < 0) continue;
      if (inFlight_ && reqCount_ == 1 && req_[0] == i) continue;  // being asked for now
      return i;
    }
    return n_;
  }
  // One DID per request (fell back).
  bool singles() const { return stats_.singles; }

  // The request for DIDs `index` (n of them, at most uds::kMaxDidsPerRequest):
  // those in the rotation, or one waiting to join asked alone. False if
  // there's nothing to send, or a request is in flight.
  bool sendDids(const uint8_t* index, size_t n, uint32_t nowMs, TxFrame& out) {
    if (!active_ || inFlight_) return false;
    reqCount_ = 0;
    if (n == 1 && index[0] < n_ && ch_[index[0]].waiting()) {
      req_[reqCount_++] = index[0];
    } else {
      for (size_t j = 0; j < n && reqCount_ < uds::kMaxDidsPerRequest && reqCount_ < (singles() ? 1u : n); j++)
        if (inRotation(index[j])) req_[reqCount_++] = index[j];
    }
    if (reqCount_ == 0) return false;
    uint16_t dids[uds::kMaxDidsPerRequest];
    for (size_t j = 0; j < reqCount_; j++) {
      dids[j] = ch_[req_[j]].did;
      ch_[req_[j]].requests++;
    }
    out = uds::readRequest(dids, reqCount_, sendId_);
    stats_.requests++;
    rx_.reset();
    flowControl_ = false;
    inFlight_ = true;
    sentMs_ = nowMs;
    return true;
  }

  // Gives up on a request that has waited longer than the timeout.
  void checkTimeout(uint32_t nowMs) {
    if (!inFlight_ || nowMs - sentMs_ < c_.timeoutMs) return;
    stats_.timeouts++;
    failed(nowMs);
  }

  // Every received frame. True when it settled the request in flight.
  bool onFrame(const CanFrame& f, uint32_t nowMs) {
    if (!inFlight_ || f.extended || f.id != physicalId_ + 8 || f.len < 2) return false;
    uint8_t nrc = 0;
    if (uds::parseNegativeReply(f, nrc)) return negative(nrc, nowMs);
    // Only a 0x62 reply's frames: a late Mode 0x01 reply isn't ours.
    const uint8_t type = f.data[0] >> 4;
    if (type == 0 && f.data[1] != uds::kReadDataByIdentifier + uds::kPositiveResponse) return false;
    if (type == 1 && (f.len < 3 || f.data[2] != uds::kReadDataByIdentifier + uds::kPositiveResponse)) return false;
    switch (rx_.frame(f.data, f.len)) {
      case Rx::Step::More:
        return false;
      case Rx::Step::SendFlowControl:
        flowControl_ = true;
        return false;
      case Rx::Step::Failed:
        stats_.malformed++;
        failed(nowMs);
        return true;
      case Rx::Step::Complete:
        break;
    }
    uint16_t dids[uds::kMaxDidsPerRequest];
    uint8_t lengths[uds::kMaxDidsPerRequest];
    uint8_t offsets[uds::kMaxDidsPerRequest];
    for (size_t j = 0; j < reqCount_; j++) {
      dids[j] = ch_[req_[j]].did;
      lengths[j] = ch_[req_[j]].bytes;
    }
    const uint8_t* payload = rx_.payload();
    if (!uds::splitReadReply(payload, rx_.length(), dids, lengths, reqCount_, offsets)) {
      stats_.malformed++;
      failed(nowMs);
      return true;
    }
    inFlight_ = false;
    lastAnyReplyMs_ = nowMs;
    stats_.replies++;
    if (reqCount_ > 1) failuresInRow_ = 0;
    const uint32_t replyMs = nowMs - sentMs_;
    for (size_t j = 0; j < reqCount_; j++) {
      DidChannel& c = ch_[req_[j]];
      if (offsets[j] == 0) {
        miss(c);
        continue;
      }
      c.replies++;
      c.replyMsTotal += replyMs;
      if (replyMs > c.replyMsMax) c.replyMsMax = replyMs;
      c.missesInRow = 0;
      c.state = ChannelState::Polling;  // answered alone: into the rotation
      c.valid = true;
      c.lastReplyMs = nowMs;
      memcpy(c.data, payload + offsets[j], c.bytes);
    }
    return true;
  }

  // True, filling `out`, when a reply's first frame needs flow control.
  bool takeFlowControl(TxFrame& out) {
    if (!flowControl_) return false;
    flowControl_ = false;
    out = flowControl(physicalId_);
    return true;
  }

  // True, once, after it fell back to one DID per request.
  bool takeFellBack() {
    const bool r = fellBack_;
    fellBack_ = false;
    return r;
  }

  // Whether a received frame is this poller's rather than Mode 0x01's:
  // every frame while a 0x22 request is in flight (Mode 0x01 has none then,
  // and a reply's consecutive frames carry nothing to tell them by), and a
  // 0x22 reply at any time, even one too late to count, so it never counts
  // against Mode 0x01.
  bool wants(const CanFrame& f) const { return inFlight_ || uds::isReplyFrame(f); }

  // A request is in flight: nothing else goes to the ECU.
  bool busy() const { return inFlight_; }
  bool active() const { return active_; }
  // How long since the ECU last answered a 0x22 request (even "busy").
  uint32_t silentForMs(uint32_t nowMs) const { return nowMs - lastAnyReplyMs_; }
  const DidStats& stats() const { return stats_; }
  // Console C: the counts and reply times start again from zero. What
  // decides the polling (the in-a-row counts, states, singles) stays.
  void clearStats() {
    stats_.requests = stats_.replies = stats_.timeouts = stats_.malformed = stats_.refused = 0;
    for (size_t i = 0; i < n_; i++) {
      DidChannel& c = ch_[i];
      c.requests = c.replies = c.misses = 0;
      c.replyMsTotal = c.replyMsMax = 0;
    }
  }
  size_t channelCount() const { return n_; }
  const DidChannel& channel(size_t i) const { return ch_[i < n_ ? i : 0]; }
  uint32_t sendId() const { return sendId_; }

 private:
  void miss(DidChannel& c) {
    c.misses++;
    if (c.missesInRow < UINT8_MAX) c.missesInRow++;
    if (c.state == ChannelState::Polling && c.missesInRow >= c_.silentAfter) c.state = ChannelState::Silent;
  }

  // Out of the rotation, asked for alone again in retryMs.
  void leave(size_t i, uint32_t nowMs) {
    ch_[i].state = ChannelState::Unsupported;
    askAloneMs_[i] = nowMs + c_.retryMs;
  }

  // The request in flight failed as a whole: unanswered, malformed, or
  // refused when it asked for several.
  void failed(uint32_t nowMs) {
    inFlight_ = false;
    for (size_t j = 0; j < reqCount_; j++) miss(ch_[req_[j]]);
    if (reqCount_ == 1) {
      // Alone: one waiting to join tries again in retryMs; one in the
      // rotation leaves it after silentAfter in a row.
      const DidChannel& c = ch_[req_[0]];
      if (c.waiting() || c.missesInRow >= c_.silentAfter) leave(req_[0], nowMs);
      return;
    }
    if (stats_.singles || ++failuresInRow_ < c_.fallBackAfter) return;
    stats_.singles = fellBack_ = true;
  }

  bool negative(uint8_t nrc, uint32_t nowMs) {
    lastAnyReplyMs_ = nowMs;
    if (nrc == obd2::kResponsePending) {
      sentMs_ = nowMs;  // still working on it: wait again
      return true;
    }
    if (obd2::isNotSupported(nrc)) {
      stats_.refused++;
      if (reqCount_ > 1) {
        failed(nowMs);  // about asking for several at once: each answered alone
        return true;
      }
      // About this DID: dropped for the session.
      inFlight_ = false;
      ch_[req_[0]].state = ChannelState::Refused;
      return true;
    }
    if (nrc != obd2::kBusyRepeatRequest && reqCount_ == 1 && ch_[req_[0]].waiting()) {
      // A DID asked for alone to join, answered with anything else
      // (conditions not right, security access): not yet; again in retryMs.
      failed(nowMs);
      return true;
    }
    // Busy, or in the rotation, conditions not right: asked again on its
    // next turn, not counted against anything.
    inFlight_ = false;
    return true;
  }

  using Rx = IsoTpReceiver<uds::kMaxReplyBytes>;

  DidPollerConfig c_;
  DidChannel ch_[MaxChannels] = {};
  uint32_t askAloneMs_[MaxChannels] = {};  // when one out of the rotation is next asked for alone
  size_t n_ = 0;
  DidStats stats_ = {};
  bool active_ = false;
  bool inFlight_ = false;
  bool flowControl_ = false;
  bool fellBack_ = false;
  uint8_t failuresInRow_ = 0;
  uint8_t req_[uds::kMaxDidsPerRequest] = {};  // the channels in the request in flight
  size_t reqCount_ = 0;
  Rx rx_;
  uint32_t physicalId_ = 0x7E0;
  uint32_t sendId_ = obd2::kFunctionalRequestId;
  uint32_t sentMs_ = 0;
  uint32_t lastAnyReplyMs_ = 0;
};

}  // namespace gnimu
