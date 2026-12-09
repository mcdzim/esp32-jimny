#pragma once

#include <Arduino.h>
#include <FS.h>

#include "teltonika_codec8.h"

class TeltonikaOutbox {
 public:
  static constexpr size_t kMaxQueueBytes = 768U * 1024U;

  bool begin(fs::FS* filesystem);
  bool enqueue(const TeltonikaSample& sample);
  bool peek(TeltonikaSample& sample);
  bool acknowledgeFront();
  void clear(bool reset_delivery_totals = false);

  bool ready() const { return ready_; }
  bool empty() const { return ready_ && depth_ == 0; }
  uint32_t depth() const { return depth_; }
  size_t queuedBytes() const;
  uint64_t oldestTimestampMs() const { return oldest_timestamp_ms_; }
  uint64_t enqueuedSession() const { return enqueued_session_; }
  uint64_t deliveredTotal() const { return delivered_total_; }
  uint64_t lastDeliveredTimestampMs() const {
    return last_delivered_timestamp_ms_;
  }
  uint64_t droppedSession() const { return dropped_session_; }
  uint32_t recoveries() const { return recoveries_; }
  uint32_t storageFailures() const { return storage_failures_; }

 private:
  bool recoverAtomicFile(const char* path, const char* temporary,
                         const char* backup);
  bool replaceFromTemporary(const char* path, const char* temporary,
                            const char* backup);
  bool readMetadata();
  bool writeMetadata(uint32_t read_offset, uint64_t delivered_total,
                     uint64_t last_delivered_timestamp_ms);
  bool compact(uint32_t records_to_keep);
  bool refreshOldestTimestamp();

  fs::FS* fs_ = nullptr;
  bool ready_ = false;
  uint32_t read_offset_ = 0;
  uint32_t depth_ = 0;
  uint64_t oldest_timestamp_ms_ = 0;
  uint64_t enqueued_session_ = 0;
  uint64_t delivered_total_ = 0;
  uint64_t last_delivered_timestamp_ms_ = 0;
  uint64_t dropped_session_ = 0;
  uint32_t recoveries_ = 0;
  uint32_t storage_failures_ = 0;
};
