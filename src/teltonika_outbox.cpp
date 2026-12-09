#include "teltonika_outbox.h"

#include <stddef.h>

#include "teltonika_outbox_record.h"

namespace {
constexpr char kQueuePath[] = "/teltonika-outbox.bin";
constexpr char kQueueTemporaryPath[] = "/teltonika-outbox.tmp";
constexpr char kQueueBackupPath[] = "/teltonika-outbox.bak";
constexpr char kMetadataPath[] = "/teltonika-outbox.meta";
constexpr char kMetadataTemporaryPath[] = "/teltonika-meta.tmp";
constexpr char kMetadataBackupPath[] = "/teltonika-meta.bak";
constexpr uint32_t kMetadataMagic = 0x544D4554UL;  // "TMET"
constexpr uint8_t kMetadataVersion = 1;
constexpr uint32_t kCompactAfterBytes = 16U * 1024U;

#pragma pack(push, 1)
struct Metadata {
  uint32_t magic = kMetadataMagic;
  uint8_t version = kMetadataVersion;
  uint8_t reserved[3] = {};
  uint32_t read_offset = 0;
  uint64_t delivered_total = 0;
  uint64_t last_delivered_timestamp_ms = 0;
  uint32_t crc32 = 0;
};
#pragma pack(pop)

static_assert(sizeof(Metadata) == 32, "Outbox metadata layout changed");

bool validMetadata(const Metadata& metadata) {
  return metadata.magic == kMetadataMagic &&
      metadata.version == kMetadataVersion && metadata.reserved[0] == 0 &&
      metadata.reserved[1] == 0 && metadata.reserved[2] == 0 &&
      metadata.crc32 == teltonika_outbox_record::crc32(
          reinterpret_cast<const uint8_t*>(&metadata),
          offsetof(Metadata, crc32));
}
}  // namespace

bool TeltonikaOutbox::recoverAtomicFile(const char* path,
                                        const char* temporary,
                                        const char* backup) {
  if (fs_->exists(path)) {
    if (fs_->exists(temporary)) fs_->remove(temporary);
    if (fs_->exists(backup)) fs_->remove(backup);
    return true;
  }
  if (fs_->exists(temporary)) {
    if (!fs_->rename(temporary, path)) return false;
    if (fs_->exists(backup)) fs_->remove(backup);
    ++recoveries_;
    return true;
  }
  if (fs_->exists(backup)) {
    if (!fs_->rename(backup, path)) return false;
    ++recoveries_;
  }
  return true;
}

bool TeltonikaOutbox::replaceFromTemporary(const char* path,
                                           const char* temporary,
                                           const char* backup) {
  if (fs_->exists(backup) && !fs_->remove(backup)) return false;
  const bool had_original = fs_->exists(path);
  if (had_original && !fs_->rename(path, backup)) return false;
  if (!fs_->rename(temporary, path)) {
    if (had_original) fs_->rename(backup, path);
    return false;
  }
  if (had_original && fs_->exists(backup)) fs_->remove(backup);
  return true;
}

bool TeltonikaOutbox::readMetadata() {
  delivered_total_ = 0;
  last_delivered_timestamp_ms_ = 0;
  read_offset_ = 0;
  if (!fs_->exists(kMetadataPath)) return true;
  File file = fs_->open(kMetadataPath, FILE_READ);
  Metadata metadata;
  const bool ok = file && file.size() == sizeof(metadata) &&
      file.read(reinterpret_cast<uint8_t*>(&metadata), sizeof(metadata)) ==
          sizeof(metadata) && validMetadata(metadata);
  file.close();
  if (!ok) {
    ++recoveries_;
    return writeMetadata(0, 0, 0);
  }
  read_offset_ = metadata.read_offset;
  delivered_total_ = metadata.delivered_total;
  last_delivered_timestamp_ms_ = metadata.last_delivered_timestamp_ms;
  return true;
}

bool TeltonikaOutbox::writeMetadata(uint32_t read_offset,
                                    uint64_t delivered_total,
                                    uint64_t last_delivered_timestamp_ms) {
  Metadata metadata;
  metadata.read_offset = read_offset;
  metadata.delivered_total = delivered_total;
  metadata.last_delivered_timestamp_ms = last_delivered_timestamp_ms;
  metadata.crc32 = teltonika_outbox_record::crc32(
      reinterpret_cast<const uint8_t*>(&metadata), offsetof(Metadata, crc32));
  if (fs_->exists(kMetadataTemporaryPath)) fs_->remove(kMetadataTemporaryPath);
  File file = fs_->open(kMetadataTemporaryPath, FILE_WRITE);
  if (!file ||
      file.write(reinterpret_cast<const uint8_t*>(&metadata),
                 sizeof(metadata)) != sizeof(metadata)) {
    file.close();
    ++storage_failures_;
    return false;
  }
  file.flush();
  file.close();
  if (!replaceFromTemporary(kMetadataPath, kMetadataTemporaryPath,
                            kMetadataBackupPath)) {
    ++storage_failures_;
    return false;
  }
  return true;
}

bool TeltonikaOutbox::compact(uint32_t records_to_keep) {
  if (fs_->exists(kQueueTemporaryPath)) fs_->remove(kQueueTemporaryPath);
  File output = fs_->open(kQueueTemporaryPath, FILE_WRITE);
  if (!output) {
    ++storage_failures_;
    return false;
  }

  File input = fs_->open(kQueuePath, FILE_READ);
  if (records_to_keep > 0 &&
      (!input || !input.seek(read_offset_, SeekSet))) {
    input.close();
    output.close();
    fs_->remove(kQueueTemporaryPath);
    ++storage_failures_;
    return false;
  }

  uint32_t copied = 0;
  teltonika_outbox_record::Record record;
  while (copied < records_to_keep &&
         input.read(reinterpret_cast<uint8_t*>(&record), sizeof(record)) ==
             sizeof(record) && teltonika_outbox_record::valid(record)) {
    if (output.write(reinterpret_cast<const uint8_t*>(&record),
                     sizeof(record)) != sizeof(record)) {
      break;
    }
    ++copied;
  }
  input.close();
  output.flush();
  output.close();
  if (copied != records_to_keep) {
    fs_->remove(kQueueTemporaryPath);
    ++storage_failures_;
    return false;
  }

  // Publishing cursor zero before replacing the queue can only cause replay
  // after a power cut; it cannot skip an unacknowledged record.
  if (!writeMetadata(0, delivered_total_, last_delivered_timestamp_ms_)) {
    fs_->remove(kQueueTemporaryPath);
    return false;
  }
  if (!replaceFromTemporary(kQueuePath, kQueueTemporaryPath,
                            kQueueBackupPath)) {
    ++storage_failures_;
    return false;
  }
  read_offset_ = 0;
  return true;
}

bool TeltonikaOutbox::refreshOldestTimestamp() {
  oldest_timestamp_ms_ = 0;
  if (depth_ == 0) return true;
  File file = fs_->open(kQueuePath, FILE_READ);
  teltonika_outbox_record::Record record;
  const bool ok = file && file.seek(read_offset_, SeekSet) &&
      file.read(reinterpret_cast<uint8_t*>(&record), sizeof(record)) ==
          sizeof(record) && teltonika_outbox_record::valid(record);
  file.close();
  if (ok) oldest_timestamp_ms_ = record.timestamp_ms;
  return ok;
}

bool TeltonikaOutbox::begin(fs::FS* filesystem) {
  fs_ = filesystem;
  ready_ = false;
  depth_ = 0;
  oldest_timestamp_ms_ = 0;
  if (fs_ == nullptr ||
      !recoverAtomicFile(kQueuePath, kQueueTemporaryPath, kQueueBackupPath) ||
      !recoverAtomicFile(kMetadataPath, kMetadataTemporaryPath,
                         kMetadataBackupPath) ||
      !readMetadata()) {
    ++storage_failures_;
    return false;
  }

  if (!fs_->exists(kQueuePath)) {
    read_offset_ = 0;
    ready_ = writeMetadata(0, delivered_total_,
                           last_delivered_timestamp_ms_);
    return ready_;
  }

  File file = fs_->open(kQueuePath, FILE_READ);
  const size_t size = file ? file.size() : 0;
  if (!file || read_offset_ > size ||
      read_offset_ % sizeof(teltonika_outbox_record::Record) != 0) {
    file.close();
    read_offset_ = 0;
    ++recoveries_;
    if (!writeMetadata(0, delivered_total_,
                       last_delivered_timestamp_ms_)) return false;
    file = fs_->open(kQueuePath, FILE_READ);
    if (!file) return false;
  }
  file.seek(read_offset_, SeekSet);
  teltonika_outbox_record::Record record;
  while (file.read(reinterpret_cast<uint8_t*>(&record), sizeof(record)) ==
             sizeof(record) && teltonika_outbox_record::valid(record)) {
    ++depth_;
  }
  const size_t valid_end = read_offset_ +
      static_cast<size_t>(depth_) * sizeof(record);
  const bool needs_repair = valid_end != size;
  file.close();
  if (needs_repair) {
    ++recoveries_;
    const size_t complete_after_cursor = size > read_offset_
        ? (size - read_offset_) / sizeof(record)
        : 0;
    if (complete_after_cursor > depth_) {
      dropped_session_ += complete_after_cursor - depth_;
    }
  }
  if ((read_offset_ >= kCompactAfterBytes && read_offset_ >= size / 2) ||
      needs_repair) {
    if (!compact(depth_)) return false;
  }
  if (!refreshOldestTimestamp()) return false;
  ready_ = true;
  return true;
}

bool TeltonikaOutbox::enqueue(const TeltonikaSample& sample) {
  if (!ready_ || fs_ == nullptr || sample.timestamp_ms == 0) {
    ++dropped_session_;
    return false;
  }
  const teltonika_outbox_record::Record record =
      teltonika_outbox_record::encode(sample);
  if (!teltonika_outbox_record::valid(record)) {
    ++dropped_session_;
    return false;
  }

  File size_file = fs_->open(kQueuePath, FILE_READ);
  size_t file_size = size_file ? size_file.size() : 0;
  size_file.close();
  if (file_size + sizeof(record) > kMaxQueueBytes &&
      !compact(depth_)) {
    ++dropped_session_;
    return false;
  }
  file_size = static_cast<size_t>(depth_) * sizeof(record);
  if (file_size + sizeof(record) > kMaxQueueBytes) {
    ++dropped_session_;
    return false;
  }

  File file = fs_->open(kQueuePath, FILE_APPEND);
  const bool written = file &&
      file.write(reinterpret_cast<const uint8_t*>(&record), sizeof(record)) ==
          sizeof(record);
  if (file) file.flush();
  file.close();
  if (!written) {
    ++storage_failures_;
    ++dropped_session_;
    compact(depth_);
    return false;
  }
  if (depth_ == 0) oldest_timestamp_ms_ = record.timestamp_ms;
  ++depth_;
  ++enqueued_session_;
  return true;
}

bool TeltonikaOutbox::peek(TeltonikaSample& sample) {
  if (!ready_ || depth_ == 0 || fs_ == nullptr) return false;
  File file = fs_->open(kQueuePath, FILE_READ);
  teltonika_outbox_record::Record record;
  const bool read = file && file.seek(read_offset_, SeekSet) &&
      file.read(reinterpret_cast<uint8_t*>(&record), sizeof(record)) ==
          sizeof(record);
  file.close();
  return read && teltonika_outbox_record::decode(record, sample);
}

bool TeltonikaOutbox::acknowledgeFront() {
  if (!ready_ || depth_ == 0 || fs_ == nullptr) return false;
  const uint32_t next_offset =
      read_offset_ + sizeof(teltonika_outbox_record::Record);
  const uint64_t next_delivered_total = delivered_total_ + 1;
  const uint64_t next_delivered_timestamp_ms = oldest_timestamp_ms_;
  if (!writeMetadata(next_offset, next_delivered_total,
                     next_delivered_timestamp_ms)) return false;
  read_offset_ = next_offset;
  delivered_total_ = next_delivered_total;
  last_delivered_timestamp_ms_ = next_delivered_timestamp_ms;
  --depth_;
  if (depth_ == 0) {
    oldest_timestamp_ms_ = 0;
    if (fs_->exists(kQueuePath) && !fs_->remove(kQueuePath)) {
      ++storage_failures_;
    } else {
      read_offset_ = 0;
      writeMetadata(0, delivered_total_, last_delivered_timestamp_ms_);
    }
    return true;
  }
  if (!refreshOldestTimestamp()) {
    ++storage_failures_;
    return false;
  }
  return true;
}

void TeltonikaOutbox::clear(bool reset_delivery_totals) {
  if (fs_ == nullptr) return;
  dropped_session_ += depth_;
  fs_->remove(kQueuePath);
  fs_->remove(kQueueTemporaryPath);
  fs_->remove(kQueueBackupPath);
  depth_ = 0;
  read_offset_ = 0;
  oldest_timestamp_ms_ = 0;
  if (reset_delivery_totals) {
    delivered_total_ = 0;
    last_delivered_timestamp_ms_ = 0;
  }
  ready_ = writeMetadata(0, delivered_total_,
                         last_delivered_timestamp_ms_);
}

size_t TeltonikaOutbox::queuedBytes() const {
  return static_cast<size_t>(depth_) *
      sizeof(teltonika_outbox_record::Record);
}
