/*
 *
 * Copyright 2021-2025 Software Radio Systems Limited
 *
 * This file is part of srsRAN.
 *
 * srsRAN is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as
 * published by the Free Software Foundation, either version 3 of
 * the License, or (at your option) any later version.
 *
 * srsRAN is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Affero General Public License for more details.
 *
 * A copy of the GNU Affero General Public License can be found in
 * the LICENSE file in the top-level directory of this distribution
 * and at http://www.gnu.org/licenses/.
 *
 */

#include "sib_pdu_assembler.h"
#include "srsran/srslog/srslog.h"
#include "srsran/support/units.h"
#include "fmt/format.h"
#include <algorithm>
#include <cstdint>
#include <iterator>
#include <string>

using namespace srsran;

// Max SI Message PDU size. This value is implementation-defined.
static constexpr unsigned MAX_BCCH_DL_SCH_PDU_SIZE = 2048;

// Payload of zeros sent to when an error occurs.
static const std::vector<uint8_t> zeros_payload(MAX_BCCH_DL_SCH_PDU_SIZE, 0);

namespace {
uint32_t fnv1a32(span<const uint8_t> payload)
{
  constexpr uint32_t fnv_offset_basis = 2166136261U;
  constexpr uint32_t fnv_prime        = 16777619U;
  uint32_t           hash             = fnv_offset_basis;
  for (uint8_t b : payload) {
    hash ^= static_cast<uint32_t>(b);
    hash *= fnv_prime;
  }
  return hash;
}

uint32_t fnv1a32(const byte_buffer& payload)
{
  constexpr uint32_t fnv_offset_basis = 2166136261U;
  constexpr uint32_t fnv_prime        = 16777619U;
  uint32_t           hash             = fnv_offset_basis;
  for (size_t i = 0; i != payload.length(); ++i) {
    hash ^= static_cast<uint32_t>(payload[i]);
    hash *= fnv_prime;
  }
  return hash;
}

std::string preview_hex(span<const uint8_t> payload, size_t max_bytes = 16)
{
  const size_t preview_len = std::min(max_bytes, payload.size());
  std::string  out;
  out.reserve(preview_len * 3);
  for (size_t i = 0; i != preview_len; ++i) {
    if (i != 0) {
      out.push_back(' ');
    }
    fmt::format_to(std::back_inserter(out), "{:02x}", payload[i]);
  }
  return out;
}

std::string preview_hex(const byte_buffer& payload, size_t max_bytes = 16)
{
  const size_t preview_len = std::min(max_bytes, payload.length());
  std::string  out;
  out.reserve(preview_len * 3);
  for (size_t i = 0; i != preview_len; ++i) {
    if (i != 0) {
      out.push_back(' ');
    }
    fmt::format_to(std::back_inserter(out), "{:02x}", payload[i]);
  }
  return out;
}
} // namespace

sib_pdu_assembler::sib_pdu_assembler(const mac_cell_sys_info_config& req) : logger(srslog::fetch_basic_logger("MAC"))
{
  // Version starts at 0.
  last_cfg_buffers.version  = 0;
  last_cfg_buffers.sib1_len = units::bytes{0};
  save_buffers(0, req);
  current_buffers = last_cfg_buffers;

  message_ext_handler = create_si_message_extension_handler(req);
}

void sib_pdu_assembler::handle_si_change_request(const mac_cell_sys_info_config& req)
{
  // Save new buffers that have changed.
  srsran_assert(last_cfg_buffers.version != req.si_sched_cfg.version,
                "Version of the last SI message update is the same as the new one");
  if (!req.si_messages.empty() && !req.si_messages.front().empty()) {
    const auto& si0 = req.si_messages.front().front();
    logger.info("SI update commit: version={} sib1_len={} si_count={} si0_len={} si0_hash=0x{:08x} si0_head=[{}]",
                req.si_sched_cfg.version,
                req.sib1.length(),
                req.si_messages.size(),
                si0.length(),
                fnv1a32(si0),
                preview_hex(si0));
  } else {
    logger.info("SI update commit: version={} sib1_len={} si_count={} (no SI-0 payload)",
                req.si_sched_cfg.version,
                req.sib1.length(),
                req.si_messages.size());
  }
  save_buffers(req.si_sched_cfg.version, req);

  // Forward new version and buffers to SIB assembler RT path.
  pending.write_and_commit(last_cfg_buffers);
}

bool sib_pdu_assembler::enqueue_si_message_pdu_updates(const mac_cell_sys_info_pdu_update& req)
{
  if (message_ext_handler) {
    return message_ext_handler->enqueue_si_pdu_updates(req);
  }
  return false;
}

static std::shared_ptr<const std::vector<uint8_t>> make_linear_buffer(const byte_buffer& pdu)
{
  // Note: We overallocate the SI message buffer to account for padding.
  // Note: After this point, resizing the vector is not possible as it would invalidate the spans passed to lower
  // layers.
  auto vec = std::make_shared<std::vector<uint8_t>>(MAX_BCCH_DL_SCH_PDU_SIZE, 0);
  copy_segments(pdu, span<uint8_t>(vec->data(), vec->size()));
  return vec;
}

void sib_pdu_assembler::save_buffers(si_version_type si_version, const mac_cell_sys_info_config& req)
{
  // Note: In case the SIB1/SI message does not change, the comparison between the respective byte_buffers should be
  // fast (as they will point to the same memory location). Avoid at all costs the operator== for the stored vectors
  // as they are overdimensioned to account for padding.

  // Check if SIB1 has changed.
  if (last_si_cfg.sib1 != req.sib1) {
    last_si_cfg.sib1             = req.sib1.copy();
    last_cfg_buffers.sib1_len    = units::bytes{static_cast<unsigned>(req.sib1.length())};
    last_cfg_buffers.sib1_buffer = make_linear_buffer(req.sib1);
  }

  // Check if SI messages have changed.
  last_cfg_buffers.si_msg_buffers.resize(req.si_messages.size());
  for (unsigned i = 0, e = req.si_messages.size(); i != e; ++i) {
    if (last_si_cfg.si_messages.size() <= i) {
      last_si_cfg.si_messages.resize(i + 1);
    }
    if (req.si_messages[i] != last_si_cfg.si_messages[i]) {
      // Resize according to the number of message segments in the new SI message.
      last_si_cfg.si_messages[i].resize(req.si_messages[i].size());
      // Check if the request contains a segmented SI message.
      if (req.si_messages[i].size() > 1) {
        const auto& new_si_cfg = req.si_messages[i];

        // Copy the last configuration request (perform a shallow copy of each segment).
        auto& last_si_cfg_buf = last_si_cfg.si_messages[i];
        last_si_cfg_buf.resize(new_si_cfg.size());
        for (unsigned i_segment = 0, nof_segments = new_si_cfg.size(); i_segment != nof_segments; ++i_segment) {
          last_si_cfg_buf[i_segment] = new_si_cfg[i_segment].copy();
        }

        // Set the SI message size.
        size_t si_msg_len = new_si_cfg.front().length();
        srsran_assert(std::all_of(last_si_cfg_buf.begin(),
                                  last_si_cfg_buf.end(),
                                  [si_msg_len](const byte_buffer& si_msg) { return si_msg.length() == si_msg_len; }),
                      "All segments of an SI message must have the same length.");
        last_cfg_buffers.si_msg_buffers[i].first = units::bytes{static_cast<unsigned>(si_msg_len)};

        // Copy the contents of the request into a linear buffer (deep copy each segment).
        auto& si_messsage_buf =
            last_cfg_buffers.si_msg_buffers[i].second.emplace<segmented_sib_list<bcch_dl_sch_buffer>>();
        for (unsigned i_segment = 0, nof_segments = new_si_cfg.size(); i_segment != nof_segments; ++i_segment) {
          si_messsage_buf.append_segment(make_linear_buffer(new_si_cfg[i_segment]));
        }

      } else {
        // Do the same for a configuration request carrying a single SI message segment.
        auto&       last_si_cfg_buf               = last_si_cfg.si_messages[i].front();
        const auto& new_si_cfg                    = req.si_messages[i].front();
        last_si_cfg_buf                           = new_si_cfg.copy();
        last_cfg_buffers.si_msg_buffers[i].first  = units::bytes{static_cast<unsigned>(new_si_cfg.length())};
        last_cfg_buffers.si_msg_buffers[i].second = make_linear_buffer(new_si_cfg);
      }
    }
  }

  last_cfg_buffers.version = si_version;
}

span<const uint8_t> sib_pdu_assembler::encode_si_pdu(slot_point sl_tx, const sib_information& si_info)
{
  const unsigned tbs = si_info.pdsch_cfg.codewords[0].tb_size_bytes;
  srsran_assert(tbs <= MAX_BCCH_DL_SCH_PDU_SIZE, "BCCH-DL-SCH is too long. Revisit constant");
  bool     had_version_mismatch = false;
  unsigned fetched_version      = current_buffers.version;
  const int si_msg_idx_log =
      si_info.si_msg_index.has_value() ? static_cast<int>(si_info.si_msg_index.value()) : -1;
  const bool is_other_si = (si_info.si_indicator == sib_information::si_indicator_type::other_si);

  auto log_encode_trace = [&](bool segmented, unsigned nof_segments, span<const uint8_t> payload) {
    logger.info(
        "SI encode trace: slot={} si_indicator={} si_idx={} expected_ver={} fetched_ver={} applied_ver={} "
        "mismatch={} segmented={} segments={} tbs={} hash=0x{:08x} head=[{}]",
        sl_tx.to_uint(),
        (si_info.si_indicator == sib_information::si_indicator_type::sib1) ? "sib1" : "other_si",
        si_msg_idx_log,
        si_info.version,
        fetched_version,
        current_buffers.version,
        had_version_mismatch,
        segmented,
        nof_segments,
        tbs,
        fnv1a32(payload),
        preview_hex(payload));
  };

  if (!is_other_si) {
    // SIB1 is not part of the rapid SIB19 refresh flow. Keep it decoupled from SI version churn and
    // only refresh SIB1 buffers if the payload itself changed.
    auto latest_buffers = pending.read();
    if (latest_buffers.sib1_buffer != nullptr &&
        ((latest_buffers.sib1_buffer != current_buffers.sib1_buffer) ||
         (latest_buffers.sib1_len != current_buffers.sib1_len))) {
      current_buffers.sib1_buffer = latest_buffers.sib1_buffer;
      current_buffers.sib1_len    = latest_buffers.sib1_len;
      logger.info("SIB1 payload refresh: slot={} tbs={} new_len={}",
                  sl_tx.to_uint(),
                  tbs,
                  current_buffers.sib1_len.value());
    }

    if (current_buffers.sib1_len.value() > tbs) {
      logger.warning("Failed to encode SIB1 PDSCH. Cause: PDSCH TB size {} is smaller than the SIB1 length {}",
                     tbs,
                     current_buffers.sib1_len);
      return span<const uint8_t>{zeros_payload}.first(tbs);
    }
    if (current_buffers.sib1_buffer == nullptr) {
      logger.error("Failed to encode SIB1 PDSCH. Cause: SIB1 buffer is null");
      return span<const uint8_t>{zeros_payload}.first(tbs);
    }
    const auto payload = span<const uint8_t>(current_buffers.sib1_buffer->data(), tbs);
    log_encode_trace(false, 0, payload);
    return payload;
  }

  // For other SI (e.g. SIB19), prefer the most recent committed SI snapshot even if the
  // scheduler-facing version has not advanced yet.
  if (is_other_si && si_info.si_msg_index.has_value()) {
    const unsigned idx            = si_info.si_msg_index.value();
    auto           latest_buffers = pending.read();
    if (latest_buffers.version != current_buffers.version) {
      if (idx < latest_buffers.si_msg_buffers.size() && latest_buffers.si_msg_buffers[idx].first.value() <= tbs) {
        logger.info("SI fast-forward: slot={} si_idx={} expected_ver={} from_ver={} to_ver={} tbs={} len={}",
                    sl_tx.to_uint(),
                    idx,
                    si_info.version,
                    current_buffers.version,
                    latest_buffers.version,
                    tbs,
                    latest_buffers.si_msg_buffers[idx].first.value());
        current_buffers = std::move(latest_buffers);
        fetched_version = current_buffers.version;
      } else {
        logger.warning(
            "SI fast-forward skipped: slot={} si_idx={} expected_ver={} from_ver={} to_ver={} tbs={} reason={}",
            sl_tx.to_uint(),
            idx,
            si_info.version,
            current_buffers.version,
            latest_buffers.version,
            tbs,
            (idx >= latest_buffers.si_msg_buffers.size()) ? "si_idx_oob" : "si_len_gt_tbs");
      }
    }
  }

  if (si_info.version != current_buffers.version) {
    if (is_other_si) {
      // For other SI, keep using the newest payload snapshot and only record version lag.
      logger.info("SI version lag (other_si). slot={} si_idx={} expected={} using={}",
                  sl_tx.to_uint(),
                  si_msg_idx_log,
                  si_info.version,
                  current_buffers.version);
      had_version_mismatch = true;
    }
  }

  srsran_assert(si_info.si_msg_index.has_value(), "Invalid SI message index");
  const unsigned idx = si_info.si_msg_index.value();
  if (idx >= current_buffers.si_msg_buffers.size()) {
    logger.error("Failed to encode SI-message in PDSCH. Cause: SI message index {} does not exist", idx);
    return span<const uint8_t>{zeros_payload}.first(tbs);
  }

  if (message_ext_handler) {
    auto si_pdu = message_ext_handler->get_pdu(sl_tx, si_info);
    if (!si_pdu.empty()) {
      return si_pdu;
    }
  }

  if (current_buffers.si_msg_buffers[idx].first.value() > tbs) {
    logger.warning(
        "Failed to encode SI-message {} PDSCH. Cause: PDSCH TB size {} is smaller than the SI-message length {}",
        idx,
        tbs,
        current_buffers.si_msg_buffers[idx].first.value());
    return span<const uint8_t>{zeros_payload}.first(tbs);
  }

  // If the message is segmented, return the current segment.
  if (auto* segmented_msg =
          std::get_if<segmented_sib_list<bcch_dl_sch_buffer>>(&current_buffers.si_msg_buffers[idx].second)) {
    // If the SI message has not been scheduled previously within the repetition period, and has been previously
    // transmitted, advance to the next message segment.
    if (!si_info.is_repetition && (si_info.nof_txs > 0)) {
      segmented_msg->advance_current_segment();
    }
    const auto payload = span<const uint8_t>(segmented_msg->get_current_segment()->data(), tbs);
    log_encode_trace(true, segmented_msg->get_nof_segments(), payload);
    if (had_version_mismatch) {
      logger.info("SI mismatch trace: slot={} si_idx={} expected={} got={} applied={} tbs={} segmented=true hash=0x{:08x} "
                  "head=[{}]",
                  sl_tx.to_uint(),
                  idx,
                  si_info.version,
                  fetched_version,
                  current_buffers.version,
                  tbs,
                  fnv1a32(payload),
                  preview_hex(payload));
    }
    return payload;
  }

  const auto payload = span<const uint8_t>(std::get<bcch_dl_sch_buffer>(current_buffers.si_msg_buffers[idx].second)->data(), tbs);
  log_encode_trace(false, 1, payload);
  if (had_version_mismatch) {
    logger.info("SI mismatch trace: slot={} si_idx={} expected={} got={} applied={} tbs={} segmented=false hash=0x{:08x} "
                "head=[{}]",
                sl_tx.to_uint(),
                idx,
                si_info.version,
                fetched_version,
                current_buffers.version,
                tbs,
                fnv1a32(payload),
                preview_hex(payload));
  }
  return payload;
}

#ifndef SRSRAN_HAS_ENTERPRISE_NTN

std::unique_ptr<sib_pdu_assembler::message_handler>
srsran::create_si_message_extension_handler(const mac_cell_sys_info_config& req)
{
  return nullptr;
}

#endif // SRSRAN_HAS_ENTERPRISE_NTN
