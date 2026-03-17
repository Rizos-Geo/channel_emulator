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

#include "du_cell_manager.h"
#include "converters/asn1_sys_info_packer.h"
#include "converters/scheduler_configuration_helpers.h"
#include "srsran/du/du_cell_config_validation.h"
#include "srsran/du/du_high/du_manager/du_configurator.h"
#include "srsran/srslog/srslog.h"
#include "fmt/format.h"
#include <algorithm>
#include <cstdint>
#include <iterator>
#include <string>

namespace {
uint32_t fnv1a32(const srsran::byte_buffer& buf)
{
  constexpr uint32_t fnv_offset_basis = 2166136261U;
  constexpr uint32_t fnv_prime        = 16777619U;
  uint32_t           hash             = fnv_offset_basis;
  for (size_t i = 0; i != buf.length(); ++i) {
    hash ^= static_cast<uint32_t>(buf[i]);
    hash *= fnv_prime;
  }
  return hash;
}

std::string preview_hex(const srsran::byte_buffer& buf, size_t max_bytes = 16)
{
  const size_t preview_len = std::min(max_bytes, buf.length());
  std::string  out;
  out.reserve(preview_len * 3);
  for (size_t i = 0; i != preview_len; ++i) {
    if (i != 0) {
      out.push_back(' ');
    }
    fmt::format_to(std::back_inserter(out), "{:02x}", buf[i]);
  }
  return out;
}
} // namespace

using namespace srsran;
using namespace srs_du;

du_cell_manager::du_cell_manager(const du_manager_params& cfg_) :
  cfg(cfg_), logger(srslog::fetch_basic_logger("DU-MNG"))
{
}

static void fill_si_scheduler_config(si_scheduling_update_request&        req,
                                     const du_cell_config&                cell_cfg,
                                     const byte_buffer&                   sib1,
                                     span<const bcch_dl_sch_payload_type> si_messages)
{
  req.sib1_len = units::bytes{static_cast<unsigned>(sib1.length())};
  static_vector<units::bytes, MAX_SI_MESSAGES> si_payload_sizes;
  for (const auto& si_msg : si_messages) {
    size_t si_msg_len = si_msg.front().length();
    // If the SI message has multiple segments, check that all segments have the same length.
    if (si_msg.size() > 1) {
      if (!std::all_of(si_msg.begin(), si_msg.end(), [si_msg_len](const byte_buffer& si_msg_) {
            return si_msg_.length() == si_msg_len;
          })) {
        report_error("All segments of an SI message must have the same length.");
      }
    }
    si_payload_sizes.emplace_back(units::bytes{static_cast<unsigned>(si_msg_len)});
  }
  req.si_sched_cfg = make_si_scheduling_info_config(cell_cfg, si_payload_sizes);
}

void du_cell_manager::add_cell(const du_cell_config& cell_cfg)
{
  // Verify that DU cell configuration is valid. Abort application otherwise.
  auto ret = is_du_cell_config_valid(cell_cfg);
  if (not ret.has_value()) {
    report_error("ERROR: Invalid DU Cell Configuration. Cause: {}.\n", ret.error());
  }

  // Generate system information.
  std::vector<bcch_dl_sch_payload_type> bcch_msgs = asn1_packer::pack_all_bcch_dl_sch_msgs(cell_cfg);

  srsran_assert(bcch_msgs[0].size() == 1, "SIB-1 cannot be segmented");
  const byte_buffer& sib1 = bcch_msgs[0].front();

  span<const bcch_dl_sch_payload_type> si_messages =
      span<const bcch_dl_sch_payload_type>(bcch_msgs).last(bcch_msgs.size() - 1);

  // Generate Scheduler SI scheduling config.
  si_scheduling_update_request si_sched_req;
  si_sched_req.cell_index = to_du_cell_index(cells.size());
  si_sched_req.version    = 0;
  fill_si_scheduler_config(si_sched_req, cell_cfg, sib1, si_messages);

  // Save config.
  auto& cell       = *cells.emplace_back(std::make_unique<du_cell_context>());
  cell.cfg         = cell_cfg;
  cell.active      = false;
  cell.si_cfg.sib1 = sib1.copy();
  cell.si_cfg.si_messages.assign(si_messages.begin(), si_messages.end());
  cell.si_cfg.si_sched_cfg = std::move(si_sched_req);
}

expected<du_cell_reconfig_result> du_cell_manager::handle_cell_reconf_request(const du_cell_param_config_request& req)
{
  du_cell_index_t cell_index = get_cell_index(req.nr_cgi);
  if (cell_index == INVALID_DU_CELL_INDEX) {
    logger.warning("Discarding cell {} changes. Cause: No cell with the provided CGI was found", req.nr_cgi.nci);
    return make_unexpected(default_error_t{});
  }
  auto& cell = *cells[cell_index];

  du_cell_config& cell_cfg   = cell.cfg;
  bool            si_updated = false;

  if (req.ssb_pwr_mod.has_value() and req.ssb_pwr_mod.value() != cell_cfg.ssb_cfg.ssb_block_power) {
    // SSB power changed.
    cell_cfg.ssb_cfg.ssb_block_power = req.ssb_pwr_mod.value();
    si_updated                       = true;
  }

  if (si_updated) {
    // Need to re-pack SIB1.
    cell.si_cfg.sib1 = asn1_packer::pack_sib1(cell_cfg);

    // Bump SI version and update SI messages.
    fill_si_scheduler_config(cell.si_cfg.si_sched_cfg, cell_cfg, cell.si_cfg.sib1, cell.si_cfg.si_messages);
    cell.si_cfg.si_sched_cfg.version++;
  }

  return du_cell_reconfig_result{cell_index, si_updated, si_updated};
}

std::optional<sib19_info> du_cell_manager::get_sib19_config(du_cell_index_t cell_index) const
{
  if (!has_cell(cell_index)) {
    return std::nullopt;
  }
  const auto& cell_cfg = cells[cell_index]->cfg;
  if (!cell_cfg.si_config.has_value()) {
    return std::nullopt;
  }

  const auto& sibs = cell_cfg.si_config->sibs;
  auto it          = std::find_if(sibs.begin(), sibs.end(), [](const sib_info& sib) {
    return std::holds_alternative<sib19_info>(sib);
  });
  if (it == sibs.end()) {
    return std::nullopt;
  }
  return std::get<sib19_info>(*it);
}

std::optional<mac_cell_sys_info_config>
du_cell_manager::refresh_sib19(du_cell_index_t cell_index, const sib19_info& updated_sib19)
{
  if (!has_cell(cell_index)) {
    return std::nullopt;
  }
  auto& cell = *cells[cell_index];
  if (!cell.cfg.si_config.has_value()) {
    return std::nullopt;
  }

  // Replace SIB19 in the SI config.
  auto& sibs = cell.cfg.si_config->sibs;
  auto  it   = std::find_if(sibs.begin(), sibs.end(), [](const sib_info& sib) {
    return std::holds_alternative<sib19_info>(sib);
  });
  if (it == sibs.end()) {
    return std::nullopt;
  }

  int sib19_si_msg_idx = -1;
  for (unsigned i = 0; i != cell.cfg.si_config->si_sched_info.size(); ++i) {
    const auto& mapping = cell.cfg.si_config->si_sched_info[i].sib_mapping_info;
    if (std::find(mapping.begin(), mapping.end(), sib_type::sib19) != mapping.end()) {
      sib19_si_msg_idx = static_cast<int>(i);
      break;
    }
  }

  bool     old_sib19_payload_valid = false;
  unsigned old_sib19_len           = 0;
  uint32_t old_sib19_hash          = 0;
  std::string old_sib19_head       = "n/a";
  if (sib19_si_msg_idx >= 0 && static_cast<unsigned>(sib19_si_msg_idx) < cell.si_cfg.si_messages.size() &&
      !cell.si_cfg.si_messages[sib19_si_msg_idx].empty()) {
    const auto& old_payload = cell.si_cfg.si_messages[sib19_si_msg_idx].front();
    old_sib19_payload_valid = true;
    old_sib19_len           = static_cast<unsigned>(old_payload.length());
    old_sib19_hash          = fnv1a32(old_payload);
    old_sib19_head          = preview_hex(old_payload);
  }

  *it = updated_sib19;

  // Re-pack BCCH messages with the refreshed SIB19.
  std::vector<bcch_dl_sch_payload_type> bcch_msgs = asn1_packer::pack_all_bcch_dl_sch_msgs(cell.cfg);
  srsran_assert(bcch_msgs[0].size() == 1, "SIB-1 cannot be segmented");

  const byte_buffer&                sib1        = bcch_msgs[0].front();
  span<const bcch_dl_sch_payload_type> si_msgs =
      span<const bcch_dl_sch_payload_type>(bcch_msgs).last(bcch_msgs.size() - 1);

  // Preserve current SI version and bump it after regenerating scheduler config.
  const auto current_version = cell.si_cfg.si_sched_cfg.version;

  // Update cached SI.
  cell.si_cfg.sib1 = sib1.copy();
  cell.si_cfg.si_messages.assign(si_msgs.begin(), si_msgs.end());
  fill_si_scheduler_config(cell.si_cfg.si_sched_cfg, cell.cfg, cell.si_cfg.sib1, cell.si_cfg.si_messages);
  cell.si_cfg.si_sched_cfg.version = current_version + 1;

  if (sib19_si_msg_idx >= 0 && static_cast<unsigned>(sib19_si_msg_idx) < cell.si_cfg.si_messages.size() &&
      !cell.si_cfg.si_messages[sib19_si_msg_idx].empty()) {
    const auto& new_sib19_payload = cell.si_cfg.si_messages[sib19_si_msg_idx].front();
    logger.info(
        "SIB19 SI repack: cell={} si_msg_idx={} si_version={} old_len={} old_hash=0x{:08x} new_len={} new_hash=0x{:08x} "
        "old_head=[{}] new_head=[{}]",
        fmt::underlying(cell_index),
        sib19_si_msg_idx,
        cell.si_cfg.si_sched_cfg.version,
        old_sib19_payload_valid ? old_sib19_len : 0U,
        old_sib19_payload_valid ? old_sib19_hash : 0U,
        new_sib19_payload.length(),
        fnv1a32(new_sib19_payload),
        old_sib19_head,
        preview_hex(new_sib19_payload));
  } else {
    logger.warning("SIB19 SI repack: could not resolve SI payload for cell={} si_msg_idx={}",
                   fmt::underlying(cell_index),
                   sib19_si_msg_idx);
  }

  return cell.si_cfg;
}

async_task<bool> du_cell_manager::start(du_cell_index_t cell_index)
{
  return launch_async([this, cell_index](coro_context<async_task<bool>>& ctx) {
    CORO_BEGIN(ctx);
    if (!has_cell(cell_index)) {
      logger.warning("cell={}: Start called for a cell that does not exist.", fmt::underlying(cell_index));
      CORO_EARLY_RETURN(false);
    }
    if (cells[cell_index]->active) {
      logger.warning("cell={}: Start called for an already active cell.", fmt::underlying(cell_index));
      CORO_EARLY_RETURN(false);
    }

    // Start cell in the MAC.
    CORO_AWAIT(cfg.mac.cell_mng.get_cell_controller(cell_index).start());

    cells[cell_index]->active = true;

    CORO_RETURN(true);
  });
}

async_task<void> du_cell_manager::stop(du_cell_index_t cell_index)
{
  return launch_async([this, cell_index](coro_context<async_task<void>>& ctx) {
    CORO_BEGIN(ctx);

    if (!has_cell(cell_index)) {
      logger.warning("cell={}: Stop called for a cell that does not exist.", fmt::underlying(cell_index));
      CORO_EARLY_RETURN();
    }
    if (not cells[cell_index]->active) {
      // Ignore.
      CORO_EARLY_RETURN();
    }

    cells[cell_index]->active = false;

    // Stop cell in the MAC.
    CORO_AWAIT(cfg.mac.cell_mng.get_cell_controller(cell_index).stop());

    CORO_RETURN();
  });
}

async_task<void> du_cell_manager::stop()
{
  return launch_async([this, i = 0U](coro_context<async_task<void>>& ctx) mutable {
    CORO_BEGIN(ctx);

    for (; i != cells.size(); ++i) {
      if (cells[i] != nullptr and cells[i]->active) {
        cells[i]->active = false;

        CORO_AWAIT(cfg.mac.cell_mng.get_cell_controller(to_du_cell_index(i)).stop());
      }
    }

    CORO_RETURN();
  });
}

du_cell_index_t du_cell_manager::get_cell_index(nr_cell_global_id_t nr_cgi) const
{
  du_cell_index_t cell_index = du_cell_index_t::INVALID_DU_CELL_INDEX;
  for (unsigned i = 0, e = nof_cells(); i != e; ++i) {
    const du_cell_config& cell_it = get_cell_cfg(to_du_cell_index(i));
    if (cell_it.nr_cgi == nr_cgi) {
      cell_index = to_du_cell_index(i);
      break;
    }
  }
  return cell_index;
}

du_cell_index_t du_cell_manager::get_cell_index(pci_t pci) const
{
  du_cell_index_t cell_index = du_cell_index_t::INVALID_DU_CELL_INDEX;
  for (unsigned i = 0, e = nof_cells(); i != e; ++i) {
    const du_cell_config& cell_it = get_cell_cfg(to_du_cell_index(i));
    if (cell_it.pci == pci) {
      cell_index = to_du_cell_index(i);
      break;
    }
  }
  return cell_index;
}
