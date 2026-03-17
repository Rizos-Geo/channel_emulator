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

#include "si_message_scheduler.h"
#include "../support/dci_builder.h"
#include "../support/dmrs_helpers.h"
#include "../support/pdcch/search_space_helper.h"
#include "../support/pdsch/pdsch_default_time_allocation.h"
#include "../support/pdsch/pdsch_resource_allocation.h"
#include "../support/prbs_calculator.h"
#include "../support/sch_pdu_builder.h"
#include "srsran/support/srsran_assert.h"
#include "srsran/srslog/srslog.h"

using namespace srsran;

si_message_scheduler::si_message_scheduler(const cell_configuration&                  cfg_,
                                           pdcch_resource_allocator&                  pdcch_sch_,
                                           const std::optional<si_scheduling_config>& si_sched_cfg_) :
  expert_cfg(cfg_.expert_cfg.si),
  cell_cfg(cfg_),
  pdcch_sch(pdcch_sch_),
  si_sched_cfg(si_sched_cfg_),
  logger(srslog::fetch_basic_logger("SCHED"))
{
  if (si_sched_cfg.has_value()) {
    pending_messages.resize(si_sched_cfg->si_messages.size());
    // Initialize tracking vectors with default invalid slot and zero counts.
    last_tx_slot.assign(si_sched_cfg->si_messages.size(), slot_point{});
    total_tx_count.assign(si_sched_cfg->si_messages.size(), 0);
    // Populate cell configuration mapping vector so other schedulers can query SIB mapping.
    // Note: At the moment `si_message_scheduling_config` does not include sib_mapping information. We still
    // initialize the vector with -1 values so other modules can safely read its size. If SI mapping information is
    // available elsewhere (e.g., DU config translator), it should populate `cell_cfg.si_message_sib_mapping`.
    cell_cfg.si_message_sib_mapping.clear();
    cell_cfg.si_message_sib_mapping.resize(si_sched_cfg->si_messages.size(), -1);
    // Populate mapping from SI message to SIB
    for (unsigned i = 0; i < si_sched_cfg->si_messages.size(); ++i) {
      if (!si_sched_cfg->si_messages[i].sib_mapping_info.empty()) {
        // For simplicity, map to the first SIB if multiple
        cell_cfg.si_message_sib_mapping[i] = static_cast<int>(si_sched_cfg->si_messages[i].sib_mapping_info[0]);
      }
    }
    // Populate periodicity vector
    cell_cfg.si_message_periodicity_rf.clear();
    cell_cfg.si_message_periodicity_rf.resize(si_sched_cfg->si_messages.size());
    for (unsigned i = 0; i < si_sched_cfg->si_messages.size(); ++i) {
      cell_cfg.si_message_periodicity_rf[i] = si_sched_cfg->si_messages[i].period_radio_frames;
    }
  }
}

void si_message_scheduler::run_slot(cell_slot_resource_allocator& res_grid)
{
  if (not si_sched_cfg.has_value()) {
    return;
  }

  // Check for SI message updates
  update_si_message_windows(res_grid.slot);

  // Schedule SI messages that are within the window for tx.
  schedule_pending_si_messages(res_grid);
}

void si_message_scheduler::handle_si_message_update_indication(
    unsigned                                   new_version,
    const std::optional<si_scheduling_config>& new_si_sched_cfg)
{
  // Update SI messages.
  version      = new_version;
  si_sched_cfg = new_si_sched_cfg;
  if (si_sched_cfg.has_value()) {
    pending_messages.resize(si_sched_cfg->si_messages.size());

    // Reset window and transmission counters.
    std::fill(pending_messages.begin(),
              pending_messages.end(),
              message_window_context{.window = {}, .nof_tx_in_current_window = 0, .total_nof_tx = 0});
    // Populate cell configuration mapping vector
    cell_cfg.si_message_sib_mapping.clear();
    cell_cfg.si_message_sib_mapping.resize(si_sched_cfg->si_messages.size(), -1);
    // Populate mapping from SI message to SIB
    for (unsigned i = 0; i < si_sched_cfg->si_messages.size(); ++i) {
      if (!si_sched_cfg->si_messages[i].sib_mapping_info.empty()) {
        // For simplicity, map to the first SIB if multiple
        cell_cfg.si_message_sib_mapping[i] = static_cast<int>(si_sched_cfg->si_messages[i].sib_mapping_info[0]);
      }
    }
    // Populate periodicity vector
    cell_cfg.si_message_periodicity_rf.clear();
    cell_cfg.si_message_periodicity_rf.resize(si_sched_cfg->si_messages.size());
    for (unsigned i = 0; i < si_sched_cfg->si_messages.size(); ++i) {
      cell_cfg.si_message_periodicity_rf[i] = si_sched_cfg->si_messages[i].period_radio_frames;
    }
  } else {
    pending_messages.clear();
    cell_cfg.si_message_sib_mapping.clear();
    cell_cfg.si_message_periodicity_rf.clear();
  }
}

void si_message_scheduler::update_si_message_windows(slot_point sl_tx)
{
  const unsigned sfn = sl_tx.sfn();

  for (unsigned i = 0; i != pending_messages.size(); ++i) {
    const si_message_scheduling_config& si_msg = si_sched_cfg->si_messages[i];

    if (not pending_messages[i].window.empty()) {
      // SI message is already in the window. Check for window end.
      if (pending_messages[i].window.stop() <= sl_tx) {
        if (pending_messages[i].nof_tx_in_current_window == 0) {
          logger.warning("SI message {} window ended, but no transmissions were made.", i);
        }
        pending_messages[i].window                   = {};
        pending_messages[i].nof_tx_in_current_window = 0;
      }
      continue;
    }

    // Check for SI window start, as per TS 38.331, Section 5.2.2.3.2.

    // 2> For the concerned SI message, determine the number n which corresponds to the order of entry in the list of SI
    // messages configured by schedulingInfoList in si-SchedulingInfo in SIB1.
    const unsigned n = i + 1;

    // 3> Determine the integer value x = (n – 1) × w, where w is the si-WindowLength.
    unsigned x = (n - 1) * si_sched_cfg->si_window_len_slots;
    if (si_msg.si_window_position.has_value()) {
      // 3> Determine the integer value x = (si-WindowPosition -1) × w, where w is the si-WindowLength. See TS 38 331
      // V17.0.0.
      x = (si_msg.si_window_position.value() - 1) * si_sched_cfg->si_window_len_slots;
    }

    // 3> The SI-window starts at the slot #a, where a = x mod N, in the radio frame for which SFN mod T = FLOOR(x/N),
    // where T is the si-Periodicity of the concerned SI message and N is the number of slots in a radio frame as
    // specified in TS 38.213.
    const unsigned N = sl_tx.nof_slots_per_frame();
    const unsigned a = x % N;
    if (sl_tx.slot_index() != a) {
      continue;
    }

    const unsigned T = si_msg.period_radio_frames;
    if (sfn % T != (x / N)) {
      continue;
    }

    // SI window start detected.
    pending_messages[i].window = {sl_tx, sl_tx + si_sched_cfg->si_window_len_slots};

    // Reset the trasnmission counter for the new window.
    pending_messages[i].nof_tx_in_current_window = 0;
  }
}

void si_message_scheduler::schedule_pending_si_messages(cell_slot_resource_allocator& res_grid)
{
  for (unsigned i = 0; i != pending_messages.size(); ++i) {
    message_window_context& si_ctxt = pending_messages[i];

    if (si_ctxt.completion_pending && si_ctxt.pending_pdsch_slot.valid() &&
        si_ctxt.pending_pdsch_slot <= res_grid.slot) {
      si_ctxt.completion_pending = false;
      last_tx_slot[i]            = si_ctxt.pending_pdsch_slot;
      si_ctxt.pending_pdsch_slot = slot_point{};
      if (total_tx_count.size() <= i) {
        total_tx_count.resize(i + 1, 0);
      }
      ++total_tx_count[i];
      if (cell_cfg.si_last_tx_slot.size() <= i) {
        cell_cfg.si_last_tx_slot.resize(i + 1);
      }
      cell_cfg.si_last_tx_slot[i] = last_tx_slot[i];
      logger.info("Completed SI message {} at slot {} (sfn={}, slot_index={})",
                  i,
                  last_tx_slot[i].to_uint(),
                  last_tx_slot[i].sfn(),
                  last_tx_slot[i].slot_index());

      if (cell_cfg.si_total_tx_count.size() <= i) {
        cell_cfg.si_total_tx_count.resize(i + 1, 0);
      }
      ++cell_cfg.si_total_tx_count[i];

      if (cell_cfg.si_next_tx_slot.size() > i && cell_cfg.si_next_tx_slot[i] == last_tx_slot[i]) {
        cell_cfg.si_next_tx_slot[i] = slot_point{};
      }

      if (cell_cfg.si_message_sib_mapping.size() > i && cell_cfg.si_message_sib_mapping[i] == 19) {
        if (not cell_cfg.sib19_first_tx_slot.valid() || last_tx_slot[i] < cell_cfg.sib19_first_tx_slot) {
          cell_cfg.sib19_first_tx_slot = last_tx_slot[i];
        }
      }
    }

    if (si_ctxt.window.empty()) {
      // SI window is inactive.
      continue;
    }

    // Check if the searchSpaceOtherSystemInformation has monitored PDCCH candidates.
    const search_space_id ss_id = cell_cfg.dl_cfg_common.init_dl_bwp.pdcch_common.other_si_search_space_id.value_or(
        cell_cfg.dl_cfg_common.init_dl_bwp.pdcch_common.sib1_search_space_id);
    const search_space_configuration& ss = cell_cfg.dl_cfg_common.init_dl_bwp.pdcch_common.search_spaces[ss_id];
    if (not pdcch_helper::is_pdcch_monitoring_active(res_grid.slot, ss)) {
      continue;
    }

    if (allocate_si_message(i, res_grid)) {
      // Increment the transmission counters.
      ++si_ctxt.nof_tx_in_current_window;
      ++si_ctxt.total_nof_tx;
      // Update tracking state for external queries: record last tx slot and total tx count.
      slot_point actual_pdsch_slot = si_ctxt.pending_pdsch_slot;
      srsran_assert(actual_pdsch_slot.valid(), "SI pending PDSCH slot should be valid after allocation");
      logger.info("SI message {} scheduled at slot {} (actual PDSCH sfn={}, slot_index={})",
                  i,
                  actual_pdsch_slot.to_uint(),
                  actual_pdsch_slot.sfn(),
                  actual_pdsch_slot.slot_index());
      // Mirror the tracking info into the cell configuration summary so schedulers without
      // direct access to the SI scheduler can query recent SI transmissions.
      if (cell_cfg.si_next_tx_slot.size() <= i) {
        cell_cfg.si_next_tx_slot.resize(i + 1);
      }
      cell_cfg.si_next_tx_slot[i] = actual_pdsch_slot;
      logger.info("Mirroring si_next_tx_slot[{}] = {} (sfn={}, slot_index={})",
                  i,
                  cell_cfg.si_next_tx_slot[i].to_uint(),
                  cell_cfg.si_next_tx_slot[i].sfn(),
                  cell_cfg.si_next_tx_slot[i].slot_index());
    }
  }
}

bool si_message_scheduler::allocate_si_message(unsigned si_message, cell_slot_resource_allocator& res_grid)
{
  static const unsigned time_resource = 0;
  static const unsigned nof_layers    = 1;
  // As per Section 5.1.3.2, TS 38.214, nof_oh_prb = 0 if PDSCH is scheduled by PDCCH with a CRC scrambled by SI-RNTI.
  static const unsigned nof_oh_prb = 0;

  const units::bytes si_msg_payload_size = si_sched_cfg->si_messages[si_message].msg_len;

  const auto& pdsch_td_res_alloc_list =
      get_si_rnti_type0A_common_pdsch_time_domain_list(cell_cfg.dl_cfg_common.init_dl_bwp.pdsch_common,
                                                       cell_cfg.dl_cfg_common.init_dl_bwp.generic_params.cp,
                                                       cell_cfg.dmrs_typeA_pos);
  const ofdm_symbol_range si_ofdm_symbols = pdsch_td_res_alloc_list[time_resource].symbols;
  const unsigned          nof_symb_sh     = si_ofdm_symbols.length(); //for sib19 debug

  // Generate dmrs information to be passed to (i) the fnc that computes number of RE used for DMRS per RB and (ii) to
  // the fnc that fills the DCI.
  const dmrs_information dmrs_info =
      make_dmrs_info_common(pdsch_td_res_alloc_list, time_resource, cell_cfg.pci, cell_cfg.dmrs_typeA_pos);

  // Compute the number of RBs necessary for the allocation.
  const sch_mcs_description mcs_descr   = pdsch_mcs_get_config(pdsch_mcs_table::qam64, expert_cfg.si_message_mcs_index);
  const sch_prbs_tbs        si_prbs_tbs = get_nof_prbs(prbs_calculator_sch_config{si_msg_payload_size.value(),
                                                                           nof_symb_sh,
                                                                           calculate_nof_dmrs_per_rb(dmrs_info),
                                                                           nof_oh_prb,
                                                                           mcs_descr,
                                                                           nof_layers});

  // > Find available RBs in PDSCH for SI message BCCH grant.
  const search_space_id ss_id = cell_cfg.dl_cfg_common.init_dl_bwp.pdcch_common.other_si_search_space_id.value_or(
      cell_cfg.dl_cfg_common.init_dl_bwp.pdcch_common.sib1_search_space_id);
  crb_interval si_crbs;
  {
    const crb_interval crb_lims   = pdsch_helper::get_ra_crb_limits_common(cell_cfg.dl_cfg_common.init_dl_bwp, ss_id);
    const unsigned     nof_si_rbs = si_prbs_tbs.nof_prbs;
    const crb_bitmap&  used_crbs  = res_grid.dl_res_grid.used_crbs(
        cell_cfg.dl_cfg_common.init_dl_bwp.generic_params.scs, crb_lims, si_ofdm_symbols);
    si_crbs = rb_helper::find_empty_interval_of_length(used_crbs, nof_si_rbs);
    if (si_crbs.length() < nof_si_rbs) {
      // early exit
      logger.info("Skipping SI message scheduling. Cause: Not enough PDSCH space for SI Message {}", si_message);
      return false;
    }
  }

  // > Allocate DCI_1_0 for SI message on PDCCH.
  pdcch_dl_information* pdcch =
      pdcch_sch.alloc_dl_pdcch_common(res_grid, rnti_t::SI_RNTI, ss_id, expert_cfg.si_message_dci_aggr_lev);
  if (pdcch == nullptr) {
    logger.info("Skipping SI message scheduling. Cause: Not enough PDCCH space for SI Message {}", si_message);
    return false;
  }

  // > Now that we are sure there is space in both PDCCH and PDSCH, set SI CRBs as used.
  res_grid.dl_res_grid.fill(
      grant_info{cell_cfg.dl_cfg_common.init_dl_bwp.generic_params.scs, si_ofdm_symbols, si_crbs});

  // > Delegate filling SI message grants to helper function.
  fill_si_grant(
      res_grid, si_message, si_crbs, time_resource, dmrs_info, si_prbs_tbs.tbs_bytes, pending_messages[si_message]);

  // Record the actual PDSCH slot (current slot + k0) for bookkeeping consumers.
  pending_messages[si_message].pending_pdsch_slot = res_grid.slot + pdsch_td_res_alloc_list[time_resource].k0;
  pending_messages[si_message].completion_pending = true;

  return true;
}

void si_message_scheduler::fill_si_grant(cell_slot_resource_allocator& res_grid,
                                         unsigned                      si_message,
                                         crb_interval                  si_crbs_grant,
                                         uint8_t                       time_resource,
                                         const dmrs_information&       dmrs_info,
                                         unsigned                      tbs,
                                         const message_window_context& message_context)
{
  // System information indicator for SI message as per TS 38.212, Section 7.3.1.2.1 and Table 7.3.1.2.1-2.

  const auto& pdsch_td_res_alloc_list =
      get_si_rnti_pdsch_time_domain_list(cell_cfg.dl_cfg_common.init_dl_bwp.generic_params.cp, cell_cfg.dmrs_typeA_pos);

  // Fill SI-message DCI.
  static const unsigned si_indicator = 1;
  auto&                 si_pdcch     = res_grid.result.dl.dl_pdcchs.back();
  build_dci_f1_0_si_rnti(si_pdcch.dci,
                         cell_cfg.dl_cfg_common.init_dl_bwp,
                         si_crbs_grant,
                         time_resource,
                         expert_cfg.sib1_mcs_index,
                         si_indicator);

  // Add SIBs of the SI-message to list of SIB information to pass to lower layers.
  sib_information& si = res_grid.result.dl.bc.sibs.emplace_back();
  si.si_indicator     = sib_information::si_indicator_type::other_si;
  si.si_msg_index     = si_message;
  si.version          = version;
  si.nof_txs          = message_context.total_nof_tx;

  // Determine if the SI message has already been transmitted within this window or not.
  si.is_repetition = (message_context.nof_tx_in_current_window != 0);

  // Fill PDSCH configuration.
  pdsch_information& pdsch = si.pdsch_cfg;
  build_pdsch_f1_0_si_rnti(pdsch,
                           cell_cfg,
                           tbs,
                           si_pdcch.dci.si_f1_0,
                           si_crbs_grant,
                           pdsch_td_res_alloc_list[time_resource].symbols,
                           dmrs_info);
}
bool si_message_scheduler::has_si_been_transmitted(unsigned si_message,
                                                   unsigned min_reps,
                                                   unsigned min_ago_slots,
                                                   slot_point now_slot) const
{
  if (si_message >= total_tx_count.size()) {
    logger.debug("SI[%u]: index out of range (total_tx_count.size=%zu) -> false",
                 si_message, total_tx_count.size());
    return false;
  }

  if (total_tx_count[si_message] < min_reps) {
    logger.debug("SI[%u]: total_tx=%u < min_reps=%u -> false",
                 si_message, total_tx_count[si_message], min_reps);
    return false;
  }

  const slot_point& last = last_tx_slot[si_message];
  if (not last.valid()) {
    logger.debug("SI[%u]: last_tx invalid -> false", si_message);
    return false;
  }

  unsigned slots_elapsed = now_slot - last;

  logger.debug("SI[%u]: total_tx=%u last_tx=%u slots_elapsed=%u min_ago=%u -> %s",
               si_message,
               total_tx_count[si_message],
               last.to_uint(),
               slots_elapsed,
               min_ago_slots,
               (slots_elapsed >= min_ago_slots ? "true" : "false"));

  return slots_elapsed >= min_ago_slots;
}


bool si_message_scheduler::has_sib_mapping_been_transmitted(unsigned sib_mapping,
                                                            unsigned min_reps,
                                                            unsigned min_ago_slots,
                                                            slot_point now_slot) const
{
  const auto& mappings = cell_cfg.si_message_sib_mapping;
  const auto& last_tx  = cell_cfg.si_last_tx_slot;
  const auto& total_tx = cell_cfg.si_total_tx_count;

  for (unsigned i = 0; i != mappings.size(); ++i) {
    if (static_cast<unsigned>(mappings[i]) != sib_mapping) {
      continue;
    }

    // Guard array bounds.
    if (i >= total_tx.size() or i >= last_tx.size()) {
      logger.debug("SIB%d: index=%u missing tx info (total_tx=%zu, last_tx=%zu)", 
                   sib_mapping, i, total_tx.size(), last_tx.size());
      continue;
    }

    // Check repetition count.
    if (total_tx[i] < min_reps) {
      logger.debug("SIB%d: index=%u total_tx=%u < min_reps=%u -> not satisfied",
                   sib_mapping, i, total_tx[i], min_reps);
      continue;
    }

    const slot_point& last = last_tx[i];
    if (not last.valid()) {
      logger.debug("SIB%d: index=%u last_tx invalid", sib_mapping, i);
      continue;
    }

    unsigned slots_elapsed = now_slot - last;
    logger.debug("SIB%d: index=%u total_tx=%u last_tx=%u slots_elapsed=%u min_ago=%u",
                 sib_mapping, i, total_tx[i], last.to_uint(), slots_elapsed, min_ago_slots);

    if (slots_elapsed >= min_ago_slots) {
      logger.debug("SIB%d: condition satisfied -> returning true", sib_mapping);
      return true;
    }
  }

  logger.debug("SIB%d: no condition matched -> returning false", sib_mapping);
  return false;
}
