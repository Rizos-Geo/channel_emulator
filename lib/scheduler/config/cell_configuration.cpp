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

#include "cell_configuration.h"
#include "srsran/ran/band_helper.h"
#include "srsran/ran/resource_block.h"
#include "srsran/ran/ssb/ssb_mapping.h"
#include "srsran/srslog/srslog.h"

using namespace srsran;

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

cell_configuration::cell_configuration(const scheduler_expert_config&                  expert_cfg_,
                                       const sched_cell_configuration_request_message& msg) :
  expert_cfg(expert_cfg_),
  cell_index(msg.cell_index),
  cell_group_index(msg.cell_group_index),
  pci(msg.pci),
  scs_common(msg.scs_common),
  nof_dl_prbs(get_max_Nprb(msg.dl_carrier.carrier_bw_mhz, scs_common, frequency_range::FR1)),
  nof_ul_prbs(get_max_Nprb(msg.ul_carrier.carrier_bw_mhz, scs_common, frequency_range::FR1)),
  nof_slots_per_frame(get_nof_slots_per_subframe(msg.dl_cfg_common.init_dl_bwp.generic_params.scs) *
                      NOF_SUBFRAMES_PER_FRAME),
  dl_cfg_common(msg.dl_cfg_common),
  ul_cfg_common(msg.ul_cfg_common),
  tdd_cfg_common(msg.tdd_ul_dl_cfg_common),
  dl_carrier(msg.dl_carrier),
  ssb_cfg(msg.ssb_config),
  dmrs_typeA_pos(msg.dmrs_typeA_pos),
  ul_carrier(msg.ul_carrier),
  coreset0(msg.coreset0),
  searchspace0(msg.searchspace0),
  pucch_guardbands(msg.pucch_guardbands),
  zp_csi_rs_list(msg.zp_csi_rs_list),
  nzp_csi_rs_list(msg.nzp_csi_rs_res_list),
  dl_data_to_ul_ack(msg.dl_data_to_ul_ack),
  rrm_policy_members(msg.rrm_policy_members),
  cfra_enabled(msg.cfra_enabled),
  // SSB derived params.
  ssb_case(band_helper::get_ssb_pattern(msg.dl_carrier.band, msg.ssb_config.scs)),
  paired_spectrum(band_helper::is_paired_spectrum(msg.dl_carrier.band)),
  band(msg.dl_carrier.band),
  L_max(ssb_get_L_max(msg.ssb_config.scs, msg.dl_carrier.arfcn_f_ref, msg.dl_carrier.band)),
  ntn_cs_koffset(msg.ntn_cs_koffset),
  harq_feedback_disabled(msg.harq_feedback_disabled)
{
  if (tdd_cfg_common.has_value()) {
    // Cache list of DL and UL slots in case of TDD
    const unsigned tdd_period_slots = nof_slots_per_tdd_period(*msg.tdd_ul_dl_cfg_common);
    dl_symbols_per_slot_lst.resize(tdd_period_slots);
    ul_symbols_per_slot_lst.resize(tdd_period_slots);
    for (unsigned slot_period_idx = 0; slot_period_idx < dl_symbols_per_slot_lst.size(); ++slot_period_idx) {
      dl_symbols_per_slot_lst[slot_period_idx] = get_active_tdd_dl_symbols(*msg.tdd_ul_dl_cfg_common,
                                                                           slot_period_idx,
                                                                           dl_cfg_common.init_dl_bwp.generic_params.cp)
                                                     .length();
      ul_symbols_per_slot_lst[slot_period_idx] = get_active_tdd_ul_symbols(*msg.tdd_ul_dl_cfg_common,
                                                                           slot_period_idx,
                                                                           ul_cfg_common.init_ul_bwp.generic_params.cp)
                                                     .length();
    }
  }
}

/*
Implementation-defined gating: used to delay SIB‑dependent behaviour (e.g., applying NTN
cell‑specific k_offset) until the relevant SI has actually aired so UEs could have read it.
Returns true only when the requested SIB mapping was transmitted (wrap‑aware).
For SIB19 we also allow “first known tx slot reached”; for others we require
at least min_reps transmissions and ≥ min_ago_slots since the last tx. However, this is not currently used.
*/
bool cell_configuration::has_sib_mapping_been_transmitted(unsigned sib_mapping,
                                                         unsigned min_reps,
                                                         unsigned min_ago_slots,
                                                         slot_point now_slot) const
{
  auto& logger = srslog::fetch_basic_logger("SCHED");


  if (sib_mapping == 19) {
    if (sib19_first_tx_slot.valid()) {
      if (now_slot >= sib19_first_tx_slot) {
       // logger.info("SIB19 first tx slot={} reached (now={}) -> true",
          //          sib19_first_tx_slot.to_uint(),
          //          now_slot.to_uint());
        return true;
      }
      logger.info("SIB19 first tx scheduled at slot={} but now={} -> false",
                  sib19_first_tx_slot.to_uint(),
                  now_slot.to_uint());
      return false;
    }
    for (unsigned i = 0; i != si_message_sib_mapping.size(); ++i) {
      if (si_message_sib_mapping[i] != 19) {
        continue;
      }

      const unsigned total_tx = i < si_total_tx_count.size() ? si_total_tx_count[i] : 0;
      const bool     last_valid = (i < si_last_tx_slot.size()) && si_last_tx_slot[i].valid();
      const bool     tx_in_past = last_valid ? (si_last_tx_slot[i] <= now_slot) : false;

      if (total_tx > 0) {
        if (tx_in_past) {
          logger.info("SIB19 condition satisfied for si_idx={} -> true", i);
          return true;
        }
       /* logger.info("SIB19 already transmitted (total_tx={}) but actual tx slot={} is still ahead of now={}",
                    total_tx,
                    last_valid ? si_last_tx_slot[i].to_uint() : 0U,
                    now_slot.to_uint());*/
      }
    }

    logger.info("SIB19 condition not satisfied -> false");
    return false;
  }

  for (unsigned i = 0; i != si_message_sib_mapping.size(); ++i) {
    if (si_message_sib_mapping[i] == static_cast<int>(sib_mapping)) {
      if (si_total_tx_count.size() <= i) {
        logger.info("SIB{} check si_idx={} total_tx array out of range (total_tx_size={})", sib_mapping, i, si_total_tx_count.size());
        continue;
      }
      if (si_total_tx_count[i] < min_reps) {
        logger.info("SIB{} check si_idx={} total_tx={} < min_reps={}", sib_mapping, i, si_total_tx_count[i], min_reps);
        continue;
      }
      const slot_point& last = si_last_tx_slot[i];
      if (not last.valid()) {
        logger.info("SIB{} check si_idx={} last slot invalid", sib_mapping, i);
        continue;
      }

      if (last > now_slot) {
        logger.info("SIB{} check si_idx={} last slot={} still in future (now={})", sib_mapping, i, last.to_uint(), now_slot.to_uint());
        continue;
      }
      unsigned slots_elapsed = now_slot - last;
      logger.info("SIB{} check si_idx={} slots_elapsed={} min_ago_slots={}", sib_mapping, i, slots_elapsed, min_ago_slots);
      if (slots_elapsed >= min_ago_slots) {
        logger.info("SIB{} condition satisfied for si_idx={} -> true", sib_mapping, i);
        return true;
      }
    }
  }
  logger.info("SIB{} condition not satisfied -> false", sib_mapping);
  return false;
}
