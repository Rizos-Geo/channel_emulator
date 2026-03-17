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

#include "du_manager_impl.h"
#include "du_positioning_handler_factory.h"
#include "procedures/cu_configuration_procedure.h"
#include "procedures/du_mac_si_pdu_update_procedure.h"
#include "procedures/du_param_config_procedure.h"
#include "procedures/du_stop_procedure.h"
#include "procedures/du_ue_ric_configuration_procedure.h"
#include "procedures/initial_du_setup_procedure.h"
#include "ntn_orbit_handler.h"
#include "srsran/support/executors/execute_until_success.h"
#include "srsran/ran/ntn.h"
#include "srsran/ran/ntn_utils.h"
#include "srsran/ran/sib/system_info_config.h"
#include "srsran/ran/slot_point.h"
#include "srsran/ran/subcarrier_spacing.h"
#include <arpa/inet.h>
#include <algorithm>
#include <cstdio>
#include <condition_variable>
#include <future>
#include <netinet/in.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

using namespace srsran;
using namespace srs_du;

namespace {
constexpr double sib19_pos_scale_m  = 1.3;
constexpr double sib19_vel_scale_ms = 0.06;

// SIB19 encodes ECEF state in 1.3 m / 0.06 m/s units; decode for propagation/logging.
ecef_coordinates_t decode_sib19_ecef(const ecef_coordinates_t& scaled)
{
  return {scaled.position_x * sib19_pos_scale_m,
          scaled.position_y * sib19_pos_scale_m,
          scaled.position_z * sib19_pos_scale_m,
          scaled.velocity_vx * sib19_vel_scale_ms,
          scaled.velocity_vy * sib19_vel_scale_ms,
          scaled.velocity_vz * sib19_vel_scale_ms};
}

ecef_coordinates_t encode_sib19_ecef(const ecef_coordinates_t& unscaled)
{
  return {unscaled.position_x / sib19_pos_scale_m,
          unscaled.position_y / sib19_pos_scale_m,
          unscaled.position_z / sib19_pos_scale_m,
          unscaled.velocity_vx / sib19_vel_scale_ms,
          unscaled.velocity_vy / sib19_vel_scale_ms,
          unscaled.velocity_vz / sib19_vel_scale_ms};
}

void send_sib19_epoch_udp(unsigned sfn, unsigned subframe, const ecef_coordinates_t& ecef_m)
{
  static int sockfd = -1;
  static sockaddr_in addr{};
  if (sockfd < 0) {
    sockfd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd < 0) {
      return;
    }
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(9100);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
  }

  char buf[256];
  const int len = ::snprintf(buf,
                             sizeof(buf),
                             "SIB19_EPOCH %u %u %.3f %.3f %.3f %.3f %.3f %.3f",
                             sfn,
                             subframe,
                             ecef_m.position_x,
                             ecef_m.position_y,
                             ecef_m.position_z,
                             ecef_m.velocity_vx,
                             ecef_m.velocity_vy,
                             ecef_m.velocity_vz);
  if (len > 0) {
    ::sendto(sockfd, buf, len, 0, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
  }
}
} // namespace

du_manager_impl::du_manager_impl(const du_manager_params& params_) :
  params(params_),
  logger(srslog::fetch_basic_logger("DU-MNG")),
  cell_mng(params),
  cell_res_alloc(params.ran.cells, params.mac.sched_cfg, params.ran.srbs, params.ran.qos, params.test_cfg),
  ue_mng(params, cell_res_alloc),
  positioning_handler(create_du_positioning_handler(params, cell_mng, ue_mng, logger)),
  metrics(params.metrics,
          params.services.du_mng_exec,
          params.services.timers,
          params.f1ap.metrics,
          params.mac.mac_metrics_notif),
  main_ctrl_loop(128),
  sib19_timer_factory(params.services.timers, params.services.du_mng_exec)
{
}

du_manager_impl::~du_manager_impl()
{
  stop();
}

void du_manager_impl::start()
{
  {
    std::unique_lock<std::mutex> lock(mutex);
    if (running) {
      logger.warning("Ignoring start request. Cause: DU Manager already started.");
      return;
    }
  }

  logger.info("DU manager starting...");

  if (not params.services.du_mng_exec.execute(TRACE_TASK([this]() {
        main_ctrl_loop.schedule([this](coro_context<async_task<void>>& ctx) {
          CORO_BEGIN(ctx);

          // Connect to CU-CP and send F1 Setup Request and await for F1 setup response.
          CORO_AWAIT(launch_async<initial_du_setup_procedure>(params, cell_mng, metrics));

          // Signal start() caller thread that the operation is complete.
          std::lock_guard<std::mutex> lock(mutex);
          running = true;
          cvar.notify_all();

          CORO_RETURN();
        });
      }))) {
    report_fatal_error("Unable to initiate DU setup procedure");
  }

  // Block waiting for DU setup to complete.
  std::unique_lock<std::mutex> lock(mutex);
  cvar.wait(lock, [this]() { return running; });

  // Start periodic SIB19 refresh (if applicable).
  start_sib19_refresh_timer();

  logger.info("DU manager started successfully.");
}

void du_manager_impl::start_sib19_refresh_timer()
{
  sib19_states.clear();

  // Collect SIB19 baseline state for each configured cell.
  for (unsigned cell_idx = 0; cell_idx != cell_mng.nof_cells(); ++cell_idx) {
    auto sib19_cfg = cell_mng.get_sib19_config(to_du_cell_index(cell_idx));
    if (!sib19_cfg.has_value()) {
      continue;
    }
    if (!sib19_cfg->refresh_enabled) {
      continue;
    }
    if (!sib19_cfg->ephemeris_info.has_value() ||
        !std::holds_alternative<ecef_coordinates_t>(sib19_cfg->ephemeris_info.value())) {
      continue;
    }

    sib19_refresh_state state{};
    state.base_sib19 = *sib19_cfg;
    if (sib19_cfg->refresh_period_ms.has_value() && sib19_cfg->refresh_period_ms.value() > 0) {
      state.refresh_period_ms = std::chrono::milliseconds(sib19_cfg->refresh_period_ms.value());
    }

    auto& mapper = params.mac.cell_mng.get_time_mapper(to_du_cell_index(cell_idx));
    if (auto last_map = mapper.get_last_mapping()) {
      state.start_time = last_map->time_point;
      state.start_slot = last_map->sl_tx;
    } else {
      state.start_time = std::chrono::system_clock::now();
    }
    state.last_refresh_time = state.start_time;
    state.pending_initial_epoch = true;

    // Align refresh period to SI period if possible (SI period in frames -> 10 ms units).
    auto& cell_cfg = cell_mng.get_cell_cfg(to_du_cell_index(cell_idx));
    if (cell_cfg.si_config.has_value()) {
      for (const auto& si_info : cell_cfg.si_config->si_sched_info) {
        bool carries_sib19 =
            std::any_of(si_info.sib_mapping_info.begin(), si_info.sib_mapping_info.end(), [](sib_type t) {
              return t == sib_type::sib19;
            });
        if (carries_sib19) {
          auto si_period_ms = std::chrono::milliseconds(si_info.si_period_radio_frames * 10);
          state.refresh_period_ms = std::min(state.refresh_period_ms, si_period_ms);
          break;
        }
      }
    }

    sib19_states.emplace(cell_idx, state);
  }

  if (sib19_states.empty()) {
    return;
  }

  // Use the minimum configured period across cells for the timer cadence.
  std::chrono::milliseconds min_period{100};
  for (const auto& kv : sib19_states) {
    min_period = std::min(min_period, kv.second.refresh_period_ms);
  }

  sib19_timer = sib19_timer_factory.create_timer();
  sib19_timer.set(min_period, [this](timer_id_t /*id*/) { schedule_sib19_refresh_tick(); });
  sib19_timer.run();
}

void du_manager_impl::schedule_sib19_refresh_tick()
{
  // Run the refresh logic in the DU manager coroutine scheduler to avoid blocking the timer executor.
  main_ctrl_loop.schedule(launch_async([this](coro_context<async_task<void>>& ctx) {
    CORO_BEGIN(ctx);
    handle_sib19_refresh_tick();

    // Re-arm the timer for the next refresh.
    if (sib19_timer.is_valid()) {
      sib19_timer.run();
    }
    CORO_RETURN();
  }));
}

std::optional<epoch_time_t>
du_manager_impl::build_current_epoch_time(du_cell_index_t cell_index, std::chrono::system_clock::time_point now_tp) const
{
  auto& mapper = params.mac.cell_mng.get_time_mapper(cell_index);

  std::optional<slot_point> epoch_slot = mapper.get_slot_point(now_tp);
  if (!epoch_slot.has_value()) {
    if (auto last = mapper.get_last_mapping()) {
      epoch_slot = last->sl_tx;
    }
  }

  if (!epoch_slot.has_value()) {
    return std::nullopt;
  }

  epoch_time_t epoch{};
  epoch.sfn              = epoch_slot->sfn();
  epoch.subframe_number  = epoch_slot->subframe_index();
  return epoch;
}

std::optional<epoch_time_t>
du_manager_impl::build_sib19_epoch_time(du_cell_index_t cell_index, std::chrono::system_clock::time_point now_tp) const
{
  auto& mapper = params.mac.cell_mng.get_time_mapper(cell_index);

  std::optional<slot_point> sl_now = mapper.get_slot_point(now_tp);
  if (!sl_now.has_value()) {
    if (auto last = mapper.get_last_mapping()) {
      sl_now = last->sl_tx;
    }
  }
  if (!sl_now.has_value()) {
    return std::nullopt;
  }

  const auto& sys_info = cell_mng.get_sys_info(cell_index);
  if (!sys_info.si_sched_cfg.si_sched_cfg.has_value()) {
    return build_current_epoch_time(cell_index, now_tp);
  }
  const auto& si_sched_cfg = *sys_info.si_sched_cfg.si_sched_cfg;

  int sib19_idx = -1;
  for (unsigned i = 0; i < si_sched_cfg.si_messages.size(); ++i) {
    const auto& sibs = si_sched_cfg.si_messages[i].sib_mapping_info;
    if (std::find(sibs.begin(), sibs.end(), sib_type::sib19) != sibs.end()) {
      sib19_idx = static_cast<int>(i);
      break;
    }
  }
  if (sib19_idx < 0) {
    return build_current_epoch_time(cell_index, now_tp);
  }

  const auto& si_msg = si_sched_cfg.si_messages[sib19_idx];
  const unsigned w   = si_sched_cfg.si_window_len_slots;
  if (w == 0 || si_msg.period_radio_frames == 0) {
    return build_current_epoch_time(cell_index, now_tp);
  }

  const unsigned n = static_cast<unsigned>(sib19_idx) + 1;
  unsigned       x = (n - 1) * w;
  if (si_msg.si_window_position.has_value()) {
    x = (si_msg.si_window_position.value() - 1) * w;
  }

  const unsigned N          = sl_now->nof_slots_per_frame();
  const unsigned a          = x % N;
  const unsigned T          = si_msg.period_radio_frames;
  unsigned       target_mod = x / N;
  if (target_mod >= T) {
    target_mod %= T;
  }

  const unsigned cur_sfn  = sl_now->sfn();
  const unsigned cur_mod  = cur_sfn % T;
  const auto     scs      = sl_now->scs();
  slot_point     win_start{};
  slot_point     win_end{};

  // If the window is in the current period and has not ended, use it.
  if (cur_mod == target_mod) {
    win_start = slot_point(scs, cur_sfn, a);
    win_end   = win_start + static_cast<int>(w - 1);
    if (*sl_now <= win_end) {
      epoch_time_t epoch{};
      epoch.sfn             = win_end.sfn();
      epoch.subframe_number = win_end.subframe_index();
      return epoch;
    }
  }

  // Otherwise, jump to the next window.
  unsigned delta_frames = (target_mod + T - cur_mod) % T;
  if (delta_frames == 0) {
    delta_frames = T;
  }
  const unsigned target_sfn = (cur_sfn + delta_frames) % NOF_SFNS;
  win_start                = slot_point(scs, target_sfn, a);
  win_end                  = win_start + static_cast<int>(w - 1);

  epoch_time_t epoch{};
  epoch.sfn             = win_end.sfn();
  epoch.subframe_number = win_end.subframe_index();
  return epoch;
}

std::optional<sib19_info>
du_manager_impl::build_propagated_sib19(du_cell_index_t                  cell_index,
                                        sib19_refresh_state&             state,
                                        std::chrono::system_clock::time_point now_tp) const
{
  return build_propagated_sib19_at_epoch(cell_index, state, now_tp, std::nullopt);
}

std::optional<sib19_info>
du_manager_impl::build_propagated_sib19_at_epoch(du_cell_index_t                  cell_index,
                                                 sib19_refresh_state&             state,
                                                 std::chrono::system_clock::time_point now_tp,
                                                 std::optional<epoch_time_t>       epoch_override) const
{
  // Start from the base SIB19 configured at cell setup.
  sib19_info out = state.base_sib19;

  if (epoch_override.has_value()) {
    out.epoch_time = epoch_override;
  } else if (auto epoch = build_sib19_epoch_time(cell_index, now_tp)) {
    out.epoch_time = epoch;
  }

  // Propagate ephemeris using configured velocity (ECEF) from the baseline start_time.
  if (out.ephemeris_info.has_value() && std::holds_alternative<ecef_coordinates_t>(*out.ephemeris_info)) {
    const auto&          base_ecef_scaled = std::get<ecef_coordinates_t>(*out.ephemeris_info);
    const ecef_coordinates_t base_ecef = decode_sib19_ecef(base_ecef_scaled);
    double                  dt_sec    = std::chrono::duration<double>(now_tp - state.start_time).count();

    // Prefer epoch-to-epoch delta (SFN/subframe) and track wraps across hyperframes.
    if (out.epoch_time.has_value() && state.base_sib19.epoch_time.has_value()) {
      const int total_subframes = static_cast<int>(NOF_SFNS * NOF_SUBFRAMES_PER_FRAME);
      const int base_sf =
          static_cast<int>(state.base_sib19.epoch_time->sfn) * static_cast<int>(NOF_SUBFRAMES_PER_FRAME) +
          static_cast<int>(state.base_sib19.epoch_time->subframe_number);
      const int target_sf = static_cast<int>(out.epoch_time->sfn) * static_cast<int>(NOF_SUBFRAMES_PER_FRAME) +
                            static_cast<int>(out.epoch_time->subframe_number);

      if (!state.epoch_initialized) {
        int diff_sf = target_sf - base_sf;
        if (diff_sf < 0) {
          diff_sf += total_subframes;
        }
        state.cumulative_subframes = diff_sf;
        state.epoch_initialized    = true;
      } else {
        int diff_sf = target_sf - state.last_epoch_subframe;
        if (diff_sf < 0) {
          diff_sf += total_subframes;
        }
        state.cumulative_subframes += diff_sf;
      }
      state.last_epoch_subframe = target_sf;
      dt_sec = static_cast<double>(state.cumulative_subframes) * 1e-3;
    } else if (out.epoch_time.has_value()) {
      // Fall back to wall-time mapping if base epoch is unavailable.
      auto& mapper = params.mac.cell_mng.get_time_mapper(cell_index);
      if (auto last_map = mapper.get_last_mapping()) {
        const auto scs = last_map->sl_tx.scs();
        // epoch_time is expressed in SFN/subframe; pick the first slot of that subframe.
        const unsigned slots_per_subframe = get_nof_slots_per_subframe(scs);
        const unsigned slot_radio_frame_idx = out.epoch_time->subframe_number * slots_per_subframe;
        slot_point epoch_slot(scs, out.epoch_time->sfn, slot_radio_frame_idx);
        if (auto epoch_tp = mapper.get_time_point(epoch_slot)) {
          dt_sec = std::chrono::duration<double>(*epoch_tp - state.start_time).count();
        }
      }
    }
    if (dt_sec < 0.0) {
      dt_sec = 0.0;
    }
    // Propagate in meters/m/s, then re-encode to SIB19 units for transmission.
    const ecef_coordinates_t propagated   = ntn_orbit_handler::propagate(base_ecef, dt_sec);
    out.ephemeris_info                    = encode_sib19_ecef(propagated);
  }

  // Recompute ta-Common for transparent NTN if it was auto-generated at startup.
  if (out.ta_common_autogenerated && out.ntn_gateway_location.has_value() &&
      out.ephemeris_info.has_value() && std::holds_alternative<ecef_coordinates_t>(*out.ephemeris_info)) {
    const auto ecef_m = decode_sib19_ecef(std::get<ecef_coordinates_t>(*out.ephemeris_info));
    const double ta_common_us = compute_ntn_ta_common_usec(out.ntn_gateway_location.value(), ecef_m);
    const double drift_us_per_s = compute_ntn_ta_common_drift_usec_per_s(out.ntn_gateway_location.value(), ecef_m);
    if (!out.ta_info.has_value()) {
      out.ta_info = ta_info_t{0.0, 0.0, 0.0};
    }
    // Store in TA units (same scaling as initial config translator).
    out.ta_info->ta_common = ta_common_us / 0.004072;
    out.ta_info->ta_common_drift = drift_us_per_s / 0.0002;
    out.ta_info->ta_common_drift_variant = 0.0;
  }

  return out;
}

void du_manager_impl::handle_sib19_refresh_tick()
{
  const auto now_tp = std::chrono::system_clock::now();

  for (auto& kv : sib19_states) {
    const du_cell_index_t cell_index = to_du_cell_index(kv.first);
    auto&                 state      = kv.second;
    // One-time initial override so the first SIB19 epoch is close to "now".
    if (state.pending_initial_epoch) {
      const auto epoch_now = build_current_epoch_time(cell_index, now_tp);
      if (epoch_now.has_value()) {
        auto new_sib19 = build_propagated_sib19_at_epoch(cell_index, state, now_tp, epoch_now);
        if (new_sib19.has_value()) {
          state.last_refresh_time     = now_tp;
          state.pending_initial_epoch = false;
          auto refreshed_cfg = cell_mng.refresh_sib19(cell_index, *new_sib19);
          if (refreshed_cfg.has_value()) {
            auto sys_info = *refreshed_cfg;
            schedule_async_task(launch_async([this, cell_index, sys_info = std::move(sys_info)](
                                                 coro_context<async_task<void>>& ctx) mutable {
              mac_cell_reconfig_request req;
              req.new_sys_info = sys_info;
              CORO_BEGIN(ctx);
              CORO_AWAIT(params.mac.cell_mng.get_cell_controller(cell_index).reconfigure(req));
              CORO_RETURN();
            }));
            // Skip normal refresh on this tick since we just updated.
            continue;
          }
        }
      }
    }
    // Honor per-cell refresh period.
    const auto elapsed = now_tp - state.last_refresh_time;
    if (elapsed < state.refresh_period_ms) {
      continue;
    }
    auto new_sib19 = build_propagated_sib19(cell_index, state, now_tp);
    if (!new_sib19.has_value()) {
      continue;
    }
    double pos_x_km = 0.0;
    double pos_y_km = 0.0;
    double pos_z_km = 0.0;
    double vel_vx   = 0.0;
    double vel_vy   = 0.0;
    double vel_vz   = 0.0;
    if (new_sib19->ephemeris_info.has_value() &&
        std::holds_alternative<ecef_coordinates_t>(*new_sib19->ephemeris_info)) {
      const auto ecef_m = decode_sib19_ecef(std::get<ecef_coordinates_t>(*new_sib19->ephemeris_info));
      pos_x_km = ecef_m.position_x / 1000.0;
      pos_y_km = ecef_m.position_y / 1000.0;
      pos_z_km = ecef_m.position_z / 1000.0;
      vel_vx   = ecef_m.velocity_vx;
      vel_vy   = ecef_m.velocity_vy;
      vel_vz   = ecef_m.velocity_vz;
    }

    logger.info("SIB19 refresh: cell={} elapsed_ms={} epoch_sfn={} epoch_sub={} pos=({:.1f},{:.1f},{:.1f}) vel=({:.1f},{:.1f},{:.1f})",
                fmt::underlying(cell_index),
                std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count(),
                new_sib19->epoch_time.has_value() ? new_sib19->epoch_time->sfn : 0,
                new_sib19->epoch_time.has_value() ? new_sib19->epoch_time->subframe_number : 0,
                pos_x_km,
                pos_y_km,
                pos_z_km,
                vel_vx,
                vel_vy,
                vel_vz);
    if (new_sib19->epoch_time.has_value()) {
      if (new_sib19->ephemeris_info.has_value() &&
          std::holds_alternative<ecef_coordinates_t>(*new_sib19->ephemeris_info)) {
        send_sib19_epoch_udp(new_sib19->epoch_time->sfn,
                             new_sib19->epoch_time->subframe_number,
                             decode_sib19_ecef(std::get<ecef_coordinates_t>(*new_sib19->ephemeris_info)));
      }
    }
    // Update last_refresh_time only when we actually refresh.
    state.last_refresh_time = now_tp;

    auto refreshed_cfg = cell_mng.refresh_sib19(cell_index, *new_sib19);
    if (!refreshed_cfg.has_value()) {
      continue;
    }

    // Push the refreshed SI down to MAC/Scheduler.
    auto sys_info = *refreshed_cfg;
    schedule_async_task(launch_async([this, cell_index, sys_info = std::move(sys_info)](
                                         coro_context<async_task<void>>& ctx) mutable {
      mac_cell_reconfig_request req;
      req.new_sys_info = sys_info;
      CORO_BEGIN(ctx);
      CORO_AWAIT(params.mac.cell_mng.get_cell_controller(cell_index).reconfigure(req));
      CORO_RETURN();
    }));
  }
}

void du_manager_impl::stop()
{
  {
    // Avoid stopping the DU Manager multiple times.
    std::lock_guard<std::mutex> lock(mutex);
    if (not running) {
      return;
    }
  }

  while (not params.services.du_mng_exec.execute(TRACE_TASK([this]() { handle_du_stop_request(); }))) {
    logger.error("Unable to dispatch DU Manager shutdown. Retrying...");
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    return;
  }

  // Wait for the DU Manager thread to signal that the stop was completed.
  std::unique_lock<std::mutex> lock(mutex);
  cvar.wait(lock, [this]() { return not running; });
}

void du_manager_impl::handle_ul_ccch_indication(const ul_ccch_indication_message& msg)
{
  // Switch DU Manager exec context
  if (not params.services.du_mng_exec.execute(TRACE_TASK([this, msg = std::move(msg)]() {
        // Start UE create procedure
        ue_mng.handle_ue_create_request(msg);
      }))) {
    logger.warning("Discarding UL-CCCH message cell={} tc-rnti={} slot_rx={}. Cause: DU manager task queue is full",
                   fmt::underlying(msg.cell_index),
                   msg.tc_rnti,
                   msg.slot_rx);
  }
}

void du_manager_impl::handle_du_stop_request()
{
  if (not running) {
    // Already stopped.
    return;
  }

  // Start DU stop procedure.
  schedule_async_task(launch_async([this](coro_context<async_task<void>>& ctx) {
    CORO_BEGIN(ctx);

    if (not running) {
      // Already stopped.
      CORO_EARLY_RETURN();
    }

    // Tear down activity in remaining layers.
    CORO_AWAIT(launch_async<du_stop_procedure>(ue_mng, cell_mng, params.f1ap.conn_mng));

    // DU stop successfully finished.
    // Dispatch main async task loop destruction via defer so that the current coroutine ends successfully.
    while (not params.services.du_mng_exec.defer(TRACE_TASK([this]() {
      // Let main loop go out of scope and be destroyed.
      auto main_loop = main_ctrl_loop.request_stop();

      std::lock_guard<std::mutex> lock(mutex);
      running = false;
      cvar.notify_all();
    }))) {
      logger.warning("Unable to stop DU Manager. Retrying...");
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    CORO_RETURN();
  }));
}

du_ue_index_t du_manager_impl::find_unused_du_ue_index()
{
  return ue_mng.find_unused_du_ue_index();
}

async_task<void> du_manager_impl::handle_f1_reset_request(const std::vector<du_ue_index_t>& ues_to_reset)
{
  return ue_mng.handle_f1_reset_request(ues_to_reset);
}

async_task<gnbcu_config_update_response>
du_manager_impl::handle_cu_context_update_request(const gnbcu_config_update_request& request)
{
  return launch_async<cu_configuration_procedure>(request, cell_mng, ue_mng, params, metrics);
}

async_task<f1ap_ue_context_creation_response>
du_manager_impl::handle_ue_context_creation(const f1ap_ue_context_creation_request& request)
{
  return ue_mng.handle_ue_create_request(request);
}

async_task<f1ap_ue_context_update_response>
du_manager_impl::handle_ue_context_update(const f1ap_ue_context_update_request& request)
{
  return ue_mng.handle_ue_config_request(request);
}

async_task<void> du_manager_impl::handle_ue_delete_request(const f1ap_ue_delete_request& request)
{
  return ue_mng.handle_ue_delete_request(request);
}

async_task<void> du_manager_impl::handle_ue_deactivation_request(du_ue_index_t ue_index)
{
  return ue_mng.handle_ue_deactivation_request(ue_index);
}

void du_manager_impl::handle_ue_reestablishment(du_ue_index_t new_ue_index, du_ue_index_t old_ue_index)
{
  ue_mng.handle_reestablishment_request(new_ue_index, old_ue_index);
}

void du_manager_impl::handle_ue_config_applied(du_ue_index_t ue_index)
{
  ue_mng.handle_ue_config_applied(ue_index);
}

size_t du_manager_impl::nof_ues()
{
  // TODO: This is temporary code.
  std::promise<size_t> p;
  std::future<size_t>  fut = p.get_future();
  if (not params.services.du_mng_exec.execute(TRACE_TASK([this, &p]() { p.set_value(ue_mng.nof_ues()); }))) {
    logger.warning("Unable to compute the number of UEs active in the DU");
    return std::numeric_limits<size_t>::max();
  }
  return fut.get();
}

mac_cell_time_mapper& du_manager_impl::get_time_mapper()
{
  return params.mac.cell_mng.get_time_mapper(to_du_cell_index(0));
}

async_task<du_mac_sched_control_config_response>
du_manager_impl::configure_ue_mac_scheduler(du_mac_sched_control_config reconf)
{
  return launch_async<du_ue_ric_configuration_procedure>(reconf, ue_mng, params);
}

du_param_config_response du_manager_impl::handle_operator_config_request(const du_param_config_request& req)
{
  std::promise<du_param_config_response> p;
  std::future<du_param_config_response>  fut = p.get_future();

  // Switch to DU manager execution context.
  execute_until_success(params.services.du_mng_exec, params.services.timers, [this, req, &p]() {
    // Dispatch common task.
    schedule_async_task(launch_async([&](coro_context<async_task<void>>& ctx) {
      CORO_BEGIN(ctx);

      // Launch config procedure.
      CORO_AWAIT_VALUE(auto resp, launch_async<du_param_config_procedure>(req, params, cell_mng));

      // signal back to caller.
      p.set_value(resp);

      CORO_RETURN();
    }));
  });

  return fut.get();
}

void du_manager_impl::handle_si_pdu_update(const du_si_pdu_update_request& req)
{
  schedule_async_task(launch_async([&req, this](coro_context<async_task<void>>& ctx) {
    CORO_BEGIN(ctx);

    if (not running) {
      // Already stopped.
      CORO_EARLY_RETURN();
    }
    CORO_AWAIT(start_du_mac_si_pdu_update(req, params, cell_mng));

    CORO_RETURN();
  }));
}
