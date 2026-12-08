// Project RoboOrchard
//
// Copyright (c) 2024-2026 Horizon Robotics. All Rights Reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//       http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or
// implied. See the License for the specific language governing
// permissions and limitations under the License.

#include "robo_orchard_deploy_ros2/trajectory_stitcher.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

#ifdef ROBO_ORCHARD_HAVE_OSQP
#include <osqp.h>
#endif

namespace robo_orchard_deploy_ros2 {

namespace {

std::array<double, 3> EvalCubic(const CubicSegment& seg, double dt, double t) {
  const int n_u = static_cast<int>(seg.u.size());
  int k = static_cast<int>(t / dt);
  k = std::clamp(k, 0, n_u - 1);
  const double tau = t - static_cast<double>(k) * dt;
  const double tau2 = tau * tau;
  const double tau3 = tau2 * tau;
  return {
      seg.x[k] + seg.v[k] * tau + 0.5 * seg.a[k] * tau2 +
          seg.u[k] * tau3 / 6.0,
      seg.v[k] + seg.a[k] * tau + 0.5 * seg.u[k] * tau2,
      seg.a[k] + seg.u[k] * tau,
  };
}

std::vector<double> SampleCubic(
    const CubicSegment& seg, double dt, const std::vector<double>& t_out) {
  const int n_u = static_cast<int>(seg.u.size());
  std::vector<double> out(t_out.size(), 0.0);
  for (size_t i = 0; i < t_out.size(); ++i) {
    int k = static_cast<int>(t_out[i] / dt);
    k = std::clamp(k, 0, n_u - 1);
    const double tau = t_out[i] - static_cast<double>(k) * dt;
    const double tau2 = tau * tau;
    const double tau3 = tau2 * tau;
    out[i] = seg.x[k] + seg.v[k] * tau + 0.5 * seg.a[k] * tau2 +
             seg.u[k] * tau3 / 6.0;
  }
  return out;
}

double Interp1D(
    double t,
    const std::vector<double>& xp,
    const std::vector<double>& fp) {
  if (xp.empty()) {
    return 0.0;
  }
  if (t <= xp.front()) {
    return fp.front();
  }
  if (t >= xp.back()) {
    return fp.back();
  }
  const auto it = std::upper_bound(xp.begin(), xp.end(), t);
  const size_t idx = static_cast<size_t>(std::distance(xp.begin(), it));
  const double x0 = xp[idx - 1];
  const double x1 = xp[idx];
  const double alpha = (t - x0) / (x1 - x0);
  return fp[idx - 1] + alpha * (fp[idx] - fp[idx - 1]);
}

}  // namespace

#ifdef ROBO_ORCHARD_HAVE_OSQP

class PiecewiseJerkQP {
 public:
  PiecewiseJerkQP(int n, const TrajectoryStitchConfig& config)
      : n_(n), nx_(3 * (n + 1)), nv_(nx_ + n) {
    const double dt = config.solver_dt;
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;

    w_.assign(static_cast<size_t>(n + 1), config.track_weight);
    w_.back() += config.terminal_track_weight;
    w_[0] = 0.0;

    std::vector<OSQPFloat> p_diag(static_cast<size_t>(nv_), 0.0);
    for (int k = 0; k <= n; ++k) {
      p_diag[static_cast<size_t>(3 * k)] = w_[static_cast<size_t>(k)];
      p_diag[static_cast<size_t>(3 * k + 2)] += config.acceleration_weight;
    }
    p_diag[static_cast<size_t>(nx_ - 2)] += config.terminal_velocity_weight;
    p_diag[static_cast<size_t>(nx_ - 1)] += config.terminal_acceleration_weight;
    for (int k = 0; k < n; ++k) {
      p_diag[static_cast<size_t>(nx_ + k)] = config.jerk_weight;
    }

    // Build diagonal P in CSC format (upper triangular).
    std::vector<OSQPFloat> p_x;
    std::vector<OSQPInt> p_i;
    std::vector<OSQPInt> p_p(static_cast<size_t>(nv_ + 1), 0);
    p_x.reserve(static_cast<size_t>(nv_));
    p_i.reserve(static_cast<size_t>(nv_));
    for (int col = 0; col < nv_; ++col) {
      p_p[static_cast<size_t>(col)] = static_cast<OSQPInt>(p_x.size());
      const OSQPFloat val = static_cast<OSQPFloat>(2.0 * p_diag[static_cast<size_t>(col)]);
      if (val != 0.0) {
        p_i.push_back(static_cast<OSQPInt>(col));
        p_x.push_back(val);
      }
    }
    p_p[static_cast<size_t>(nv_)] = static_cast<OSQPInt>(p_x.size());

    // Build A by column (CSC format requires sorted row indices per column).
    const int n_rows = 3 + 6 * n;
    std::vector<std::vector<std::pair<int, double>>> col_entries(
        static_cast<size_t>(nv_));
    auto put = [&](int r, int c, double v) {
      col_entries[static_cast<size_t>(c)].emplace_back(r, v);
    };

    for (int r = 0; r < 3; ++r) {
      put(r, r, 1.0);
    }
    for (int k = 0; k < n; ++k) {
      const int r0 = 3 + 3 * k;
      const int xk = 3 * k;
      const int xk1 = 3 * (k + 1);
      const int uk = nx_ + k;
      put(r0, xk1, 1.0);
      put(r0, xk, -1.0);
      put(r0, xk + 1, -dt);
      put(r0, xk + 2, -dt2 / 2.0);
      put(r0, uk, -dt3 / 6.0);
      put(r0 + 1, xk1 + 1, 1.0);
      put(r0 + 1, xk + 1, -1.0);
      put(r0 + 1, xk + 2, -dt);
      put(r0 + 1, uk, -dt2 / 2.0);
      put(r0 + 2, xk1 + 2, 1.0);
      put(r0 + 2, xk + 2, -1.0);
      put(r0 + 2, uk, -dt);
    }
    int row = 3 + 3 * n;
    for (int k = 1; k <= n; ++k) {
      put(row++, 3 * k + 1, 1.0);
    }
    for (int k = 1; k <= n; ++k) {
      put(row++, 3 * k + 2, 1.0);
    }
    for (int k = 0; k < n; ++k) {
      put(row++, nx_ + k, 1.0);
    }

    std::vector<OSQPFloat> a_x;
    std::vector<OSQPInt> a_i;
    std::vector<OSQPInt> a_p(static_cast<size_t>(nv_ + 1), 0);
    for (int col = 0; col < nv_; ++col) {
      auto& entries = col_entries[static_cast<size_t>(col)];
      std::sort(
          entries.begin(),
          entries.end(),
          [](const auto& a, const auto& b) { return a.first < b.first; });
      a_p[static_cast<size_t>(col)] = static_cast<OSQPInt>(a_x.size());
      for (const auto& [r, v] : entries) {
        a_i.push_back(static_cast<OSQPInt>(r));
        a_x.push_back(static_cast<OSQPFloat>(v));
      }
    }
    a_p[static_cast<size_t>(nv_)] = static_cast<OSQPInt>(a_x.size());

    lo_.assign(static_cast<size_t>(n_rows), 0.0);
    hi_.assign(static_cast<size_t>(n_rows), 0.0);
    const int b = 3 + 3 * n;
    const std::array<std::pair<int, double>, 3> bounds = {{
        {0, config.max_velocity},
        {n, config.max_acceleration},
        {2 * n, config.max_jerk},
    }};
    for (const auto& [offset, bound] : bounds) {
      for (int k = 0; k < n; ++k) {
        lo_[static_cast<size_t>(b + offset + k)] = static_cast<OSQPFloat>(-bound);
        hi_[static_cast<size_t>(b + offset + k)] = static_cast<OSQPFloat>(bound);
      }
    }

    q_.assign(static_cast<size_t>(nv_), 0.0);

    OSQPCscMatrix* p_mat = OSQPCscMatrix_new(
        static_cast<OSQPInt>(nv_),
        static_cast<OSQPInt>(nv_),
        static_cast<OSQPInt>(p_x.size()),
        p_x.data(),
        p_i.data(),
        p_p.data());
    OSQPCscMatrix* a_mat = OSQPCscMatrix_new(
        static_cast<OSQPInt>(n_rows),
        static_cast<OSQPInt>(nv_),
        static_cast<OSQPInt>(a_x.size()),
        a_x.data(),
        a_i.data(),
        a_p.data());

    OSQPSettings* settings = OSQPSettings_new();
    osqp_set_default_settings(settings);
    settings->verbose = 0;
    settings->warm_starting = 1;
    settings->polishing = 1;
    settings->eps_abs = 1e-4;
    settings->eps_rel = 1e-4;

    const OSQPInt exitflag = osqp_setup(
        &solver_,
        p_mat,
        q_.data(),
        a_mat,
        lo_.data(),
        hi_.data(),
        static_cast<OSQPInt>(n_rows),
        static_cast<OSQPInt>(nv_),
        settings);
    OSQPSettings_free(settings);
    OSQPCscMatrix_free(p_mat);
    OSQPCscMatrix_free(a_mat);

    if (exitflag != 0) {
      solver_ = nullptr;
    }
  }

  ~PiecewiseJerkQP() {
    if (solver_ != nullptr) {
      osqp_cleanup(solver_);
      solver_ = nullptr;
    }
  }

  std::optional<CubicSegment> Solve(
      const std::array<double, 3>& x0,
      const std::vector<double>& ref) {
    if (solver_ == nullptr) {
      return std::nullopt;
    }
    std::fill(q_.begin(), q_.end(), 0.0);
    for (int k = 0; k <= n_; ++k) {
      q_[static_cast<size_t>(3 * k)] =
          static_cast<OSQPFloat>(-2.0 * w_[static_cast<size_t>(k)] * ref[static_cast<size_t>(k)]);
    }
    for (int r = 0; r < 3; ++r) {
      lo_[static_cast<size_t>(r)] = static_cast<OSQPFloat>(x0[static_cast<size_t>(r)]);
      hi_[static_cast<size_t>(r)] = static_cast<OSQPFloat>(x0[static_cast<size_t>(r)]);
    }
    if (osqp_update_data_vec(solver_, q_.data(), lo_.data(), hi_.data()) != 0) {
      return std::nullopt;
    }
    if (osqp_solve(solver_) != 0) {
      return std::nullopt;
    }
    const OSQPInt status = solver_->info->status_val;
    if (status != OSQP_SOLVED && status != OSQP_SOLVED_INACCURATE) {
      return std::nullopt;
    }
    CubicSegment seg;
    seg.x.resize(static_cast<size_t>(n_ + 1));
    seg.v.resize(static_cast<size_t>(n_ + 1));
    seg.a.resize(static_cast<size_t>(n_ + 1));
    seg.u.resize(static_cast<size_t>(n_));
    for (int k = 0; k <= n_; ++k) {
      seg.x[static_cast<size_t>(k)] = solver_->solution->x[3 * k];
      seg.v[static_cast<size_t>(k)] = solver_->solution->x[3 * k + 1];
      seg.a[static_cast<size_t>(k)] = solver_->solution->x[3 * k + 2];
    }
    for (int k = 0; k < n_; ++k) {
      seg.u[static_cast<size_t>(k)] = solver_->solution->x[nx_ + k];
    }
    return seg;
  }

 private:
  int n_;
  int nx_;
  int nv_;
  std::vector<double> w_;
  std::vector<OSQPFloat> q_;
  std::vector<OSQPFloat> lo_;
  std::vector<OSQPFloat> hi_;
  OSQPSolver* solver_ = nullptr;
};

#else

class PiecewiseJerkQP {
 public:
  PiecewiseJerkQP(int, const TrajectoryStitchConfig&) {}
  std::optional<CubicSegment> Solve(
      const std::array<double, 3>&, const std::vector<double>&) {
    return std::nullopt;
  }
};

#endif

TrajectoryStitcher::TrajectoryStitcher(
    const std::optional<TrajectoryStitchConfig>& config,
    double control_frequency,
    std::vector<std::string> keys,
    rclcpp::Logger logger)
    : config_(config),
      keys_(std::move(keys)),
      logger_(std::move(logger)),
      enabled_(config.has_value()),
      dt_ctrl_(1.0 / control_frequency) {
  if (!enabled_) {
    return;
  }
#ifndef ROBO_ORCHARD_HAVE_OSQP
  enabled_ = false;
  RCLCPP_ERROR(
      logger_,
      "trajectory_stitch is configured but osqp is not installed; "
      "installing chunks unchanged.");
#endif
}

TrajectoryStitcher::~TrajectoryStitcher() = default;

void TrajectoryStitcher::Reset() {
  if (!enabled_) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  ++reset_generation_;
  live_.reset();
  pending_.reset();
}

void TrajectoryStitcher::DiscardPending() {
  if (!enabled_) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  pending_.reset();
}

void TrajectoryStitcher::Commit() {
  if (!enabled_) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  live_ = std::move(pending_);
  pending_.reset();
}

ActionChunk TrajectoryStitcher::Stitch(
    ActionChunk actions,
    int install_idx,
    int prev_ran,
    const ActionChunk* held_actions) {
  if (!enabled_ || !config_.has_value()) {
    return actions;
  }

  uint64_t reset_generation = 0;
  std::optional<std::pair<std::vector<CubicSegment>, double>> live_trajectory;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    reset_generation = reset_generation_;
    live_trajectory = live_;
    pending_.reset();
  }

  const auto& cfg = *config_;
  const double dt_qp = cfg.solver_dt;

  if (keys_.empty()) {
    return actions;
  }

  std::vector<const std::vector<std::vector<double>>*> sequences;
  sequences.reserve(keys_.size());
  size_t n_steps_in = 0;
  for (size_t i = 0; i < keys_.size(); ++i) {
    const auto it = actions.find(keys_[i]);
    if (it == actions.end() || it->second.empty()) {
      return actions;
    }
    if (i == 0) {
      n_steps_in = it->second.size();
    } else if (it->second.size() != n_steps_in) {
      return actions;
    }
    sequences.push_back(&it->second);
  }

  const size_t start = static_cast<size_t>(std::max(0, install_idx));
  if (start >= n_steps_in) {
    return actions;
  }

  std::vector<size_t> widths;
  widths.reserve(sequences.size());
  size_t n_j = 0;
  for (const auto* seq : sequences) {
    widths.push_back((*seq)[0].size());
    n_j += (*seq)[0].size();
  }
  if (n_j == 0) {
    return actions;
  }

  const size_t n_steps = n_steps_in - start;
  // ref_by_joint[d][s] for s in [0, n_steps)
  std::vector<std::vector<double>> ref_by_joint(
      n_j, std::vector<double>(n_steps, 0.0));
  size_t col_offset = 0;
  for (size_t k = 0; k < sequences.size(); ++k) {
    const auto& seq = *sequences[k];
    const size_t w = widths[k];
    for (size_t s = 0; s < n_steps; ++s) {
      for (size_t j = 0; j < w; ++j) {
        ref_by_joint[col_offset + j][s] = seq[start + s][j];
      }
    }
    col_offset += w;
  }

  std::vector<double> t_ctrl(n_steps, 0.0);
  for (size_t s = 0; s < n_steps; ++s) {
    t_ctrl[s] = static_cast<double>(s) * dt_ctrl_;
  }

  int n_qp = static_cast<int>(
      std::ceil(t_ctrl.back() / dt_qp / static_cast<double>(cfg.horizon_quantum)));
  n_qp = std::max(3, n_qp * cfg.horizon_quantum);

  std::vector<double> t_qp(static_cast<size_t>(n_qp + 1), 0.0);
  for (int i = 0; i <= n_qp; ++i) {
    t_qp[static_cast<size_t>(i)] = static_cast<double>(i) * dt_qp;
  }

  std::vector<std::vector<double>> ref_qp(
      n_j, std::vector<double>(static_cast<size_t>(n_qp + 1), 0.0));
  for (size_t d = 0; d < n_j; ++d) {
    for (int i = 0; i <= n_qp; ++i) {
      ref_qp[d][static_cast<size_t>(i)] =
          Interp1D(t_qp[static_cast<size_t>(i)], t_ctrl, ref_by_joint[d]);
    }
  }

  std::vector<std::array<double, 3>> state(n_j, {0.0, 0.0, 0.0});
  bool state_set = false;
  if (held_actions != nullptr) {
    size_t offset = 0;
    bool ok = true;
    for (size_t k = 0; k < keys_.size(); ++k) {
      const auto it = held_actions->find(keys_[k]);
      if (it == held_actions->end() || it->second.empty() ||
          it->second.back().size() != widths[k]) {
        ok = false;
        break;
      }
      for (size_t j = 0; j < widths[k]; ++j) {
        state[offset + j] = {it->second.back()[j], 0.0, 0.0};
      }
      offset += widths[k];
    }
    state_set = ok;
  } else if (live_trajectory.has_value() &&
             live_trajectory->first.size() == n_j) {
    const auto& [live, live_t0] = *live_trajectory;
    const double t =
        live_t0 + static_cast<double>(std::max(0, prev_ran)) * dt_ctrl_;
    double max_diff = 0.0;
    for (size_t d = 0; d < n_j; ++d) {
      state[d] = EvalCubic(live[d], dt_qp, t);
      max_diff = std::max(max_diff, std::abs(state[d][0] - ref_qp[d][0]));
    }
    state_set = true;
    const int live_ctrl = static_cast<int>(std::llround(
        static_cast<double>(live[0].u.size()) * dt_qp / dt_ctrl_));
    if (prev_ran > live_ctrl) {
      ++n_overrun_;
      RCLCPP_ERROR(
          logger_,
          "Stitch handoff extrapolated: prev_ran=%d > %d steps, %.3f rad "
          "from the chunk",
          prev_ran,
          live_ctrl,
          max_diff);
    }
  }
  if (!state_set) {
    for (size_t d = 0; d < n_j; ++d) {
      state[d] = {ref_qp[d][0], 0.0, 0.0};
    }
  }

  auto qp_it = qp_cache_.find(n_qp);
  if (qp_it == qp_cache_.end()) {
    qp_it = qp_cache_
                .emplace(n_qp, std::make_unique<PiecewiseJerkQP>(n_qp, cfg))
                .first;
  }
  auto& qp = *qp_it->second;

  std::vector<std::vector<double>> out_by_joint(n_j);
  std::vector<CubicSegment> solved;
  solved.reserve(n_j);
  for (size_t d = 0; d < n_j; ++d) {
    auto res = qp.Solve(state[d], ref_qp[d]);
    if (!res.has_value()) {
      ++n_failed_;
      static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(
          logger_,
          steady_clock,
          5000,
          "Stitch solve failed on joint %zu (total_failed=%zu); installing the chunk unchanged.",
          d,
          n_failed_);
      return actions;
    }
    out_by_joint[d] = SampleCubic(*res, dt_qp, t_ctrl);
    solved.push_back(std::move(*res));
  }

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (reset_generation == reset_generation_) {
      pending_ = std::make_pair(std::move(solved), 0.0);
    }
  }
  ++n_solved_;

  col_offset = 0;
  for (size_t k = 0; k < keys_.size(); ++k) {
    auto& seq = actions[keys_[k]];
    const size_t w = widths[k];
    for (size_t s = 0; s < n_steps; ++s) {
      for (size_t j = 0; j < w; ++j) {
        seq[start + s][j] = out_by_joint[col_offset + j][s];
      }
    }
    col_offset += w;
  }
  return actions;
}

}  // namespace robo_orchard_deploy_ros2
