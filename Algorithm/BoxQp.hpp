#pragma once

#include <array>
#include <cmath>
#include <limits>
#include <daqp.h>

// min 0.5 (u - free_plan)' H (u - free_plan), lower <= u <= upper.
// One caller per workspace. See third_party/README.md for offline preparation.
template <int N>
class BoxQp final {
  // DAQP indexes packed triangles using signed int products.
  static_assert(N > 0 && (N + 2LL) * (N + 2LL) <= std::numeric_limits<int>::max());
  static_assert(sizeof(c_float) == sizeof(float), "Link daqp_core for single precision");

public:
  using Plan = std::array<float, N>;
  using InverseFactor = std::array<float, N * (N + 1) / 2>;
  enum class Status {
    Ok, NotInitialized, InvalidFactor, InvalidInput, InvalidBounds,
    InvalidIterationLimit, IterationLimit, Infeasible, Cycling, NumericalFailure
  };

  BoxQp() noexcept = default;
  BoxQp(const BoxQp &) = delete;
  BoxQp &operator=(const BoxQp &) = delete;

  // Copy R^-1, packed by upper triangular rows, H = R'R. Positive diagonal.
  // A failed reconfiguration invalidates the previous factor.
  [[nodiscard]] Status Init(const InverseFactor &inverse) noexcept {
    Reset();
    int offset = 0;
    for (int i = 0; i < N; ++i) {
      if (!(inverse[offset] > 0.f))
        return Status::InvalidFactor;
      const int start = offset;
      float norm_squared = 0.f;
      for (int j = i; j < N; ++j, ++offset)
        norm_squared += inverse[offset] * inverse[offset];
      if (!std::isfinite(norm_squared) || norm_squared <= 0.f)
        return Status::InvalidFactor;
      scale_[i] = 1.f / std::sqrt(norm_squared);
      for (int j = start; j < offset; ++j)
        factor_[j] = inverse[j] * scale_[i];
      if (!(factor_[start] > 0.f))
        return Status::InvalidFactor;
    }

    settings_.primal_tol = DAQP_DEFAULT_PRIM_TOL;
    settings_.dual_tol = DAQP_DEFAULT_DUAL_TOL;
    settings_.zero_tol = DAQP_DEFAULT_ZERO_TOL;
    settings_.pivot_tol = DAQP_DEFAULT_PIVOT_TOL;
    settings_.progress_tol = DAQP_DEFAULT_PROG_TOL;
    settings_.cycle_tol = DAQP_DEFAULT_CYCLE_TOL;
    settings_.sing_tol = DAQP_DEFAULT_SING_TOL;
    settings_.refactor_tol = DAQP_DEFAULT_REFACTOR_TOL;
    settings_.fval_bound = DAQP_INF;

    work_.n = work_.m = work_.ms = N;
    work_.settings = &settings_;
    work_.Rinv = factor_.data();
    work_.scaling = scale_.data();
    work_.dlower = lower_.data();
    work_.dupper = upper_.data();
    work_.sense = sense_;
    work_.u = correction_.data();
    work_.lam = lambda_;
    work_.lam_star = lambda_star_;
    work_.WS = active_;
    work_.L = l_;
    work_.D = d_;
    work_.xldl = xldl_;
    work_.zldl = zldl_;
    return Status::Ok;
  }

  // Drop the configuration. Solve starts cold on every call, including retries.
  void Reset() noexcept { work_ = {}; }

  // Finite normalized inputs in the same units, lower[i] <= upper[i].
  // max_iterations counts actual DAQP loop passes. Failure leaves plan unchanged.
  [[nodiscard]] Status Solve(const Plan &free_plan, const Plan &lower, const Plan &upper,
                             int max_iterations, Plan &plan) noexcept {
    if (!work_.settings)
      return Status::NotInitialized;
    if (max_iterations < 1 || max_iterations == std::numeric_limits<int>::max())
      return Status::InvalidIterationLimit;

    // u = free_plan + R^-1 z. DAQP minimizes ||z|| with shifted, scaled bounds.
    bool inside = true;
    for (int i = 0; i < N; ++i) {
      if (!std::isfinite(free_plan[i]) || !std::isfinite(lower[i]) || !std::isfinite(upper[i]))
        return Status::InvalidInput;
      if (lower[i] > upper[i])
        return Status::InvalidBounds;
      inside = inside && lower[i] <= free_plan[i] && free_plan[i] <= upper[i];
    }
    if (inside) {
      plan = free_plan;
      return Status::Ok;
    }

    for (int i = 0; i < N; ++i) {
      lower_[i] = (lower[i] - free_plan[i]) * scale_[i];
      upper_[i] = (upper[i] - free_plan[i]) * scale_[i];
      if (!std::isfinite(lower_[i]) || !std::isfinite(upper_[i]))
        return Status::NumericalFailure;
      sense_[i] = 0;
    }
    reset_daqp_workspace(&work_);
    work_.state = DAQP_STATE_RINV_NORMALIZED;
    // The pinned core starts at iter = 1 and tests iter < iter_limit.
    settings_.iter_limit = max_iterations + 1;
    switch (daqp_ldp(&work_)) {
    case DAQP_EXIT_OPTIMAL: break;
    case DAQP_EXIT_ITERLIMIT: return Status::IterationLimit;
    case DAQP_EXIT_INFEASIBLE: return Status::Infeasible;
    case DAQP_EXIT_CYCLE: return Status::Cycling;
    default: return Status::NumericalFailure;
    }

    if (!std::isfinite(work_.fval))
      return Status::NumericalFailure;
    daqp_apply_Rinv(&work_, correction_.data());
    for (int i = 0; i < N; ++i) {
      const float value = free_plan[i] + correction_[i];
      if (!std::isfinite(value) || lower[i] - value > settings_.primal_tol ||
          value - upper[i] > settings_.primal_tol)
        return Status::NumericalFailure;
      // Remove only roundoff within the solver's primal tolerance.
      correction_[i] = value < lower[i] ? lower[i] : (value > upper[i] ? upper[i] : value);
    }
    plan = correction_;
    return Status::Ok;
  }

private:
  DAQPWorkspace work_{};
  DAQPSettings settings_{};
  InverseFactor factor_{};
  Plan scale_{}, lower_{}, upper_{}, correction_{};
  int sense_[N]{};
  // Same capacities as allocate_daqp_workspace with zero soft constraints.
  int active_[N + 1]{};
  float lambda_[N + 1]{}, lambda_star_[N + 1]{};
  float l_[(N + 1) * (N + 2) / 2]{}, d_[N + 1]{}, xldl_[N + 1]{}, zldl_[N + 1]{};
};
