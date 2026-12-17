// Native C++17 Pinocchio + coal accelerator for Layer-2 FollowCollisionGuard.
// Mirrors Python SelfCollisionPusher / FollowCollisionGuard continuous certification
// (exact 3-segment PositionProfile, 2-corner RT envelope, boxcar S-curve smoothing
// remainder amax * Ts^2 / 24, active-pair subset pruning, and Lipschitz L-path corners)
// with zero Python-loop overhead and zero extra third-party ABI dependencies.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <pinocchio/algorithm/geometry.hpp>
#include <pinocchio/collision/distance.hpp>
#include <pinocchio/parsers/urdf.hpp>

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr int kFollowCollisionAbiVersion = 2;

struct ProfileSeg {
  double r0{0.0}, r1{0.0}, r2{0.0};
  double a0{0.0}, a2{0.0};
  double dur{0.0};
};

inline ProfileSeg plan_profile(double pos, double vel, double target, double vmax) noexcept {
  const double amax = 2.0 * vmax;
  const double stopping = pos + vel * std::abs(vel) / (2.0 * amax);
  const double direction = target >= stopping ? 1.0 : -1.0;
  const double distance = direction * (target - pos);
  const double speed = direction * vel;
  const double peak = std::min(vmax, std::sqrt(std::max(0.0, amax * distance + 0.5 * speed * speed)));
  const double t0 = std::max(0.0, (peak - speed) / amax);
  const double t1 = std::max(0.0, (distance - (2.0 * peak * peak - speed * speed) / (2.0 * amax)) / vmax);
  const double t2 = peak / amax;
  return ProfileSeg{t0, t1, t2, direction * amax, -direction * amax, t0 + t1 + t2};
}

inline void eval_profile_pv(
  double pos, double vel, double target, const ProfileSeg & seg, double t,
  double & out_p, double & out_v) noexcept
{
  double p = pos;
  double v = vel;
  double s = std::max(0.0, t);
  const double rem[3] = {seg.r0, seg.r1, seg.r2};
  const double acc[3] = {seg.a0, 0.0, seg.a2};
  for (int i = 0; i < 3; ++i) {
    const double dt = std::min(s, rem[i]);
    p += v * dt + 0.5 * acc[i] * dt * dt;
    v += acc[i] * dt;
    s -= dt;
    if (rem[i] - dt > 0.0) {
      out_p = p;
      out_v = v;
      return;
    }
  }
  out_p = target;
  out_v = 0.0;
}

inline double eval_profile_p(
  double pos, double vel, double target, const ProfileSeg & seg, double t) noexcept
{
  double p = 0.0;
  double v = 0.0;
  eval_profile_pv(pos, vel, target, seg, t, p, v);
  return p;
}

struct PVBounds {
  double p_lo, p_hi, v_lo, v_hi;
};

// Exact position & velocity extrema of a 3-segment piecewise-quadratic PositionProfile on [t_start, t_stop].
// Evaluates segment left-limits directly before any terminal target snap so discontinuities cannot hide extrema.
inline PVBounds seg_pv_range(
  double p0, double v0, double tgt, const ProfileSeg & seg, double t_start, double t_stop) noexcept
{
  PVBounds b{kInf, -kInf, kInf, -kInf};
  auto include = [&](double pe, double ve) noexcept {
    if (pe < b.p_lo) b.p_lo = pe;
    if (pe > b.p_hi) b.p_hi = pe;
    if (ve < b.v_lo) b.v_lo = ve;
    if (ve > b.v_hi) b.v_hi = ve;
  };
  double pe0 = 0.0, ve0 = 0.0;
  eval_profile_pv(p0, v0, tgt, seg, t_start, pe0, ve0);
  include(pe0, ve0);
  if (t_stop > t_start + 1e-12) {
    eval_profile_pv(p0, v0, tgt, seg, t_stop, pe0, ve0);
    include(pe0, ve0);
  }
  double t_cur = 0.0;
  double p_cur = p0;
  double v_cur = v0;
  const double rem[3] = {seg.r0, seg.r1, seg.r2};
  const double acc[3] = {seg.a0, 0.0, seg.a2};
  for (int i = 0; i < 3; ++i) {
    const double r = rem[i];
    const double a = acc[i];
    const double t_end = t_cur + r;
    if (r > 0.0) {
      if (std::abs(a) > 1e-12) {
        const double tz = t_cur - v_cur / a;
        if (std::max(t_start, t_cur) < tz && tz < std::min(t_stop, t_end)) {
          const double dtz = tz - t_cur;
          include(p_cur + v_cur * dtz + 0.5 * a * dtz * dtz, 0.0);
        }
      }
      p_cur += v_cur * r + 0.5 * a * r * r;
      v_cur += a * r;
      if (t_start <= t_end && t_end <= t_stop) {
        // Left-limit at segment end before any terminal snap to target.
        include(p_cur, v_cur);
      }
    }
    t_cur = t_end;
  }
  return b;
}

inline PVBounds reachable_pv_on_interval(
  double p0, double v0, double t_min, double t_max, double vmax,
  double ta, double tb,
  const ProfileSeg & seg_lo, const ProfileSeg & seg_hi, int seq_order) noexcept
{
  const double amax = 2.0 * vmax;
  const PVBounds b1 = seg_pv_range(p0, v0, t_min, seg_lo, ta, tb);
  if (std::abs(t_max - t_min) <= 1e-12) {
    return b1;
  }
  const PVBounds b2 = seg_pv_range(p0, v0, t_max, seg_hi, ta, tb);
  const double p_lo = std::min(b1.p_lo, b2.p_lo);
  const double p_hi = std::max(b1.p_hi, b2.p_hi);

  // Identical acceleration schedule check across [0, tb]
  double t_left = tb;
  bool same_sched = true;
  const double r_lo[3] = {seg_lo.r0, seg_lo.r1, seg_lo.r2};
  const double r_hi[3] = {seg_hi.r0, seg_hi.r1, seg_hi.r2};
  const double a_lo[3] = {seg_lo.a0, 0.0, seg_lo.a2};
  const double a_hi[3] = {seg_hi.a0, 0.0, seg_hi.a2};
  for (int i = 0; i < 3; ++i) {
    if (t_left <= 1e-12) break;
    const double d_lo = std::min(t_left, r_lo[i]);
    const double d_hi = std::min(t_left, r_hi[i]);
    if (std::abs(d_lo - d_hi) > 1e-12 || (d_lo > 0.0 && std::abs(a_lo[i] - a_hi[i]) > 1e-12)) {
      same_sched = false;
      break;
    }
    t_left -= d_lo;
  }
  if (same_sched) {
    return PVBounds{p_lo, p_hi, std::min(b1.v_lo, b2.v_lo), std::max(b1.v_hi, b2.v_hi)};
  }

  double p_lo_0 = p_lo;
  double p_hi_0 = p_hi;
  if (ta > 1e-12) {
    const PVBounds b1_0 = seg_pv_range(p0, v0, t_min, seg_lo, 0.0, tb);
    const PVBounds b2_0 = seg_pv_range(p0, v0, t_max, seg_hi, 0.0, tb);
    p_lo_0 = std::min(b1_0.p_lo, b2_0.p_lo);
    p_hi_0 = std::max(b1_0.p_hi, b2_0.p_hi);
  }

  const double v_kin_lo = std::max(-vmax, v0 - amax * tb);
  const double v_kin_hi = std::min(vmax, v0 + amax * tb);
  const double v0_pos = std::max(0.0, v0);
  const double v0_neg = std::min(0.0, v0);

  if (seq_order > 0) {
    const double v_lo = std::max(v_kin_lo, std::min(b1.v_lo, b2.v_lo));
    const double v_peak_hi = std::max(
      std::sqrt(std::max(0.0, amax * std::max(0.0, t_max - p_lo_0))),
      std::sqrt(std::max(0.0, amax * std::max(0.0, t_max - p0) + 0.5 * v0_pos * v0_pos)));
    const double v_hi = std::min(v_kin_hi, std::max({b1.v_hi, b2.v_hi, v_peak_hi, v0}));
    return PVBounds{p_lo, p_hi, v_lo, v_hi};
  }
  if (seq_order < 0) {
    const double v_hi = std::min(v_kin_hi, std::max(b1.v_hi, b2.v_hi));
    const double v_peak_lo = -std::max(
      std::sqrt(std::max(0.0, amax * std::max(0.0, p_hi_0 - t_min))),
      std::sqrt(std::max(0.0, amax * std::max(0.0, p0 - t_min) + 0.5 * v0_neg * v0_neg)));
    const double v_lo = std::max(v_kin_lo, std::min({b1.v_lo, b2.v_lo, v_peak_lo, v0}));
    return PVBounds{p_lo, p_hi, v_lo, v_hi};
  }
  const double v_peak_hi = std::max(
    std::sqrt(std::max(0.0, amax * std::max(0.0, t_max - p_lo_0))),
    std::sqrt(std::max(0.0, amax * std::max(0.0, t_max - p0) + 0.5 * v0_pos * v0_pos)));
  const double v_peak_lo = -std::max(
    std::sqrt(std::max(0.0, amax * std::max(0.0, p_hi_0 - t_min))),
    std::sqrt(std::max(0.0, amax * std::max(0.0, p0 - t_min) + 0.5 * v0_neg * v0_neg)));
  const double v_hi = std::min(v_kin_hi, std::max({b1.v_hi, b2.v_hi, v_peak_hi, v0}));
  const double v_lo = std::max(v_kin_lo, std::min({b1.v_lo, b2.v_lo, v_peak_lo, v0}));
  return PVBounds{p_lo, p_hi, v_lo, v_hi};
}

struct NativeEngine {
  std::mutex mtx;
  pinocchio::Model model;
  pinocchio::Data data;
  pinocchio::GeometryModel geom_model;
  pinocchio::GeometryData geom_data;
  int nq{0};
  int n_full_pairs{0};
  // Row-major [n_full_pairs * nq] Lipschitz lever-arm matrix synced from Python single source of truth.
  // Non-finite entry (< 0 or !isfinite) marks that (pair, q_idx) as non-Lipschitz.
  std::vector<double> full_lever;
  std::vector<uint8_t> joint_lipschitz_ok;
  Eigen::VectorXd q_scratch;

  NativeEngine(
    const std::string & kin_urdf,
    const std::string & col_urdf,
    const int32_t * pair_first,
    const int32_t * pair_second,
    int n_pairs,
    const double * lever_mat,
    int lever_nq)
  : model(),
    data(),
    geom_model(),
    geom_data(geom_model)
  {
    if (n_pairs < 0 || lever_nq <= 0) {
      throw std::invalid_argument("invalid pair count or nq");
    }
    if (n_pairs > 0 && (!pair_first || !pair_second || !lever_mat)) {
      throw std::invalid_argument("null pair or lever pointer");
    }
    pinocchio::urdf::buildModel(kin_urdf, model);
    pinocchio::Model col_model;
    pinocchio::urdf::buildModel(col_urdf, col_model);
    pinocchio::GeometryModel src_geom;
    pinocchio::urdf::buildGeom(col_model, col_urdf, pinocchio::COLLISION, src_geom);

    for (const auto & src_obj : src_geom.geometryObjects) {
      const auto & src_frame = col_model.frames[src_obj.parentFrame];
      const std::string & link_name = src_frame.name;
      if (!model.existFrame(link_name, pinocchio::BODY)) {
        throw std::invalid_argument("missing collision link in kinematic URDF: " + link_name);
      }
      const pinocchio::FrameIndex target_fid = model.getFrameId(link_name, pinocchio::BODY);
      const auto & target_frame = model.frames[target_fid];
      const pinocchio::SE3 m_link_geom = src_frame.placement.inverse() * src_obj.placement;
      pinocchio::GeometryObject transferred(src_obj);
      transferred.parentFrame = target_fid;
      transferred.parentJoint = target_frame.parentJoint;
      transferred.placement = target_frame.placement * m_link_geom;
      geom_model.addGeometryObject(transferred);
    }

    const int n_geoms = static_cast<int>(geom_model.ngeoms);
    for (int i = 0; i < n_pairs; ++i) {
      if (pair_first[i] < 0 || pair_first[i] >= n_geoms ||
          pair_second[i] < 0 || pair_second[i] >= n_geoms) {
        throw std::invalid_argument("collision pair geometry index out of range");
      }
      geom_model.addCollisionPair(pinocchio::CollisionPair(
        static_cast<pinocchio::GeomIndex>(pair_first[i]),
        static_cast<pinocchio::GeomIndex>(pair_second[i])));
    }

    data = pinocchio::Data(model);
    geom_data = pinocchio::GeometryData(geom_model);
    nq = model.nq;
    n_full_pairs = n_pairs;
    if (lever_nq != nq) {
      throw std::invalid_argument("lever matrix nq mismatch");
    }
    full_lever.assign(lever_mat, lever_mat + static_cast<std::size_t>(n_pairs) * static_cast<std::size_t>(nq));
    joint_lipschitz_ok.assign(static_cast<std::size_t>(nq), 1U);
    for (int p = 0; p < n_pairs; ++p) {
      const std::size_t row = static_cast<std::size_t>(p) * static_cast<std::size_t>(nq);
      for (int q_i = 0; q_i < nq; ++q_i) {
        const double r = full_lever[row + static_cast<std::size_t>(q_i)];
        if (!std::isfinite(r) || r < 0.0) {
          joint_lipschitz_ok[static_cast<std::size_t>(q_i)] = 0U;
        }
      }
    }
    q_scratch = Eigen::VectorXd::Zero(nq);
  }

  bool validate_view_pids(const int32_t * pids, int n_pids) const noexcept {
    if (n_pids < 0) return false;
    if (n_pids > 0 && pids == nullptr) return false;
    for (int i = 0; i < n_pids; ++i) {
      if (pids[i] < 0 || pids[i] >= n_full_pairs) return false;
    }
    return true;
  }

  bool validate_finite_vec(const double * arr, int len) const noexcept {
    if (!arr || len < 0) return false;
    for (int i = 0; i < len; ++i) {
      if (!std::isfinite(arr[i])) return false;
    }
    return true;
  }

  // Evaluate distances for the given full-model pair indices. Returns false if any distance is non-finite.
  bool eval_pairs(const Eigen::VectorXd & q, const int32_t * pids, int n_pids, double * out_d) {
    if (n_pids <= 0) return true;
    pinocchio::updateGeometryPlacements(model, data, geom_model, geom_data, q);
    for (int i = 0; i < n_pids; ++i) {
      const int pid = pids[i];
      pinocchio::computeDistance(geom_model, geom_data, static_cast<pinocchio::PairIndex>(pid));
      const double d = geom_data.distanceResults[static_cast<std::size_t>(pid)].min_distance;
      if (!std::isfinite(d)) {
        return false;
      }
      out_d[i] = d;
    }
    return true;
  }

  struct PlanEntry {
    int q_idx;
    double p0_lo, v0_lo, p1;
    ProfileSeg seg_lo;
    double p0_hi, v0_hi;
    ProfileSeg seg_hi;
    double dur;
    double v_peak;
    bool is_env;
    double smooth_j;
    double max_disp0;
  };

  int certified_profile_pair_impl(
    const double * qa,
    const double * va,
    const double * qa_hi,
    const double * va_hi,
    const double * qb,
    const double * vmax_arr,
    bool has_hi,
    const int32_t * view_pids,
    int n_view_pairs,
    const uint8_t * active_joint_mask,  // length nq or nullptr
    int mask_len,
    const double * extra_margin,        // length n_view_pairs or nullptr
    double jerk_smoothing_s,
    double threshold_m,
    double min_half_dt_s,
    int max_evals,
    double & out_lb,
    double & out_min_sampled)
  {
    if (!validate_view_pids(view_pids, n_view_pairs) ||
        (active_joint_mask != nullptr && mask_len != nq) ||
        !validate_finite_vec(qa, nq) || !validate_finite_vec(qb, nq) ||
        (va && !validate_finite_vec(va, nq)) ||
        (has_hi && qa_hi && !validate_finite_vec(qa_hi, nq)) ||
        (has_hi && va_hi && !validate_finite_vec(va_hi, nq)) ||
        !std::isfinite(threshold_m) || !std::isfinite(min_half_dt_s) || min_half_dt_s <= 0.0 ||
        max_evals <= 0) {
      return -2;
    }
    if (extra_margin != nullptr) {
      for (int i = 0; i < n_view_pairs; ++i) {
        if (!std::isfinite(extra_margin[i]) || extra_margin[i] < 0.0) {
          return -1;
        }
      }
    }
    if (n_view_pairs == 0) {
      out_lb = kInf;
      out_min_sampled = kInf;
      return 0;
    }

    const double ts_sm = (std::isfinite(jerk_smoothing_s) && jerk_smoothing_s > 0.0) ? jerk_smoothing_s : 0.0;
    std::vector<PlanEntry> plans;
    plans.reserve(static_cast<std::size_t>(nq));
    double total_dur = 0.0;
    bool any_env = false;
    bool lipschitz_ok = true;

    for (int qi = 0; qi < nq; ++qi) {
      double p0 = qa[qi];
      double p0_hi = (has_hi && qa_hi) ? qa_hi[qi] : p0;
      const double p1 = qb[qi];
      double v0 = va ? va[qi] : 0.0;
      double v0_hi = (has_hi && va_hi) ? va_hi[qi] : v0;
      if (p0 > p0_hi) std::swap(p0, p0_hi);
      if (v0 > v0_hi) std::swap(v0, v0_hi);
      const bool is_env = (p0_hi - p0) > 1e-9 || (v0_hi - v0) > 1e-9;
      const double vm = (vmax_arr && std::isfinite(vmax_arr[qi]) && vmax_arr[qi] > 0.0) ? vmax_arr[qi] : 1.0;
      // PositionProfile assumes |v0| <= vmax; overspeed causes a terminal snap discontinuity
      // and violates the C^1 boxcar smoothing bound amax * Ts^2 / 24 -> fail closed.
      if (std::abs(v0) > vm + 1e-9 || (is_env && std::abs(v0_hi) > vm + 1e-9)) {
        for (int k = 0; k < nq; ++k) {
          q_scratch[k] = (has_hi && qa_hi) ? 0.5 * (qa[k] + qa_hi[k]) : qa[k];
        }
        std::vector<double> pd_ov(static_cast<std::size_t>(n_view_pairs));
        if (!eval_pairs(q_scratch, view_pids, n_view_pairs, pd_ov.data())) return -1;
        double d_min_ov = kInf;
        for (int i = 0; i < n_view_pairs; ++i) {
          if (pd_ov[i] < d_min_ov) d_min_ov = pd_ov[i];
        }
        out_lb = -kInf;
        out_min_sampled = d_min_ov;
        return 0;
      }
      if (!is_env && std::abs(p1 - p0) <= 1e-6 && std::abs(v0) <= 1e-6) {
        continue;
      }
      const ProfileSeg seg_lo = plan_profile(p0, v0, p1, vm);
      const double vp_lo = std::max(std::abs(v0), std::abs(seg_lo.a2) * seg_lo.r2);
      ProfileSeg seg_hi = seg_lo;
      double vp_hi = vp_lo;
      if (is_env) {
        any_env = true;
        seg_hi = plan_profile(p0_hi, v0_hi, p1, vm);
        vp_hi = std::max(std::abs(v0_hi), std::abs(seg_hi.a2) * seg_hi.r2);
      }
      const double dur_j = std::max(seg_lo.dur, seg_hi.dur);
      const double smooth_j = ts_sm > 0.0 ? (2.0 * vm) * (ts_sm * ts_sm) / 24.0 : 0.0;

      // Exact global excursion from q_mid(0) across [0, dur_j] using piecewise-quadratic extrema
      // (strictly valid even when |v0| > vmax overspeed causes drift past nominal stopping point).
      const double q_mid0 = is_env ? 0.5 * (p0 + p0_hi) : p0;
      const PVBounds b_lo = seg_pv_range(p0, v0, p1, seg_lo, 0.0, seg_lo.dur);
      double q_all_lo = std::min(b_lo.p_lo, p1);
      double q_all_hi = std::max(b_lo.p_hi, p1);
      if (is_env) {
        const PVBounds b_hi = seg_pv_range(p0_hi, v0_hi, p1, seg_hi, 0.0, seg_hi.dur);
        q_all_lo = std::min(q_all_lo, b_hi.p_lo);
        q_all_hi = std::max(q_all_hi, b_hi.p_hi);
      }
      const double max_disp0 = std::max(std::abs(q_all_lo - q_mid0), std::abs(q_all_hi - q_mid0));

      if (!joint_lipschitz_ok[static_cast<std::size_t>(qi)]) {
        lipschitz_ok = false;
      }
      plans.push_back(PlanEntry{
        qi, p0, v0, p1, seg_lo, p0_hi, v0_hi, seg_hi, dur_j, std::max(vp_lo, vp_hi),
        is_env, smooth_j, max_disp0
      });
      if (dur_j > total_dur) total_dur = dur_j;
    }

    // Zero-duration fast path (matches Python active_pair_joints mask identically)
    if (plans.empty() || total_dur <= 1e-9) {
      for (int qi = 0; qi < nq; ++qi) q_scratch[qi] = qb[qi];
      std::vector<double> pd(static_cast<std::size_t>(n_view_pairs));
      if (!eval_pairs(q_scratch, view_pids, n_view_pairs, pd.data())) return -1;
      double d_raw_min = kInf;
      for (int i = 0; i < n_view_pairs; ++i) {
        if (pd[i] < d_raw_min) d_raw_min = pd[i];
      }
      if (ts_sm > 0.0) {
        bool sm_lip_ok = true;
        if (!plans.empty()) {
          sm_lip_ok = lipschitz_ok;
        } else {
          for (int qi = 0; qi < nq; ++qi) {
            if (active_joint_mask && !active_joint_mask[qi]) continue;
            if (!joint_lipschitz_ok[static_cast<std::size_t>(qi)]) {
              for (int i = 0; i < n_view_pairs; ++i) {
                const double r = full_lever[static_cast<std::size_t>(view_pids[i]) * static_cast<std::size_t>(nq) + static_cast<std::size_t>(qi)];
                if (!std::isfinite(r) || r < 0.0) {
                  sm_lip_ok = false;
                  break;
                }
              }
            }
            if (!sm_lip_ok) break;
          }
        }
        if (!sm_lip_ok) {
          out_lb = -kInf;
          out_min_sampled = d_raw_min;
          return 0;
        }
      }
      double d_eff_min = kInf;
      for (int i = 0; i < n_view_pairs; ++i) {
        double m = extra_margin ? extra_margin[i] : 0.0;
        if (ts_sm > 0.0) {
          const std::size_t row = static_cast<std::size_t>(view_pids[i]) * static_cast<std::size_t>(nq);
          if (!plans.empty()) {
            for (const auto & pl : plans) {
              m += full_lever[row + static_cast<std::size_t>(pl.q_idx)] * pl.smooth_j;
            }
          } else {
            for (int qi = 0; qi < nq; ++qi) {
              if (active_joint_mask && !active_joint_mask[qi]) continue;
              const double r = full_lever[row + static_cast<std::size_t>(qi)];
              if (r > 0.0) {
                const double vm = (vmax_arr && std::isfinite(vmax_arr[qi]) && vmax_arr[qi] > 0.0) ? vmax_arr[qi] : 1.0;
                m += r * (2.0 * vm) * (ts_sm * ts_sm) / 24.0;
              }
            }
          }
        }
        const double de = pd[i] - m;
        if (de < d_eff_min) d_eff_min = de;
      }
      out_lb = d_eff_min;
      out_min_sampled = d_raw_min;
      return 0;
    }

    // Check base margin (extra_margin + smooth_j)
    std::vector<double> base_margin(static_cast<std::size_t>(n_view_pairs), 0.0);
    const bool has_base_margin = (extra_margin != nullptr) || (ts_sm > 0.0);
    if (ts_sm > 0.0 && !lipschitz_ok) {
      for (int qi = 0; qi < nq; ++qi) q_scratch[qi] = qa[qi];
      std::vector<double> pd(static_cast<std::size_t>(n_view_pairs));
      if (!eval_pairs(q_scratch, view_pids, n_view_pairs, pd.data())) return -1;
      double mn = kInf;
      for (double v : pd) if (v < mn) mn = v;
      out_lb = -kInf;
      out_min_sampled = mn;
      return 0;
    }
    if (has_base_margin) {
      for (int i = 0; i < n_view_pairs; ++i) {
        double m = extra_margin ? extra_margin[i] : 0.0;
        if (ts_sm > 0.0) {
          const std::size_t row = static_cast<std::size_t>(view_pids[i]) * static_cast<std::size_t>(nq);
          for (const auto & pl : plans) {
            m += full_lever[row + static_cast<std::size_t>(pl.q_idx)] * pl.smooth_j;
          }
        }
        base_margin[static_cast<std::size_t>(i)] = m;
      }
    }

    for (int qi = 0; qi < nq; ++qi) {
      q_scratch[qi] = (has_hi && qa_hi) ? 0.5 * (qa[qi] + qa_hi[qi]) : qa[qi];
    }

    if (any_env && !lipschitz_ok) {
      std::vector<double> pd(static_cast<std::size_t>(n_view_pairs));
      if (!eval_pairs(q_scratch, view_pids, n_view_pairs, pd.data())) return -1;
      double mn = kInf;
      for (double v : pd) if (v < mn) mn = v;
      out_lb = -kInf;
      out_min_sampled = mn;
      return 0;
    }

    std::vector<double> env_half(plans.size(), 0.0);
    std::vector<int32_t> tmp_pids(static_cast<std::size_t>(n_view_pairs));
    std::vector<double> tmp_d(static_cast<std::size_t>(n_view_pairs));
    std::vector<double> tmp_eff(static_cast<std::size_t>(n_view_pairs));

    auto eval_subset = [&](double t, const int * act_pos, int n_act,
                           double & out_raw_min, double & out_eff_min) -> bool {
      for (std::size_t k = 0; k < plans.size(); ++k) {
        const auto & pl = plans[k];
        const double q_lo = eval_profile_p(pl.p0_lo, pl.v0_lo, pl.p1, pl.seg_lo, t);
        if (pl.is_env) {
          const double q_hi = eval_profile_p(pl.p0_hi, pl.v0_hi, pl.p1, pl.seg_hi, t);
          q_scratch[pl.q_idx] = 0.5 * (q_lo + q_hi);
          env_half[k] = 0.5 * std::abs(q_hi - q_lo);
        } else {
          q_scratch[pl.q_idx] = q_lo;
          env_half[k] = 0.0;
        }
      }
      if (act_pos == nullptr) {
        if (!eval_pairs(q_scratch, view_pids, n_view_pairs, tmp_d.data())) return false;
        out_raw_min = kInf;
        out_eff_min = kInf;
        for (int i = 0; i < n_view_pairs; ++i) {
          const double d = tmp_d[i];
          if (d < out_raw_min) out_raw_min = d;
          double m = has_base_margin ? base_margin[i] : 0.0;
          if (any_env) {
            const std::size_t row = static_cast<std::size_t>(view_pids[i]) * static_cast<std::size_t>(nq);
            for (std::size_t k = 0; k < plans.size(); ++k) {
              if (env_half[k] > 0.0) {
                m += full_lever[row + static_cast<std::size_t>(plans[k].q_idx)] * env_half[k];
              }
            }
          }
          const double de = d - m;
          tmp_eff[i] = de;
          if (de < out_eff_min) out_eff_min = de;
        }
      } else {
        for (int j = 0; j < n_act; ++j) {
          tmp_pids[j] = view_pids[act_pos[j]];
        }
        if (!eval_pairs(q_scratch, tmp_pids.data(), n_act, tmp_d.data())) return false;
        out_raw_min = kInf;
        out_eff_min = kInf;
        for (int j = 0; j < n_act; ++j) {
          const int pos_i = act_pos[j];
          const double d = tmp_d[j];
          if (d < out_raw_min) out_raw_min = d;
          double m = has_base_margin ? base_margin[pos_i] : 0.0;
          if (any_env) {
            const std::size_t row = static_cast<std::size_t>(view_pids[pos_i]) * static_cast<std::size_t>(nq);
            for (std::size_t k = 0; k < plans.size(); ++k) {
              if (env_half[k] > 0.0) {
                m += full_lever[row + static_cast<std::size_t>(plans[k].q_idx)] * env_half[k];
              }
            }
          }
          const double de = d - m;
          tmp_eff[j] = de;
          if (de < out_eff_min) out_eff_min = de;
        }
      }
      return true;
    };

    // t = 0 evaluation (all view pairs)
    double raw0 = kInf, d_start = kInf;
    if (!eval_subset(0.0, nullptr, n_view_pairs, raw0, d_start)) return -1;
    double min_sampled = raw0;
    if (d_start < threshold_m) {
      out_lb = d_start;
      out_min_sampled = min_sampled;
      return 0;
    }

    if (!lipschitz_ok) {
      double raw_end = kInf, d_end = kInf;
      if (!eval_subset(total_dur, nullptr, n_view_pairs, raw_end, d_end)) return -1;
      out_lb = -kInf;
      out_min_sampled = std::min(min_sampled, raw_end);
      return 0;
    }

    // Exact t=0 global excursion pruning (valid for all initial velocities including overspeed)
    std::vector<int> init_act;
    init_act.reserve(static_cast<std::size_t>(n_view_pairs));
    double best_lb = d_start;
    for (int i = 0; i < n_view_pairs; ++i) {
      const std::size_t row = static_cast<std::size_t>(view_pids[i]) * static_cast<std::size_t>(nq);
      double disp_loss = 0.0;
      for (const auto & pl : plans) {
        disp_loss += full_lever[row + static_cast<std::size_t>(pl.q_idx)] * pl.max_disp0;
      }
      const double base_eff0 = tmp_d[i] - (has_base_margin ? base_margin[i] : 0.0);
      const double glb = base_eff0 - disp_loss;
      if (glb < threshold_m) {
        init_act.push_back(i);
      } else if (glb < best_lb) {
        best_lb = glb;
      }
    }
    if (init_act.empty()) {
      out_lb = best_lb;
      out_min_sampled = min_sampled;
      return 0;
    }

    // t = total_dur evaluation (only uncertified pairs)
    double raw_end = kInf, d_end = kInf;
    if (!eval_subset(total_dur, init_act.data(), static_cast<int>(init_act.size()), raw_end, d_end)) {
      return -1;
    }
    if (raw_end < min_sampled) min_sampled = raw_end;
    if (d_end < best_lb) best_lb = d_end;
    if (best_lb < threshold_m) {
      out_lb = best_lb;
      out_min_sampled = min_sampled;
      return 0;
    }

    struct StackItem {
      double ta, tb;
      std::vector<int> act;
    };
    std::vector<StackItem> stack;
    stack.reserve(64);
    stack.push_back(StackItem{0.0, total_dur, std::move(init_act)});
    int evals = 2;

    while (!stack.empty()) {
      StackItem cur = std::move(stack.back());
      stack.pop_back();
      const double tm = 0.5 * (cur.ta + cur.tb);
      const double h = 0.5 * (cur.tb - cur.ta);
      const int n_act = static_cast<int>(cur.act.size());
      double raw_m = kInf, d_eff_m = kInf;
      if (!eval_subset(tm, cur.act.data(), n_act, raw_m, d_eff_m)) return -1;
      ++evals;
      if (raw_m < min_sampled) min_sampled = raw_m;
      if (d_eff_m < threshold_m) {
        out_lb = d_eff_m;
        out_min_sampled = min_sampled;
        return 0;
      }

      std::vector<int> next_act;
      next_act.reserve(cur.act.size());
      double worst_lb = kInf;
      for (int j = 0; j < n_act; ++j) {
        const int pos_i = cur.act[j];
        const std::size_t row = static_cast<std::size_t>(view_pids[pos_i]) * static_cast<std::size_t>(nq);
        double rate = 0.0;
        for (const auto & pl : plans) {
          if (pl.dur > cur.ta) {
            rate += full_lever[row + static_cast<std::size_t>(pl.q_idx)] * pl.v_peak;
          }
        }
        const double plb = tmp_eff[j] - rate * h;
        if (plb < worst_lb) worst_lb = plb;
        if (plb < threshold_m) {
          next_act.push_back(pos_i);
        } else if (plb < best_lb) {
          best_lb = plb;
        }
      }
      if (next_act.empty()) {
        continue;
      }
      if (h <= min_half_dt_s || evals >= max_evals) {
        out_lb = std::min(best_lb, worst_lb);
        out_min_sampled = min_sampled;
        return 0;
      }
      std::vector<int> left_act = next_act;
      stack.push_back(StackItem{tm, cur.tb, std::move(next_act)});
      stack.push_back(StackItem{cur.ta, tm, std::move(left_act)});
    }

    out_lb = best_lb;
    out_min_sampled = min_sampled;
    return 0;
  }

  int verify_rt_envelope_impl(
    double cmd_age_s,
    const double * q_base,
    const double * cmd_pos,
    const double * cmd_vel,
    const uint8_t * has_cmd,
    const double * t_min,
    const double * t_max,
    const int8_t * t_ord,
    const double * q_cand,
    const double * vmax_arr,
    const int32_t * view_pids,
    int n_view_pairs,
    const uint8_t * active_joint_mask,
    int mask_len,
    double jerk_smoothing_s,
    double threshold_m,
    double min_outer_dt_s,
    int max_outer_evals,
    double min_inner_dt_s,
    int max_inner_evals,
    double & out_lb)
  {
    if (!validate_view_pids(view_pids, n_view_pairs) ||
        (active_joint_mask != nullptr && mask_len != nq) ||
        !validate_finite_vec(q_base, nq) || !validate_finite_vec(q_cand, nq) ||
        !cmd_pos || !cmd_vel || !has_cmd || !t_min || !t_max || !t_ord ||
        !std::isfinite(cmd_age_s) || cmd_age_s < 0.0 ||
        !std::isfinite(threshold_m) || !std::isfinite(min_outer_dt_s) || min_outer_dt_s <= 0.0 ||
        !std::isfinite(min_inner_dt_s) || min_inner_dt_s <= 0.0 ||
        max_outer_evals <= 0 || max_inner_evals <= 0) {
      return -2;
    }
    if (n_view_pairs == 0) {
      out_lb = kInf;
      return 0;
    }

    struct OuterPlan {
      int q_idx;
      double p0, v0, t_lo, t_hi, vmax;
      ProfileSeg seg_lo, seg_hi;
      int seq_ord;
    };
    std::vector<OuterPlan> outer_plans;
    outer_plans.reserve(static_cast<std::size_t>(nq));
    double max_dur = 0.0;
    bool all_single_target = true;
    bool outer_lip_ok = true;

    for (int qi = 0; qi < nq; ++qi) {
      if (!has_cmd[qi]) continue;
      const double p0 = cmd_pos[qi];
      const double v0 = cmd_vel[qi];
      if (!std::isfinite(p0) || !std::isfinite(v0)) {
        out_lb = -kInf;
        return 0;
      }
      double tl = t_min[qi];
      double th = t_max[qi];
      if (!std::isfinite(tl) || !std::isfinite(th)) {
        out_lb = -kInf;
        return 0;
      }
      if (tl > th) std::swap(tl, th);
      const double vm = (vmax_arr && std::isfinite(vmax_arr[qi]) && vmax_arr[qi] > 0.0) ? vmax_arr[qi] : 1.0;
      if (std::abs(v0) > vm + 1e-9) {
        out_lb = -kInf;
        return 0;
      }
      const ProfileSeg seg_lo = plan_profile(p0, v0, tl, vm);
      ProfileSeg seg_hi = seg_lo;
      if (std::abs(th - tl) > 1e-12) {
        all_single_target = false;
        seg_hi = plan_profile(p0, v0, th, vm);
      }
      const double d_j = std::max(seg_lo.dur, seg_hi.dur);
      if (d_j > max_dur) max_dur = d_j;
      if (!joint_lipschitz_ok[static_cast<std::size_t>(qi)]) outer_lip_ok = false;
      outer_plans.push_back(OuterPlan{qi, p0, v0, tl, th, vm, seg_lo, seg_hi, static_cast<int>(t_ord[qi])});
    }

    const double t_end = all_single_target ? std::min(cmd_age_s, max_dur) : cmd_age_s;
    double best_lb = kInf;
    int evals = 0;

    std::vector<double> p_lo_vec(static_cast<std::size_t>(nq));
    std::vector<double> p_hi_vec(static_cast<std::size_t>(nq));
    std::vector<double> v_lo_vec(static_cast<std::size_t>(nq), 0.0);
    std::vector<double> v_hi_vec(static_cast<std::size_t>(nq), 0.0);
    std::vector<double> half_vec(outer_plans.size(), 0.0);
    std::vector<double> pd0(static_cast<std::size_t>(n_view_pairs));

    std::vector<std::pair<double, double>> stack;
    stack.reserve(64);
    stack.emplace_back(0.0, t_end);

    while (!stack.empty()) {
      const auto [sa, sb] = stack.back();
      stack.pop_back();
      for (int qi = 0; qi < nq; ++qi) {
        p_lo_vec[qi] = q_base[qi];
        p_hi_vec[qi] = q_base[qi];
        v_lo_vec[qi] = 0.0;
        v_hi_vec[qi] = 0.0;
        q_scratch[qi] = q_base[qi];
      }
      for (std::size_t k = 0; k < outer_plans.size(); ++k) {
        const auto & op = outer_plans[k];
        const PVBounds b = reachable_pv_on_interval(
          op.p0, op.v0, op.t_lo, op.t_hi, op.vmax, sa, sb, op.seg_lo, op.seg_hi, op.seq_ord);
        p_lo_vec[op.q_idx] = b.p_lo;
        p_hi_vec[op.q_idx] = b.p_hi;
        v_lo_vec[op.q_idx] = b.v_lo;
        v_hi_vec[op.q_idx] = b.v_hi;
        q_scratch[op.q_idx] = 0.5 * (b.p_lo + b.p_hi);
        half_vec[k] = 0.5 * (b.p_hi - b.p_lo);
      }

      if (outer_lip_ok && (sb - sa) > min_outer_dt_s) {
        if (!eval_pairs(q_scratch, view_pids, n_view_pairs, pd0.data())) return -1;
        double raw_min = kInf;
        double pre_lb = kInf;
        for (int i = 0; i < n_view_pairs; ++i) {
          if (pd0[i] < raw_min) raw_min = pd0[i];
          const std::size_t row = static_cast<std::size_t>(view_pids[i]) * static_cast<std::size_t>(nq);
          double loss = 0.0;
          for (std::size_t k = 0; k < outer_plans.size(); ++k) {
            if (half_vec[k] > 0.0) {
              loss += full_lever[row + static_cast<std::size_t>(outer_plans[k].q_idx)] * half_vec[k];
            }
          }
          const double lb_i = pd0[i] - loss;
          if (lb_i < pre_lb) pre_lb = lb_i;
        }
        if (raw_min < threshold_m) {
          out_lb = raw_min;
          return 0;
        }
        if (pre_lb < threshold_m) {
          ++evals;
          if (evals >= max_outer_evals) {
            out_lb = std::min(best_lb, pre_lb);
            return 0;
          }
          const double sm = 0.5 * (sa + sb);
          stack.emplace_back(sm, sb);
          stack.emplace_back(sa, sm);
          continue;
        }
      }

      double inner_lb = kInf;
      double inner_sampled = kInf;
      const int rc = certified_profile_pair_impl(
        p_lo_vec.data(), v_lo_vec.data(),
        p_hi_vec.data(), v_hi_vec.data(),
        q_cand, vmax_arr, true,
        view_pids, n_view_pairs, active_joint_mask, mask_len, nullptr,
        jerk_smoothing_s, threshold_m, min_inner_dt_s, max_inner_evals,
        inner_lb, inner_sampled);
      if (rc != 0) return rc;
      ++evals;
      if (inner_sampled < threshold_m) {
        out_lb = inner_sampled;
        return 0;
      }
      if (inner_lb >= threshold_m) {
        if (inner_lb < best_lb) best_lb = inner_lb;
        continue;
      }
      if ((sb - sa) <= min_outer_dt_s || evals >= max_outer_evals) {
        out_lb = std::min(best_lb, inner_lb);
        return 0;
      }
      const double sm = 0.5 * (sa + sb);
      stack.emplace_back(sm, sb);
      stack.emplace_back(sa, sm);
    }

    out_lb = best_lb;
    return 0;
  }

  int min_linear_segment_impl(
    const double * qa,
    const double * qb,
    const int32_t * view_pids,
    int n_view_pairs,
    int samples,
    bool check_axis_corners,
    bool has_threshold,
    double threshold_m,
    double & out_min_d)
  {
    if (!validate_view_pids(view_pids, n_view_pairs) ||
        !validate_finite_vec(qa, nq) || !validate_finite_vec(qb, nq) ||
        (has_threshold && !std::isfinite(threshold_m))) {
      return -2;
    }
    if (n_view_pairs == 0) {
      out_min_d = kInf;
      return 0;
    }

    std::vector<int32_t> eval_pids(view_pids, view_pids + n_view_pairs);
    std::vector<uint8_t> failing_col(static_cast<std::size_t>(nq), 1U);
    double min_d = kInf;

    if (has_threshold) {
      std::vector<int> moved;
      moved.reserve(static_cast<std::size_t>(nq));
      bool lip_ok = true;
      for (int qi = 0; qi < nq; ++qi) {
        if (std::abs(qb[qi] - qa[qi]) > 1e-9) {
          moved.push_back(qi);
          if (!joint_lipschitz_ok[static_cast<std::size_t>(qi)]) lip_ok = false;
        }
      }
      if (moved.empty()) {
        for (int qi = 0; qi < nq; ++qi) q_scratch[qi] = qb[qi];
        std::vector<double> pd(static_cast<std::size_t>(n_view_pairs));
        if (!eval_pairs(q_scratch, view_pids, n_view_pairs, pd.data())) return -1;
        double mn = kInf;
        for (double v : pd) if (v < mn) mn = v;
        out_min_d = mn;
        return 0;
      }
      if (lip_ok) {
        for (int qi = 0; qi < nq; ++qi) q_scratch[qi] = 0.5 * (qa[qi] + qb[qi]);
        std::vector<double> pd_mid(static_cast<std::size_t>(n_view_pairs));
        if (!eval_pairs(q_scratch, view_pids, n_view_pairs, pd_mid.data())) return -1;
        double d_lb = kInf;
        std::vector<int32_t> fail_pids;
        fail_pids.reserve(static_cast<std::size_t>(n_view_pairs));
        std::fill(failing_col.begin(), failing_col.end(), 0U);
        for (int i = 0; i < n_view_pairs; ++i) {
          const std::size_t row = static_cast<std::size_t>(view_pids[i]) * static_cast<std::size_t>(nq);
          double loss = 0.0;
          for (int qi : moved) {
            loss += full_lever[row + static_cast<std::size_t>(qi)] * (0.5 * std::abs(qb[qi] - qa[qi]));
          }
          const double plb = pd_mid[i] - loss;
          if (plb < d_lb) d_lb = plb;
          if (plb < threshold_m) {
            fail_pids.push_back(view_pids[i]);
            for (int qi : moved) {
              if (full_lever[row + static_cast<std::size_t>(qi)] > 0.0) {
                failing_col[static_cast<std::size_t>(qi)] = 1U;
              }
            }
          } else if (plb < min_d) {
            min_d = plb;
          }
        }
        if (d_lb >= threshold_m) {
          out_min_d = d_lb;
          return 0;
        }
        eval_pids = std::move(fail_pids);
      }
    }

    const int n_eval = static_cast<int>(eval_pids.size());
    std::vector<double> tmp_d(static_cast<std::size_t>(n_eval));
    auto eval_min = [&]() -> double {
      if (!eval_pairs(q_scratch, eval_pids.data(), n_eval, tmp_d.data())) {
        return std::numeric_limits<double>::quiet_NaN();
      }
      double mn = kInf;
      for (int i = 0; i < n_eval; ++i) if (tmp_d[i] < mn) mn = tmp_d[i];
      return mn;
    };

    const int steps = std::max(1, samples);
    for (int k = 1; k <= steps; ++k) {
      const double u = static_cast<double>(k) / static_cast<double>(steps);
      for (int qi = 0; qi < nq; ++qi) q_scratch[qi] = qa[qi] + u * (qb[qi] - qa[qi]);
      const double d = eval_min();
      if (!std::isfinite(d)) return -1;
      if (d < min_d) min_d = d;
      if (has_threshold && min_d < threshold_m) {
        out_min_d = min_d;
        return 0;
      }
    }

    if (check_axis_corners) {
      std::vector<int> moved_cols;
      for (int qi = 0; qi < nq; ++qi) {
        if (std::abs(qb[qi] - qa[qi]) > 1e-4 && failing_col[static_cast<std::size_t>(qi)]) {
          moved_cols.push_back(qi);
        }
      }
      if (moved_cols.size() >= 2U) {
        static constexpr double kEdge4[4] = {0.25, 0.5, 0.75, 1.0};
        static constexpr double kEdge2[2] = {0.5, 1.0};
        static constexpr double kTail3[3] = {0.25, 0.5, 0.75};
        static constexpr double kTail1[1] = {0.5};
        const bool fine = moved_cols.size() <= 8U;
        const double * edge_us = fine ? kEdge4 : kEdge2;
        const int n_edge = fine ? 4 : 2;
        const double * tail_us = fine ? kTail3 : kTail1;
        const int n_tail = fine ? 3 : 1;

        for (int col : moved_cols) {
          for (int ei = 0; ei < n_edge; ++ei) {
            for (int qi = 0; qi < nq; ++qi) q_scratch[qi] = qa[qi];
            q_scratch[col] = qa[col] + edge_us[ei] * (qb[col] - qa[col]);
            const double d = eval_min();
            if (!std::isfinite(d)) return -1;
            if (d < min_d) min_d = d;
            if (has_threshold && min_d < threshold_m) {
              out_min_d = min_d;
              return 0;
            }
          }
          for (int ti = 0; ti < n_tail; ++ti) {
            const double u = tail_us[ti];
            for (int qi = 0; qi < nq; ++qi) {
              const double qc = (qi == col) ? qb[qi] : qa[qi];
              q_scratch[qi] = qc + u * (qb[qi] - qc);
            }
            const double d = eval_min();
            if (!std::isfinite(d)) return -1;
            if (d < min_d) min_d = d;
            if (has_threshold && min_d < threshold_m) {
              out_min_d = min_d;
              return 0;
            }
          }
        }
      }
    }

    out_min_d = min_d;
    return 0;
  }
};

}  // namespace

extern "C" {

int fc_abi_version() noexcept {
  return kFollowCollisionAbiVersion;
}

void * fc_create(
  const char * kin_urdf,
  const char * col_urdf,
  const int32_t * pair_first,
  const int32_t * pair_second,
  int n_pairs,
  const double * lever_mat,
  int lever_nq)
{
  try {
    if (!kin_urdf || !col_urdf || n_pairs < 0 || lever_nq <= 0) return nullptr;
    return new NativeEngine(
      std::string(kin_urdf), std::string(col_urdf),
      pair_first, pair_second, n_pairs, lever_mat, lever_nq);
  } catch (...) {
    return nullptr;
  }
}

void fc_destroy(void * handle) {
  delete static_cast<NativeEngine *>(handle);
}

int fc_model_nq(const void * handle) {
  const auto * eng = static_cast<const NativeEngine *>(handle);
  return eng ? eng->nq : -1;
}

int fc_model_ngeoms(const void * handle) {
  const auto * eng = static_cast<const NativeEngine *>(handle);
  return eng ? static_cast<int>(eng->geom_model.ngeoms) : -1;
}

int fc_min_profile_distance_certified_pair(
  void * handle,
  const double * qa,
  const double * va,
  const double * qa_hi,
  const double * va_hi,
  const double * qb,
  const double * vmax_arr,
  int has_hi,
  const int32_t * view_pids,
  int n_view_pairs,
  const uint8_t * active_joint_mask,
  int mask_len,
  const double * extra_margin,
  double jerk_smoothing_s,
  double threshold_m,
  double min_half_dt_s,
  int max_evals,
  double * out_lb,
  double * out_min_sampled)
{
  try {
    auto * eng = static_cast<NativeEngine *>(handle);
    if (!eng || !qa || !qb || !out_lb || !out_min_sampled) return -2;
    std::lock_guard<std::mutex> lock(eng->mtx);
    return eng->certified_profile_pair_impl(
      qa, va, qa_hi, va_hi, qb, vmax_arr, has_hi != 0,
      view_pids, n_view_pairs, active_joint_mask, mask_len, extra_margin,
      jerk_smoothing_s, threshold_m, min_half_dt_s, max_evals,
      *out_lb, *out_min_sampled);
  } catch (...) {
    return -2;
  }
}

int fc_verify_rt_envelope_certified(
  void * handle,
  double cmd_age_s,
  const double * q_base,
  const double * cmd_pos,
  const double * cmd_vel,
  const uint8_t * has_cmd,
  const double * t_min,
  const double * t_max,
  const int8_t * t_ord,
  const double * q_cand,
  const double * vmax_arr,
  const int32_t * view_pids,
  int n_view_pairs,
  const uint8_t * active_joint_mask,
  int mask_len,
  double jerk_smoothing_s,
  double threshold_m,
  double min_outer_dt_s,
  int max_outer_evals,
  double min_inner_dt_s,
  int max_inner_evals,
  double * out_lb)
{
  try {
    auto * eng = static_cast<NativeEngine *>(handle);
    if (!eng || !q_base || !cmd_pos || !cmd_vel || !has_cmd || !t_min || !t_max || !t_ord || !q_cand || !out_lb) {
      return -2;
    }
    std::lock_guard<std::mutex> lock(eng->mtx);
    return eng->verify_rt_envelope_impl(
      cmd_age_s, q_base, cmd_pos, cmd_vel, has_cmd, t_min, t_max, t_ord, q_cand, vmax_arr,
      view_pids, n_view_pairs, active_joint_mask, mask_len, jerk_smoothing_s, threshold_m,
      min_outer_dt_s, max_outer_evals, min_inner_dt_s, max_inner_evals,
      *out_lb);
  } catch (...) {
    return -2;
  }
}

int fc_min_linear_segment_distance(
  void * handle,
  const double * qa,
  const double * qb,
  const int32_t * view_pids,
  int n_view_pairs,
  int samples,
  int check_axis_corners,
  int has_threshold,
  double threshold_m,
  double * out_min_d)
{
  try {
    auto * eng = static_cast<NativeEngine *>(handle);
    if (!eng || !qa || !qb || !out_min_d) return -2;
    std::lock_guard<std::mutex> lock(eng->mtx);
    return eng->min_linear_segment_impl(
      qa, qb, view_pids, n_view_pairs, samples, check_axis_corners != 0,
      has_threshold != 0, threshold_m, *out_min_d);
  } catch (...) {
    return -2;
  }
}

}  // extern "C"
