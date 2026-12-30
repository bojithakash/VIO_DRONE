// Same operations in the same order as the numpy code they replace (named above each kernel).
#include <algorithm>
#include <cmath>
#include <cstdint>
static constexpr double EPS = 1e-9;
static inline double norm3(double x, double y, double z) { return std::sqrt(x*x + y*y + z*z); }

extern "C" {
// local_mppi.LocalPlanner.rollout.  q = dt, max_acc, max_dec, max_h, max_v, v_cap, fixed_alt (NaN = off), alt_kp, alt_kd.  U (M,N,3) -> P,V (M,N+1,3), A (M,N,3)
void rollout(int64_t M, int64_t N, const double * p0, const double * v0, const double * U, const double * q, double * P, double * V, double * A) {
  const double dt = q[0], am = q[1], dec = q[2], vcap = q[5], za = q[6], kp = q[7], kd = q[8];
  const double a_lim = std::max(am, dec), step = dec * dt, LH = std::min(vcap, q[3]), LZ = std::min(q[4], std::max(vcap, 0.0)); const bool alt = !std::isnan(za);
  for (int64_t m = 0; m < M; ++m, U += 3*N, A += 3*N, P += 3*(N + 1), V += 3*(N + 1)) {
    for (int c = 0; c < 3; ++c) { P[c] = p0[c]; V[c] = v0[c]; }
    for (int64_t k = 0; k < N; ++k) {
      const double * u = U + 3*k, * p = P + 3*k, * v = V + 3*k; double * a_ = A + 3*k, * pn = P + 3*(k + 1), * vn = V + 3*(k + 1);
      double a[3] = {u[0], u[1], alt ? kp*(za - p[2]) - kd*v[2] : u[2]};
      double n = norm3(a[0], a[1], a[2]), s = n > am ? am / std::max(n, EPS) : 1.0; for (double & x : a) x *= s;
      double w[3] = {v[0] + a[0]*dt, v[1] + a[1]*dt, v[2] + a[2]*dt};
      const double vh = std::hypot(w[0], w[1]), lh = std::max(LH, std::hypot(v[0], v[1]) - step), lz = std::max(LZ, std::abs(v[2]) - step);
      s = vh > lh ? lh / std::max(vh, EPS) : 1.0; w[0] *= s; w[1] *= s; w[2] = std::min(std::max(w[2], -lz), lz);
      double b[3]; for (int c = 0; c < 3; ++c) b[c] = (w[c] - v[c]) / dt;
      n = norm3(b[0], b[1], b[2]); s = n > a_lim ? a_lim / std::max(n, EPS) : 1.0;
      for (int c = 0; c < 3; ++c) { a_[c] = b[c]*s; vn[c] = v[c] + a_[c]*dt; pn[c] = p[c] + v[c]*dt + 0.5*a_[c]*dt*dt; }
    }
  }
}

// field.DistanceField._sample: trilinear, scipy map_coordinates(order=1, mode='nearest'), `outside` beyond the window
void sample(const float * g, const int64_t * sh, const double * o, double res, int64_t n, const double * P, double outside, float * out) {
  const int64_t st[3] = {sh[1]*sh[2], sh[2], 1};
  for (int64_t i = 0; i < n; ++i, P += 3) {
    double w[3][2]; int64_t at[3][2]; bool in = true;
    for (int c = 0; c < 3 && in; ++c) {
      double x = (P[c] - o[c]) / res - 0.5; if (!(x >= -0.5 && x <= sh[c] - 0.5)) { in = false; break; }
      x = std::min(std::max(x, 0.0), static_cast<double>(sh[c] - 1));
      const double f = std::floor(x); const int64_t j = static_cast<int64_t>(f); w[c][1] = x - f; w[c][0] = 1.0 - w[c][1];
      at[c][0] = j*st[c]; at[c][1] = std::min(j + 1, sh[c] - 1)*st[c];
    }
    if (!in) { out[i] = static_cast<float>(outside); continue; }
    double t = 0;
    for (int a = 0; a < 2; ++a) for (int b = 0; b < 2; ++b) for (int c = 0; c < 2; ++c) t += static_cast<double>(g[at[0][a] + at[1][b] + at[2][c]]) * w[0][a] * w[1][b] * w[2][c];
    out[i] = static_cast<float>(t);
  }
}

// local_mppi.PathRef.project: nearest point on the polyline (m segments A..B, lengths seg, arc length cum)
void project(int64_t n, const double * X, int64_t m, const double * A, const double * B, const double * seg, const double * cum, double * cross, double * s, double * tan) {
  for (int64_t i = 0; i < n; ++i, X += 3, tan += 3) {
    double best = INFINITY, bt = 0; int64_t bj = 0;
    for (int64_t j = 0; j < m; ++j) {
      const double * a = A + 3*j, * b = B + 3*j; const double d[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
      const double t = std::min(std::max(((X[0] - a[0])*d[0] + (X[1] - a[1])*d[1] + (X[2] - a[2])*d[2]) / std::max(d[0]*d[0] + d[1]*d[1] + d[2]*d[2], EPS), 0.0), 1.0);
      const double e[3] = {X[0] - (a[0] + t*d[0]), X[1] - (a[1] + t*d[1]), X[2] - (a[2] + t*d[2])}; const double q = e[0]*e[0] + e[1]*e[1] + e[2]*e[2];
      if (q < best) { best = q; bj = j; bt = t; }
    }
    const double L = std::max(seg[bj], EPS); for (int c = 0; c < 3; ++c) tan[c] = (B[3*bj + c] - A[3*bj + c]) / L;
    cross[i] = std::sqrt(best); s[i] = cum[bj] + bt*seg[bj];
  }
}

// voxel_map.LocalVoxelMap.integrate: every ray sampled at `step`; cells inside the window are marked
void mark_rays(int64_t n, const double * vec, const double * rng, const int64_t * ns, const double * o, double step, double res, const int64_t * org, const int64_t * sh, bool * mark) {
  for (int64_t i = 0; i < n; ++i, vec += 3)
    for (int64_t k = 0; k < ns[i]; ++k) {
      const double t = (k*step) / rng[i]; int64_t q[3]; bool in = true;
      for (int c = 0; c < 3; ++c) { q[c] = static_cast<int64_t>(std::floor((o[c] + vec[c]*t) / res)) - org[c]; in &= q[c] >= 0 && q[c] < sh[c]; }
      if (in) mark[(q[0]*sh[1] + q[1])*sh[2] + q[2]] = true;
    }
}
}
