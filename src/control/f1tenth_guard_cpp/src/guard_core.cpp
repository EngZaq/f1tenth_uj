// f1tenth_guard_cpp (14 Dec, item D): the matrix part of physical_path_guard.swept_path_guard in C++ (C ABI).
// Line-by-line with the numpy code (physical_path_guard.py lines 100-129):
//   ox, oy        = the per-pose ray origin (computed by the caller with numpy, passed in)
//   dx, dy        = co*cos(a) + si*sin(a), -si*cos(a) + co*sin(a)      (cos / sin of the angles passed in)
//   _slab_interval(origin, direction, lo, hi) for x and y
//   entry = maximum(maximum(nx, ny), 0.), ray_exit = minimum(fx, fy), intersect = ray_exit >= entry
//   possible = intersect & (ray_exit >= UNKNOWN_START_M) & (entry <= unknown_end_m)
//   farthest = max over poses of where(possible, minimum(ray_exit, unknown_end_m), 0.)
//   hit      = any over poses of (intersect & (ranges >= entry) & (ranges <= ray_exit))   (valid & hit: caller)
// Built with -ffp-contract=off: no FMA, so each product / sum is rounded like numpy's separate ufunc calls.
#include "f1tenth_guard_cpp/guard_core.h"

#include <cmath>
#include <limits>

namespace
{
// numpy.maximum / numpy.minimum (scalar loops): (a >= b || isnan(a)) ? a : b, NaN propagates
inline double np_max(double a, double b) {return (a >= b || std::isnan(a)) ? a : b;}
inline double np_min(double a, double b) {return (a <= b || std::isnan(a)) ? a : b;}

// _slab_interval for one (origin, direction): returns near / far exactly as the numpy expression does
inline void slab(double origin, double direction, double lo, double hi, double & near, double & far)
{
  const double inf = std::numeric_limits<double>::infinity();
  const bool parallel = std::fabs(direction) < 1.e-10;
  double t1, t2;
  if (parallel) {
    t1 = -inf;
    t2 = inf;
  } else {
    t1 = (lo - origin) / direction;
    t2 = (hi - origin) / direction;
  }
  near = np_min(t1, t2);
  far = np_max(t1, t2);
  if (parallel && ((origin < lo) || (origin > hi))) {
    near = inf;
    far = -inf;
  }
}
}  // namespace

extern "C" int f1tenth_guard_abi_version(void) {return F1TENTH_GUARD_ABI_VERSION;}

extern "C" int f1tenth_guard_sweep(
  const double * ox, const double * oy, const double * co, const double * si, int n_traj,
  const double * ca, const double * sa, const double * ranges, int n_rays,
  double x0, double x1, double y0, double y1, double unknown_start, double unknown_end,
  double * farthest, unsigned char * hit)
{
  if (!ox || !oy || !co || !si || !ca || !sa || !ranges || !farthest || !hit || n_traj <= 0 || n_rays <= 0) {
    return -1;
  }
  for (int j = 0; j < n_rays; ++j) {
    const double c = ca[j], s = sa[j], r = ranges[j];
    double best = 0.0;
    bool any = false;
    for (int i = 0; i < n_traj; ++i) {
      const double cx = co[i] * c;           // numpy: co*cos(a) then + si*sin(a) (two rounded products, one sum)
      const double sy = si[i] * s;
      const double dx = cx + sy;
      const double nsi = -si[i];
      const double dy = nsi * c + co[i] * s;
      double nx, fx, ny, fy;
      slab(ox[i], dx, x0, x1, nx, fx);
      slab(oy[i], dy, y0, y1, ny, fy);
      const double entry = np_max(np_max(nx, ny), 0.0);
      const double ray_exit = np_min(fx, fy);
      const bool intersect = ray_exit >= entry;
      const bool possible = intersect && (ray_exit >= unknown_start) && (entry <= unknown_end);
      const double v = possible ? np_min(ray_exit, unknown_end) : 0.0;
      best = (i == 0) ? v : np_max(best, v);
      if (intersect && (r >= entry) && (r <= ray_exit)) {
        any = true;
      }
    }
    farthest[j] = best;
    hit[j] = any ? 1 : 0;
  }
  return 0;
}
