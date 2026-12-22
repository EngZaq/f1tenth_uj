// f1tenth_guard_cpp (14 Dec, item D): C ABI of the swept-path guard core (physical_path_guard.swept_path_guard).
#ifndef F1TENTH_GUARD_CPP__GUARD_CORE_H_
#define F1TENTH_GUARD_CPP__GUARD_CORE_H_

#ifdef __cplusplus
extern "C" {
#endif

#define F1TENTH_GUARD_ABI_VERSION 1

int f1tenth_guard_abi_version(void);

// 17 Dec (G4): the trajectory is any list of poses: the commanded arc or a Pure Pursuit plan polyline
// (physical_path_guard.plan_trajectory); ABI 1 unchanged, test vectors cover both.
// For every forward ray j (n_rays) against every trajectory pose i (n_traj), in the pose's rear-axle body frame:
//   origin (ox[i], oy[i]), direction dx = co[i]*ca[j] + si[i]*sa[j], dy = (-si[i])*ca[j] + co[i]*sa[j],
//   slab test against [x0, x1] x [y0, y1] (|direction| < 1e-10 = parallel: inside -> (-inf, inf), outside -> empty),
//   entry = max(max(near_x, near_y), 0), exit = min(far_x, far_y), intersect = exit >= entry.
// farthest[j] = max_i (intersect && exit >= unknown_start && entry <= unknown_end ? min(exit, unknown_end) : 0)
// hit[j]      = any_i (intersect && ranges[j] >= entry && ranges[j] <= exit)          (1 / 0)
// min / max follow numpy (NaN propagates, the first operand wins a tie). Returns 0, or -1 on a null pointer or
// a non-positive count (outputs untouched).
int f1tenth_guard_sweep(const double * ox, const double * oy, const double * co, const double * si, int n_traj,
                        const double * ca, const double * sa, const double * ranges, int n_rays,
                        double x0, double x1, double y0, double y1, double unknown_start, double unknown_end,
                        double * farthest, unsigned char * hit);

#ifdef __cplusplus
}
#endif

#endif  // F1TENTH_GUARD_CPP__GUARD_CORE_H_
