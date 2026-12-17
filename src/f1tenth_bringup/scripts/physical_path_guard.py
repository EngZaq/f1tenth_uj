#!/usr/bin/env python3
"""Read-only geometry math for physical F1TENTH swept-path preconditions.

A PASS is *not* proof of safety: +inf is unknown, even when its measured
angular strip appears narrow. Firmware limits, braking, hardware cutoff and
obstacle-detection validation are independent requirements for motion.
"""
import math
import numpy as np

WHEELBASE_M=.260
LIDAR_X_M=.215
LIDAR_Y_M=0.
REAR_BODY_X_M=-.040
FRONT_BODY_X_M=.305
BODY_HALF_WIDTH_M=.0985
EXTRA_MARGIN_M=.080
LOOKAHEAD_TRAVEL_M=.80
MAX_UNKNOWN_RUN_DEG=1.5     # historical; now informational
MIN_SWEPT_KNOWN_FRACTION=.72
MAX_UNKNOWN_INTERSECTION_WIDTH_M=.020  # experimental software precondition, not safety standard
UNKNOWN_START_M=.18
UNKNOWN_END_M=1.20
# 6 Dec (Moatasem overnight, FOR ZAID'S REVIEW; used only when the mux runs guard_speed_dependent:=true, default
# false): swept travel that grows with speed so the checked arc covers the stop. Floor measurements 5 Dec (brake
# command -> rest, 5 A): 0.45 m at 1.0 m/s, mean deceleration 1.1-1.2 m/s^2; brake onset 0.03-0.07 s.
SPEED_TRAVEL_REACTION_S=.10   # brake onset + one mux tick
SPEED_TRAVEL_DECEL_MPS2=1.0   # conservative (measured 1.08-1.23 at 1.0 m/s)
SPEED_TRAVEL_MARGIN_M=.15
SPEED_TRAVEL_ZONE_EXTRA_M=.40 # unknown-ray zone end = travel + this (the default zone 1.20 m = 0.80 + 0.40)


# 14 Dec (Moatasem, FOR ZAID'S REVIEW; used only when the mux runs guard_impl:=cpp, default python = unchanged): the
# per-ray matrix part (slab test of every ray against the body box at every trajectory pose) in C++,
# src/control/f1tenth_guard_cpp (lib/libf1tenth_guard_cpp.so, C ABI, ctypes). Same arithmetic (no FMA, numpy's
# min / max rules): bit-identical farthest / hit per ray; everything else (trajectory, cos / sin, validity, the
# report) stays this numpy code. impl='python' is the code below, untouched.
GUARD_IMPLS=('python','cpp')
_CPP_GUARD=None


def load_cpp_guard():
    """ctypes handle of libf1tenth_guard_cpp.so from the ament prefix of f1tenth_guard_cpp (cached). RuntimeError
    if the package is not built / not sourced or the ABI version differs: the mux refuses to start then."""
    global _CPP_GUARD
    if _CPP_GUARD is not None:
        return _CPP_GUARD
    import ctypes
    import os
    try:
        from ament_index_python.packages import get_package_prefix
        prefix=get_package_prefix('f1tenth_guard_cpp')
    except Exception as exc:  # PackageNotFoundError, no ament_index_python
        raise RuntimeError('guard_impl cpp: package f1tenth_guard_cpp not found (%s): colcon build --packages-select '
                           'f1tenth_guard_cpp and source install/setup.bash' % exc)
    path=os.path.join(prefix,'lib','libf1tenth_guard_cpp.so')
    try:
        lib=ctypes.CDLL(path)
    except OSError as exc:
        raise RuntimeError('guard_impl cpp: cannot load %s (%s)' % (path,exc))
    lib.f1tenth_guard_abi_version.restype=ctypes.c_int
    if lib.f1tenth_guard_abi_version()!=1:
        raise RuntimeError('guard_impl cpp: %s ABI version %d, need 1' % (path,lib.f1tenth_guard_abi_version()))
    dp=np.ctypeslib.ndpointer(dtype=np.float64,ndim=1,flags='C_CONTIGUOUS')
    up=np.ctypeslib.ndpointer(dtype=np.uint8,ndim=1,flags='C_CONTIGUOUS')
    d=ctypes.c_double
    lib.f1tenth_guard_sweep.restype=ctypes.c_int
    lib.f1tenth_guard_sweep.argtypes=[dp,dp,dp,dp,ctypes.c_int,dp,dp,dp,ctypes.c_int,d,d,d,d,d,d,dp,up]
    lib.path=path
    _CPP_GUARD=lib
    return lib


def _sweep_cpp(ox,oy,co,si,angles,ranges,x0,x1,y0,y1,unknown_end_m):
    """-> (farthest, hit) per ray, as the numpy lines of swept_path_guard compute them (hit before the valid mask)"""
    lib=load_cpp_guard()
    f=lambda a:np.ascontiguousarray(np.asarray(a,dtype=np.float64).ravel())
    ox,oy,co,si=f(ox),f(oy),f(co),f(si)
    ca,sa,rr=f(np.cos(angles)),f(np.sin(angles)),f(ranges)
    farthest=np.empty(rr.size,dtype=np.float64)
    hit=np.empty(rr.size,dtype=np.uint8)
    rc=lib.f1tenth_guard_sweep(ox,oy,co,si,int(ox.size),ca,sa,rr,int(rr.size),float(x0),float(x1),float(y0),
                               float(y1),float(UNKNOWN_START_M),float(unknown_end_m),farthest,hit)
    if rc!=0:
        raise RuntimeError('f1tenth_guard_sweep returned %d' % rc)
    return farthest,hit.astype(bool)


# 17 Dec (Moatasem, FOR ZAID'S REVIEW; used only when the mux runs guard_length_mode:=brake_table and / or
# guard_path_source:=plan, defaults fixed / arc = unchanged). G1: checked length past the bumper (= rear-axle travel of
# the swept body) = v x 0.10 + d_brake(v) + 0.15 m, minimum 0.20 m; d_brake from config/real_car/brake_table.yaml at the
# active brake current (largest row per speed; below the lowest measured speed v^2 scaling from it, linear between
# rows, above the highest v^2 scaling from it and extrapolated = True); v = max(commanded, measured). G3: the length
# is never taken below the one at 0.5 m/s (start / re-arm at standstill). G2: the same body + margin swept along the
# Pure Pursuit plan (/pure_pursuit/plan, base_link at the pose stamp) instead of the commanded arc.
# 17 Dec (Moatasem, FOR ZAID'S REVIEW): yaml key length_is_total (default false = the rule above). true: the rows give
# length_m = the TOTAL checked length past the bumper directly (no v x 0.10, no + 0.15 m); same interpolation (largest
# row per speed, v^2 below the lowest / above the highest speed with extrapolated = True), minimum 0.20 m, G3 floor.
BRAKE_REACTION_S=.10
BRAKE_LENGTH_MARGIN_M=.15
BRAKE_LENGTH_MIN_M=.20
BRAKE_START_SPEED_MPS=.50
PLAN_MAX_AGE_S=.15
GUARD_LENGTH_MODES=('fixed','brake_table')
GUARD_PATH_SOURCES=('arc','plan')


class BrakeTable(dict):
    """{current A: [(speed, value), ...]}; length_is_total: value = the total checked length (True) or d_brake (False)"""
    length_is_total=False


def load_brake_table(path):
    """brake_table.yaml (rows of current_a, speed_mps, d_brake_m; 17 Dec: or length_is_total: true and rows of
    current_a, speed_mps, length_m) -> BrakeTable {current A: [(speed, value), ...] by speed, the largest value per
    speed}, .length_is_total. With length_is_total false the rows are d_brake_rows when the file has them, else rows.
    ValueError on an empty / malformed table."""
    import yaml
    with open(path) as f:
        y=yaml.safe_load(f) or {}
    total=y.get('length_is_total',False)
    if not isinstance(total,bool):
        raise ValueError('brake table %s: length_is_total must be true or false, got %r' % (path,total))
    key='length_m' if total else 'd_brake_m'
    rows=(y.get('rows') if total else (y.get('d_brake_rows') or y.get('rows'))) or []
    tab={}
    for r in rows:
        if key not in r:
            raise ValueError('brake table %s row %r: needs %s (length_is_total %s)' % (path,r,key,str(total).lower()))
        a,v,d=float(r['current_a']),float(r['speed_mps']),float(r[key])
        if not (math.isfinite(a) and math.isfinite(v) and math.isfinite(d) and a>0 and v>0 and d>0):
            raise ValueError('brake table row %r: current, speed and distance must be finite and > 0' % (r,))
        best=tab.setdefault(a,{})
        best[v]=max(best.get(v,0.),d)
    if not tab:
        raise ValueError('brake table %s has no rows' % path)
    out=BrakeTable((a,sorted(b.items())) for a,b in tab.items())
    out.length_is_total=total
    return out


def brake_distance(table,current_a,speed_mps):
    """-> (d_brake m, extrapolated) from the rows of current_a (KeyError when that current has no row)"""
    rows=table[float(current_a)]
    v=abs(float(speed_mps))
    v0,d0=rows[0]
    if v<=v0:
        return d0*(v/v0)**2,False
    v1,d1=rows[-1]
    if v>v1:
        return d1*(v/v1)**2,True
    for (va,da),(vb,db) in zip(rows[:-1],rows[1:]):
        if va<=v<=vb:
            return da+(db-da)*(v-va)/(vb-va),False
    return d1,False


def brake_table_length(table,current_a,v_cmd,v_meas):
    """G1 + G3 -> dict(length_m, speed_used_mps, d_brake_m (None when length_is_total), extrapolated)"""
    vs=[x for x in (v_cmd,v_meas) if x is not None and math.isfinite(float(x))]
    v=max([0.]+[float(x) for x in vs])
    v=max(v,BRAKE_START_SPEED_MPS)
    d,ext=brake_distance(table,current_a,v)
    if getattr(table,'length_is_total',False):
        return {'length_m':max(BRAKE_LENGTH_MIN_M,d),'speed_used_mps':v,'d_brake_m':None,'extrapolated':bool(ext)}
    return {'length_m':max(BRAKE_LENGTH_MIN_M,v*BRAKE_REACTION_S+d+BRAKE_LENGTH_MARGIN_M),'speed_used_mps':v,
            'd_brake_m':d,'extrapolated':bool(ext)}


def plan_to_current(px,py,age_s,speed_mps,steer_rad):
    """plan points in base_link at the pose stamp -> the current base_link: the car moved speed x age along the arc of
    the commanded steer since then (dead reckoning; age <= PLAN_MAX_AGE_S)"""
    ds=max(0.,float(speed_mps))*max(0.,float(age_s))
    k=math.tan(steer_rad)/WHEELBASE_M
    if abs(k)<1e-9:
        dx,dy,dth=ds,0.,0.
    else:
        dth=k*ds
        dx,dy=math.sin(dth)/k,(1.-math.cos(dth))/k
    c,s=math.cos(dth),math.sin(dth)
    qx,qy=np.asarray(px,dtype=np.float64)-dx,np.asarray(py,dtype=np.float64)-dy
    return c*qx+s*qy,-s*qx+c*qy


def plan_trajectory(px,py,length_m,spacing=.04):
    """plan polyline (current base_link, from the closest path point forward) -> (N, 3) rear-axle poses for
    swept_path_guard(trajectory=...): the car's own pose (0, 0, 0) first, then the plan every `spacing` m up to
    length_m of plan arc, yaw = the segment direction. None when the plan has < 2 points or is shorter than length_m."""
    px,py=np.asarray(px,dtype=np.float64),np.asarray(py,dtype=np.float64)
    if px.size<2 or px.size!=py.size or not (np.all(np.isfinite(px)) and np.all(np.isfinite(py))):
        return None
    seg=np.hypot(np.diff(px),np.diff(py))
    s=np.concatenate([[0.],np.cumsum(seg)])
    if s[-1]+1e-9<length_m:
        return None
    n=max(2,math.ceil(length_m/spacing)+1)
    su=np.linspace(0.,length_m,n)
    x,y=np.interp(su,s,px),np.interp(su,s,py)
    yaw_seg=np.arctan2(np.diff(py),np.diff(px))
    k=np.clip(np.searchsorted(s,su,side='right')-1,0,yaw_seg.size-1)
    return np.vstack([[0.,0.,0.],np.column_stack([x,y,yaw_seg[k]])])


def speed_dependent_travel(speed_mps,reaction_s=SPEED_TRAVEL_REACTION_S,decel_mps2=SPEED_TRAVEL_DECEL_MPS2,
                           margin_m=SPEED_TRAVEL_MARGIN_M,floor_m=LOOKAHEAD_TRAVEL_M):
    """max(floor, v t_react + v^2 / (2 a) + margin): 0.80 m up to ~1.0 m/s, 1.43 m at 1.5 m/s"""
    v=abs(float(speed_mps)) if math.isfinite(float(speed_mps)) else 0.
    return max(floor_m,v*reaction_s+v*v/(2.*decel_mps2)+margin_m)


def _trajectory(steer, travel, spacing=.04):
    k=math.tan(steer)/WHEELBASE_M
    n=max(2,math.ceil(travel/spacing)+1)
    s=np.linspace(0.,travel,n)
    t=k*s
    if abs(k)<1e-9:
        x=s
        y=np.zeros_like(s)
    else:
        x=np.sin(t)/k
        y=(1.-np.cos(t))/k
    return x[:,None],y[:,None],np.cos(t)[:,None],np.sin(t)[:,None]


def _slab_interval(origin,direction,lo,hi):
    # Avoid invalid numpy arithmetic when ray nearly parallel to axis.
    parallel=np.abs(direction)<1.e-10
    with np.errstate(divide='ignore',invalid='ignore'):
        t1=np.where(parallel,-np.inf,(lo-origin)/direction)
        t2=np.where(parallel, np.inf,(hi-origin)/direction)
    near=np.minimum(t1,t2)
    far=np.maximum(t1,t2)
    outside=parallel & ((origin<lo)|(origin>hi))
    near=np.where(outside,np.inf,near)
    far=np.where(outside,-np.inf,far)
    return near,far


def swept_path_guard(scan,speed_mps,steer_rad,
                     lookahead_travel_m=LOOKAHEAD_TRAVEL_M,
                     margin_m=EXTRA_MARGIN_M,
                     max_unknown_run_deg=MAX_UNKNOWN_RUN_DEG,
                     min_known_fraction=MIN_SWEPT_KNOWN_FRACTION,
                     unknown_end_m=UNKNOWN_END_M,
                     impl='python', trajectory=None):
    """trajectory (17 Dec G2, default None = the arc of steer_rad over lookahead_travel_m, unchanged): an (N, 3)
    array of rear-axle poses (x, y, yaw) in the current base_link frame (plan_trajectory()), swept instead of the arc;
    the report's path_lookahead_m stays the given travel."""
    if impl not in GUARD_IMPLS:
        raise ValueError('swept_path_guard impl must be python or cpp, got %r' % (impl,))
    bad={'ready':False,'reason':'BAD_SCAN_GEOMETRY','nearest_obstacle_m':None,
         'swept_known_fraction':0.,'max_unknown_run_deg':None}
    try:
        amin=float(scan.angle_min)
        da=float(scan.angle_increment)
        rmin=float(scan.range_min)
        rmax=float(scan.range_max)
        rr=np.asarray(scan.ranges,dtype=np.float64)
        nums=(amin,da,rmin,rmax,float(speed_mps),float(steer_rad),
              lookahead_travel_m,margin_m,max_unknown_run_deg,min_known_fraction)
        if (rr.ndim!=1 or rr.size<1000 or not all(math.isfinite(v) for v in nums)
            or da<=0 or rmin<0 or rmax<=rmin or speed_mps<0
            or abs(steer_rad)>.5 or lookahead_travel_m<=0 or margin_m<0
            or max_unknown_run_deg<=0 or not 0<min_known_fraction<=1
            or not (math.isfinite(unknown_end_m) and unknown_end_m>UNKNOWN_START_M)):
            return bad
    except (AttributeError,ValueError,TypeError):
        return bad

    aa=amin+np.arange(rr.size)*da
    sector=np.abs(aa)<=np.pi/2
    angles=aa[sector]
    ranges=rr[sector]
    if angles.size<40:
        return dict(bad,reason='NO_FORWARD_SCAN_SECTOR')

    if trajectory is None:
        cx,cy,co,si=_trajectory(steer_rad,lookahead_travel_m)
    else:
        tp=np.asarray(trajectory,dtype=np.float64)
        if tp.ndim!=2 or tp.shape[1]!=3 or tp.shape[0]<2 or not np.all(np.isfinite(tp)):
            return dict(bad,reason='BAD_PLAN_TRAJECTORY')
        cx,cy=tp[:,0][:,None],tp[:,1][:,None]
        co,si=np.cos(tp[:,2])[:,None],np.sin(tp[:,2])[:,None]
    # All rays transformed into each candidate rear-axle body frame.
    ox=co*(LIDAR_X_M-cx)+si*(LIDAR_Y_M-cy)
    oy=-si*(LIDAR_X_M-cx)+co*(LIDAR_Y_M-cy)
    x0,x1=REAR_BODY_X_M-margin_m,FRONT_BODY_X_M+margin_m
    y0,y1=-BODY_HALF_WIDTH_M-margin_m,BODY_HALF_WIDTH_M+margin_m
    if impl=='cpp':
        # 14 Dec guard_impl cpp: the same per-ray farthest / hit from f1tenth_guard_cpp (bit-identical)
        farthest,cpp_hit=_sweep_cpp(ox,oy,co,si,angles,ranges,x0,x1,y0,y1,unknown_end_m)
    else:
        dx=co*np.cos(angles)[None,:]+si*np.sin(angles)[None,:]
        dy=-si*np.cos(angles)[None,:]+co*np.sin(angles)[None,:]

        nx,fx=_slab_interval(ox,dx,x0,x1)
        ny,fy=_slab_interval(oy,dy,y0,y1)
        entry=np.maximum(np.maximum(nx,ny),0.)
        ray_exit=np.minimum(fx,fy)
        intersect=ray_exit>=entry

        # A ray can intersect the swept body while remaining UNKNOWN (+inf).
        # Track its farthest possible path intersection, not a fake max-range.
        possible=intersect & (ray_exit>=UNKNOWN_START_M) & (entry<=unknown_end_m)
        farthest=np.max(np.where(possible,np.minimum(ray_exit,unknown_end_m),0.),axis=0)
    relevant=farthest>0
    used=int(np.count_nonzero(relevant))
    if used<30:
        return dict(bad,reason='NO_RELEVANT_FORWARD_RAYS')

    valid=np.isfinite(ranges)&(ranges>rmin)&(ranges<=rmax)
    unknown=relevant&~valid
    missing=int(np.count_nonzero(unknown))
    known_fraction=(used-missing)/used
    # Distances used only when measurement exists, no-echo never obstacle-free.
    if impl=='cpp':
        colliding=valid & cpp_hit
    else:
        colliding=valid & np.any(intersect & (ranges[None,:]>=entry) & (ranges[None,:]<=ray_exit),axis=0)
    hit_idx=np.flatnonzero(colliding)
    obstacle_count=int(hit_idx.size)
    hits=[]
    for i in hit_idx[np.argsort(ranges[hit_idx])[:5]]:
        d=float(ranges[i]); a=float(angles[i]); x=LIDAR_X_M+d*math.cos(a);y=LIDAR_Y_M+d*math.sin(a)
        hits.append({'distance_m':round(d,4),'angle_deg':round(math.degrees(a),2),
            'rear_axle_frame_x_m':round(x,4),'rear_axle_frame_y_m':round(y,4),
            'inside_uninflated_body_rectangle':REAR_BODY_X_M<=x<=FRONT_BODY_X_M and abs(y)<=BODY_HALF_WIDTH_M,
            'inside_vehicle_body_plus_2cm':REAR_BODY_X_M-.02<=x<=FRONT_BODY_X_M+.02 and abs(y)<=BODY_HALF_WIDTH_M+.02})
    sectors=[]
    active=np.flatnonzero(unknown)
    if active.size:
        groups=np.split(active,np.flatnonzero(np.diff(active)>1)+1)
        for g in groups:
            r_far=float(np.max(farthest[g]));n=len(g);width=2*r_far*math.sin(n*da/2)
            sectors.append({'start_angle_deg':round(math.degrees(angles[g[0]]),2),
                'end_angle_deg':round(math.degrees(angles[g[-1]]),2),
                'angle_span_deg':round(math.degrees(n*da),3),'ray_count':n,
                'farthest_path_intersection_sample_m':round(r_far,3),
                'unobserved_width_at_farthest_sample_m':round(width,4)})
    sectors.sort(key=lambda q:q['unobserved_width_at_farthest_sample_m'],reverse=True)
    maxdeg=max((s['angle_span_deg'] for s in sectors),default=0.)
    maxwidth=max((s['unobserved_width_at_farthest_sample_m'] for s in sectors),default=0.)
    observed=ranges[relevant&valid]
    nearest=float(np.min(observed)) if observed.size else None
    details={
      'nearest_obstacle_m':round(float(ranges[hit_idx[np.argmin(ranges[hit_idx])]]),3) if obstacle_count else None,
      'nearest_obstacle_detail':hits[0] if hits else None,
      'blocking_return_count':obstacle_count,'closest_blocking_returns':hits,
      'nearest_measured_m':round(nearest,3) if nearest is not None else None,
      'swept_known_fraction':round(known_fraction,4),
      'max_unknown_run_deg':round(maxdeg,3),
      'max_unknown_path_width_m':round(maxwidth,4),
      'max_unknown_path_width_allowed_m':MAX_UNKNOWN_INTERSECTION_WIDTH_M,
      'largest_unknown_sectors':sectors[:5],
      'relevant_ray_count':used,'unknown_relevant_ray_count':missing,
      'steer_rad':round(float(steer_rad),4),'speed_mps':round(float(speed_mps),4),
      'path_lookahead_m':lookahead_travel_m,'body_margin_m':margin_m}
    if obstacle_count:
        return dict(details,ready=False,reason='MEASURED_OBSTACLE_IN_SWEPT_PATH')
    if known_fraction<min_known_fraction:
        return dict(details,ready=False,reason='SWEEP_INSUFFICIENT_MEASURED_COVERAGE')
    if maxwidth>MAX_UNKNOWN_INTERSECTION_WIDTH_M:
        return dict(details,ready=False,reason='SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE')
    if nearest is None:
        return dict(details,ready=False,reason='NO_MEASURED_FORWARD_RANGES')
    return dict(details,ready=True,reason='SWEEP_PRECONDITION_PASS_NOT_SAFETY_CERTIFIED')
