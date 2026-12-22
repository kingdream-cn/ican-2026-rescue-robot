"""ROS-free dynamic-target interception math (interface A, v1.3).

Pixel coordinates are the undistorted OpenCV frame: u grows right, v grows
down.  Timestamps are ROS clock seconds and must increase monotonically.

Steering sign convention (REP-103):
    error_u_px = u_target - u_hit
    error_u_px > 0  -> target is right of the impact point -> turn clockwise
                    -> publish angular.z < 0
    error_u_px < 0  -> target is left  of the impact point -> turn counter-clockwise
                    -> publish angular.z > 0
"""
from __future__ import annotations

import math
import numbers
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

AimError = Tuple[bool, float, str]
FireDecision = Tuple[bool, float, float, Dict[str, Any]]

_TIME_EPS = 1e-9


def _is_finite(value: Any) -> bool:
    return (not isinstance(value, bool)
            and isinstance(value, numbers.Real)
            and math.isfinite(float(value)))


def _finite_pair(point: Any) -> Optional[Tuple[float, float]]:
    try:
        u, v = point[0], point[1]
    except (TypeError, IndexError, KeyError):
        return None
    if not (_is_finite(u) and _is_finite(v)):
        return None
    return float(u), float(v)


def _parse_markers(all_markers: Iterable[Any]) -> List[Tuple[int, float, float]]:
    """Drop malformed / non-finite markers and de-duplicate repeated IDs."""
    markers: List[Tuple[int, float, float]] = []
    seen = set()
    if all_markers is None:
        return markers
    for item in all_markers:
        try:
            marker_id, u, v = item[0], item[1], item[2]
        except (TypeError, IndexError, KeyError):
            continue
        if (isinstance(marker_id, bool)
                or not isinstance(marker_id, numbers.Integral)
                or not (_is_finite(u) and _is_finite(v))):
            continue
        marker_id = int(marker_id)
        if marker_id in seen:
            continue
        seen.add(marker_id)
        markers.append((marker_id, float(u), float(v)))
    return markers


def _slope(times: Sequence[float], values: Sequence[float]) -> Optional[float]:
    """Least-squares slope; None when the time span or result is degenerate."""
    if len(times) < 2 or len(times) != len(values):
        return None
    t = np.asarray(times, dtype=float)
    y = np.asarray(values, dtype=float)
    if not (np.all(np.isfinite(t)) and np.all(np.isfinite(y))):
        return None
    t0 = t - float(np.mean(t))
    y0 = y - float(np.mean(y))
    denom = float(np.dot(t0, t0))
    if denom <= 1e-12:
        return None
    value = float(np.dot(t0, y0) / denom)
    return value if math.isfinite(value) else None


def angular_z_sign(error_u_px: float) -> int:
    """REP-103 steering sign: error_u_px > 0 (target right) -> angular.z < 0."""
    if not _is_finite(error_u_px):
        return 0
    if float(error_u_px) > 0.0:
        return -1
    if float(error_u_px) < 0.0:
        return 1
    return 0


def _fit_circle(points: np.ndarray) -> Optional[Tuple[float, float, float, float, float]]:
    """Algebraic least-squares circle fit.

    Returns (cx, cy, r, rms_residual, arc_span_px) or None.
    """
    if points.shape[0] < 3:
        return None
    x = points[:, 0]
    y = points[:, 1]
    if float(np.ptp(x)) < 1e-6 and float(np.ptp(y)) < 1e-6:
        return None
    matrix = np.column_stack((2.0 * x, 2.0 * y, np.ones_like(x)))
    rhs = x * x + y * y
    try:
        solution, *_ = np.linalg.lstsq(matrix, rhs, rcond=None)
    except np.linalg.LinAlgError:
        return None
    cx, cy, constant = (float(v) for v in solution)
    radicand = constant + cx * cx + cy * cy
    if not (math.isfinite(cx) and math.isfinite(cy) and math.isfinite(radicand)):
        return None
    if radicand <= 0.0:
        return None
    radius = math.sqrt(radicand)
    distances = np.hypot(x - cx, y - cy)
    rms = float(np.sqrt(np.mean((distances - radius) ** 2)))
    if not math.isfinite(rms):
        return None
    angles = np.sort(np.arctan2(y - cy, x - cx))
    gaps = np.diff(angles)
    wrap_gap = float(angles[0] + 2.0 * math.pi - angles[-1])
    max_gap = max(float(np.max(gaps)) if gaps.size else 0.0, wrap_gap)
    coverage = max(0.0, 2.0 * math.pi - max_gap)
    arc_span = coverage * radius
    return cx, cy, radius, rms, arc_span


class WheelInterceptor:
    """Point 2 rotating-target interceptor: multi-leaf circle fit + lead fire."""

    def __init__(
        self,
        *,
        radius_range: Tuple[float, float] = (12.0, 80.0),
        min_arc_px: float = 15.0,
        max_rms_px: float = 3.0,
        history_sec: float = 1.5,
        max_points: int = 300,
        min_target_samples: int = 6,
        omega_samples: int = 16,
    ) -> None:
        if not (0.0 < radius_range[0] <= radius_range[1]):
            raise ValueError('invalid radius range')
        if not (0.0 < min_arc_px and 0.0 < max_rms_px
                and 0.0 < history_sec and max_points >= 3
                and min_target_samples >= 2 and omega_samples >= 2):
            raise ValueError('invalid wheel interceptor parameters')
        self._radius_min, self._radius_max = float(radius_range[0]), float(radius_range[1])
        self._min_arc_px = float(min_arc_px)
        self._max_rms_px = float(max_rms_px)
        self._history_sec = float(history_sec)
        self._max_points = int(max_points)
        self._min_target_samples = int(min_target_samples)
        self._omega_samples = int(omega_samples)
        self.reset()

    def reset(self) -> None:
        self.target_id: Optional[int] = None
        self.last_frame_stamp: Optional[float] = None
        self.last_target_stamp: Optional[float] = None
        self.circle: Optional[Tuple[float, float, float]] = None
        self._points: List[Tuple[float, float, float]] = []
        self._target_obs: List[Tuple[float, float, float]] = []
        self._omega: Optional[float] = None
        self._theta_last_fit: Optional[float] = None

    def _prune(self, entries: List[Tuple[float, float, float]], stamp: float,
               limit: int) -> List[Tuple[float, float, float]]:
        cutoff = stamp - self._history_sec
        kept = [entry for entry in entries if entry[0] >= cutoff]
        if len(kept) > limit:
            kept = kept[-limit:]
        return kept

    def _refit_circle(self) -> None:
        if len(self._points) < 3:
            self.circle = None
            return
        points = np.asarray([(u, v) for _, u, v in self._points], dtype=float)
        fitted = _fit_circle(points)
        if fitted is None:
            self.circle = None
            return
        cx, cy, radius, rms, arc_span = fitted
        if (not (self._radius_min <= radius <= self._radius_max)
                or rms > self._max_rms_px
                or arc_span < self._min_arc_px):
            self.circle = None
            return
        self.circle = (cx, cy, radius)

    def _update_omega(self) -> None:
        self._omega = None
        self._theta_last_fit = None
        if self.circle is None or len(self._target_obs) < 2:
            return
        cx, cy, _ = self.circle
        recent = self._target_obs[-self._omega_samples:]
        times = [entry[0] for entry in recent]
        angles = np.unwrap(np.asarray(
            [math.atan2(entry[2] - cy, entry[1] - cx) for entry in recent],
            dtype=float))
        omega = _slope(times, angles)
        if omega is None:
            return
        t_rel = np.asarray(times, dtype=float) - times[-1]
        intercept = float(np.mean(angles - omega * t_rel))
        if not math.isfinite(intercept):
            return
        self._omega = omega
        self._theta_last_fit = intercept

    def add_frame(
        self,
        stamp_sec: float,
        all_markers: Sequence[Tuple[int, float, float]],
        target_id: int,
    ) -> None:
        if not _is_finite(stamp_sec) or isinstance(target_id, bool) \
                or not isinstance(target_id, numbers.Integral):
            self.reset()
            return
        stamp = float(stamp_sec)
        target_id = int(target_id)
        if self.last_frame_stamp is not None and stamp <= self.last_frame_stamp:
            # Duplicate or backwards clock: reject the frame and restart cleanly.
            self.reset()
            return

        if self.target_id is None:
            self.target_id = target_id
        elif target_id != self.target_id:
            # Target leaf changed: old angle history is meaningless.
            self._target_obs = []
            self.last_target_stamp = None
            self._omega = None
            self._theta_last_fit = None
            self.target_id = target_id

        self.last_frame_stamp = stamp
        markers = _parse_markers(all_markers)
        for _, u, v in markers:
            self._points.append((stamp, u, v))
        self._points = self._prune(self._points, stamp, self._max_points)
        self._refit_circle()

        target = next(((u, v) for marker_id, u, v in markers
                       if marker_id == self.target_id), None)
        if target is not None:
            self._target_obs.append((stamp, target[0], target[1]))
            self._target_obs = self._prune(
                self._target_obs, stamp, max(self._omega_samples * 2, self._min_target_samples))
            self.last_target_stamp = stamp
        self._update_omega()

    def get_aim_error_u(self, hit_point: Tuple[float, float]) -> AimError:
        point = _finite_pair(hit_point)
        if point is None:
            return False, 0.0, 'no_intersection'
        if self.circle is None:
            return False, 0.0, 'not_converged'
        cx, cy, radius = self.circle
        u_hit, v_hit = point
        dy = v_hit - cy
        if abs(dy) >= radius * 0.92:
            return False, 0.0, 'no_range'
        dx = math.sqrt(max(0.0, radius * radius - dy * dy))
        u_left, u_right = cx - dx, cx + dx
        u_target = u_left if abs(u_left - u_hit) <= abs(u_right - u_hit) else u_right
        return True, u_target - u_hit, 'ok'

    def evaluate(
        self,
        now_sec: float,
        hit_point: Tuple[float, float],
        fire_delay_sec: float,
        tol_px: Tuple[float, float] = (8.0, 8.0),
        max_stale_sec: float = 0.30,
    ) -> FireDecision:
        debug: Dict[str, Any] = {'reason': 'invalid'}
        if not _is_finite(now_sec):
            return False, 0.0, 0.0, debug
        now = float(now_sec)
        if ((self.last_frame_stamp is not None
             and now < self.last_frame_stamp - _TIME_EPS)
                or (self.last_target_stamp is not None
                    and now < self.last_target_stamp - _TIME_EPS)):
            self.reset()
            debug['reason'] = 'time_regression'
            return False, 0.0, 0.0, debug

        point = _finite_pair(hit_point)
        try:
            tol_u, tol_v = float(tol_px[0]), float(tol_px[1])
        except (TypeError, IndexError, ValueError):
            tol_u, tol_v = float('nan'), float('nan')
        if (point is None or not _is_finite(fire_delay_sec) or float(fire_delay_sec) < 0.0
                or not (_is_finite(tol_u) and _is_finite(tol_v)
                        and tol_u >= 0.0 and tol_v >= 0.0)
                or not _is_finite(max_stale_sec) or float(max_stale_sec) <= 0.0):
            return False, 0.0, 0.0, debug
        u_hit, v_hit = point
        fire_delay = float(fire_delay_sec)
        max_stale = float(max_stale_sec)

        if self.circle is None:
            debug['reason'] = 'not_converged'
            return False, 0.0, 0.0, debug
        if len(self._target_obs) < self._min_target_samples:
            debug['reason'] = 'insufficient_samples'
            return False, 0.0, 0.0, debug
        if self.last_target_stamp is None or self.last_frame_stamp is None:
            debug['reason'] = 'no_target'
            return False, 0.0, 0.0, debug
        if now - self.last_target_stamp > max_stale:
            debug['reason'] = 'stale_target'
            return False, 0.0, 0.0, debug
        if now - self.last_frame_stamp > max_stale:
            debug['reason'] = 'stale_frame'
            return False, 0.0, 0.0, debug
        if self._omega is None or self._theta_last_fit is None:
            debug['reason'] = 'no_omega'
            return False, 0.0, 0.0, debug
        if abs(self._omega) < 1e-6:
            debug['reason'] = 'no_motion'
            return False, 0.0, 0.0, debug

        cx, cy, radius = self.circle
        omega = self._omega
        lead = now - self.last_target_stamp + fire_delay
        theta_pred = self._theta_last_fit + omega * lead
        pred_u = cx + radius * math.cos(theta_pred)
        pred_v = cy + radius * math.sin(theta_pred)
        debug.update({
            'omega': omega,
            'samples': len(self._target_obs),
            'pred_u': pred_u,
            'pred_v': pred_v,
        })

        # Tangential velocity at the predicted point must approach the impact point.
        vx = -omega * radius * math.sin(theta_pred)
        vy = omega * radius * math.cos(theta_pred)
        approach = vx * (u_hit - pred_u) + vy * (v_hit - pred_v)
        debug['approach'] = approach
        # A prediction already sitting on the impact point has an ambiguous
        # approach sign under pixel noise; accept a small slack around it.
        slack = min(2.0, 0.5 * min(tol_u, tol_v))
        if approach < 0.0 and math.hypot(pred_u - u_hit, pred_v - v_hit) > slack:
            debug['reason'] = 'not_approaching'
            return False, pred_u, pred_v, debug
        if abs(pred_u - u_hit) > tol_u or abs(pred_v - v_hit) > tol_v:
            debug['reason'] = 'out_of_tolerance'
            return False, pred_u, pred_v, debug

        debug['reason'] = 'ok'
        return True, pred_u, pred_v, debug


class MovingInterceptor:
    """Point 3/4 moving-target interceptor: ID filter, reversal extrema, deadzone."""

    def __init__(
        self,
        *,
        min_speed_px_s: float = 8.0,
        history_sec: float = 1.2,
        max_samples: int = 24,
        reversal_retreat_px: float = 5.0,
    ) -> None:
        if not (_is_finite(min_speed_px_s) and float(min_speed_px_s) > 0.0
                and _is_finite(history_sec) and float(history_sec) > 0.0
                and isinstance(max_samples, int) and max_samples >= 4
                and _is_finite(reversal_retreat_px)
                and float(reversal_retreat_px) > 0.0):
            raise ValueError('invalid moving interceptor parameters')
        self.min_speed_px_s = float(min_speed_px_s)
        self._history_sec = float(history_sec)
        self._max_samples = max_samples
        self._reversal_retreat_px = float(reversal_retreat_px)
        self.reset()

    def reset(self) -> None:
        self.target_id: Optional[int] = None
        self.last_frame_stamp: Optional[float] = None
        self._reset_tracking()

    def _reset_tracking(self) -> None:
        self.last_target_stamp: Optional[float] = None
        self._buffer: List[Tuple[float, float, float]] = []
        self._segment: List[Tuple[float, float, float]] = []
        self._direction = 0
        self._turn_extreme: Optional[float] = None
        self._u_min: Optional[float] = None
        self._u_max: Optional[float] = None
        self._reversals = 0
        self._range_stable = False
        self._last_u: Optional[float] = None
        self._last_v: Optional[float] = None

    @staticmethod
    def _prune(entries: List[Tuple[float, float, float]], stamp: float,
               history_sec: float, limit: int) -> List[Tuple[float, float, float]]:
        cutoff = stamp - history_sec
        kept = [entry for entry in entries if entry[0] >= cutoff]
        if len(kept) > limit:
            kept = kept[-limit:]
        return kept

    def _prune_buffers(self, stamp: float) -> None:
        self._buffer = self._prune(
            self._buffer, stamp, self._history_sec, max(self._max_samples * 3, 30))
        self._segment = self._prune(
            self._segment, stamp, self._history_sec, self._max_samples)

    def _samples_after_extreme(self, high: bool) -> List[Tuple[float, float, float]]:
        if not self._buffer:
            return []
        values = [entry[1] for entry in self._buffer]
        extreme = max(values) if high else min(values)
        # Last occurrence avoids keeping the descending side of a plateau.
        index = max(i for i, value in enumerate(values) if value == extreme)
        return self._buffer[index + 1:]

    def _update_range_stable(self) -> None:
        if self._u_min is None or self._u_max is None:
            self._range_stable = False
            return
        self._range_stable = (self._reversals >= 1
                              and (self._u_max - self._u_min) >= 20.0)

    def add_frame(
        self,
        stamp_sec: float,
        all_markers: Sequence[Tuple[int, float, float]],
        target_id: int,
    ) -> None:
        if not _is_finite(stamp_sec) or isinstance(target_id, bool) \
                or not isinstance(target_id, numbers.Integral):
            self.reset()
            return
        stamp = float(stamp_sec)
        target_id = int(target_id)
        if self.last_frame_stamp is not None and stamp <= self.last_frame_stamp:
            self.reset()
            return

        if self.target_id is None:
            self.target_id = target_id
        elif target_id != self.target_id:
            self._reset_tracking()
            self.target_id = target_id

        self.last_frame_stamp = stamp
        markers = _parse_markers(all_markers)
        target = next(((u, v) for marker_id, u, v in markers
                       if marker_id == self.target_id), None)
        if target is None:
            return
        u, v = target

        # Long occlusion or a single-frame jump invalidates the motion model.
        if self.last_target_stamp is not None and stamp - self.last_target_stamp > 0.35:
            self._reset_tracking()
        elif self._last_u is not None and self._last_v is not None \
                and math.hypot(u - self._last_u, v - self._last_v) > 40.0:
            self._reset_tracking()

        if self._u_min is None:
            self._u_min = self._u_max = u
        else:
            self._u_min = min(self._u_min, u)
            self._u_max = max(self._u_max, u)

        self._buffer.append((stamp, u, v))
        self._prune_buffers(stamp)
        self.last_target_stamp = stamp
        self._last_u, self._last_v = u, v

        retreat = self._reversal_retreat_px
        if self._direction == 0:
            # Hysteresis from the tracked extremes avoids noise-only direction flips.
            if u - self._u_min >= retreat:
                self._direction = 1
                self._segment = self._samples_after_extreme(high=False)
                self._turn_extreme = self._u_max
            elif self._u_max - u >= retreat:
                self._direction = -1
                self._segment = self._samples_after_extreme(high=True)
                self._turn_extreme = self._u_min
            else:
                self._segment = []
        elif self._direction > 0:
            self._turn_extreme = max(self._turn_extreme if self._turn_extreme is not None else u, u)
            if u <= self._turn_extreme - retreat:
                self._reversals += 1
                self._direction = -1
                self._segment = self._samples_after_extreme(high=True)
                if self._segment:
                    self._turn_extreme = min(entry[1] for entry in self._segment)
                else:
                    self._turn_extreme = u
        else:
            self._turn_extreme = min(self._turn_extreme if self._turn_extreme is not None else u, u)
            if u >= self._turn_extreme + retreat:
                self._reversals += 1
                self._direction = 1
                self._segment = self._samples_after_extreme(high=False)
                if self._segment:
                    self._turn_extreme = max(entry[1] for entry in self._segment)
                else:
                    self._turn_extreme = u

        if not self._segment or self._segment[-1][0] != stamp:
            self._segment.append((stamp, u, v))
        self._prune_buffers(stamp)
        self._update_range_stable()

    def get_aim_error_u(self, hit_point: Tuple[float, float]) -> AimError:
        point = _finite_pair(hit_point)
        if point is None:
            return False, 0.0, 'no_range'
        if not self._range_stable or self._u_min is None or self._u_max is None:
            return False, 0.0, 'no_range'
        center = 0.5 * (self._u_min + self._u_max)
        return True, center - point[0], 'ok'

    def evaluate(
        self,
        now_sec: float,
        hit_point: Tuple[float, float],
        fire_delay_sec: float,
        tol_px: Tuple[float, float] = (8.0, 12.0),
        max_stale_sec: float = 0.30,
        deadzone_ratio: float = 0.15,
        min_speed_px_s: Optional[float] = None,
    ) -> FireDecision:
        debug: Dict[str, Any] = {'reason': 'invalid'}
        if not _is_finite(now_sec):
            return False, 0.0, 0.0, debug
        now = float(now_sec)
        if ((self.last_frame_stamp is not None
             and now < self.last_frame_stamp - _TIME_EPS)
                or (self.last_target_stamp is not None
                    and now < self.last_target_stamp - _TIME_EPS)):
            self.reset()
            debug['reason'] = 'time_regression'
            return False, 0.0, 0.0, debug

        point = _finite_pair(hit_point)
        try:
            tol_u, tol_v = float(tol_px[0]), float(tol_px[1])
        except (TypeError, IndexError, ValueError):
            tol_u, tol_v = float('nan'), float('nan')
        speed_floor = self.min_speed_px_s if min_speed_px_s is None else min_speed_px_s
        if (point is None or not _is_finite(fire_delay_sec) or float(fire_delay_sec) < 0.0
                or not (_is_finite(tol_u) and _is_finite(tol_v)
                        and tol_u >= 0.0 and tol_v >= 0.0)
                or not _is_finite(max_stale_sec) or float(max_stale_sec) <= 0.0
                or not _is_finite(deadzone_ratio) or not 0.0 <= float(deadzone_ratio) < 0.5
                or not _is_finite(speed_floor) or float(speed_floor) <= 0.0):
            return False, 0.0, 0.0, debug
        u_hit, v_hit = point
        fire_delay = float(fire_delay_sec)
        max_stale = float(max_stale_sec)
        deadzone = float(deadzone_ratio)
        speed_floor = float(speed_floor)

        if (not self._range_stable or self._u_min is None or self._u_max is None):
            debug['reason'] = 'no_range'
            return False, 0.0, 0.0, debug
        if self.last_target_stamp is None or self.last_frame_stamp is None:
            debug['reason'] = 'no_target'
            return False, 0.0, 0.0, debug
        if now - self.last_target_stamp > max_stale:
            debug['reason'] = 'stale_target'
            return False, 0.0, 0.0, debug
        if now - self.last_frame_stamp > max_stale:
            debug['reason'] = 'stale_frame'
            return False, 0.0, 0.0, debug
        if len(self._segment) < 4:
            debug['reason'] = 'insufficient_samples'
            return False, 0.0, 0.0, debug

        times = [entry[0] for entry in self._segment]
        us = [entry[1] for entry in self._segment]
        last_stamp, last_u, last_v = self._segment[-1]
        t_all = np.asarray(times, dtype=float) - last_stamp
        u_all = np.asarray(us, dtype=float)

        # Local linear fit for position/velocity.  A quadratic fit over the
        # same-direction segment supplies the acceleration needed to remove
        # the lag bias of the linear slope on curved (crank/sinusoidal) strokes.
        n_lin = min(13, len(self._segment))
        t_lin, u_lin = t_all[-n_lin:], u_all[-n_lin:]
        tbar = float(np.mean(t_lin))
        ubar = float(np.mean(u_lin))
        sxx = float(np.dot(t_lin - tbar, t_lin - tbar))
        if sxx <= 1e-12:
            debug['reason'] = 'low_speed'
            return False, 0.0, 0.0, debug
        slope = float(np.dot(t_lin - tbar, u_lin - ubar) / sxx)
        u_last_fit = float(ubar - slope * tbar)

        acceleration = 0.0
        n_quad = min(22, len(self._segment))
        if n_quad >= 6:
            try:
                quadratic = np.polyfit(t_all[-n_quad:], u_all[-n_quad:], 2)
            except (np.linalg.LinAlgError, ValueError):
                quadratic = None
            if quadratic is not None and math.isfinite(float(quadratic[0])):
                acceleration = 2.0 * float(quadratic[0])
        if not math.isfinite(acceleration):
            acceleration = 0.0
        acceleration = max(-2000.0, min(2000.0, acceleration))
        velocity = slope + acceleration * (0.0 - tbar)
        if not math.isfinite(velocity) or abs(velocity) <= speed_floor:
            debug['reason'] = 'low_speed'
            return False, 0.0, 0.0, debug
        if self._direction != 0 and velocity * self._direction <= 0.0:
            debug['reason'] = 'direction_mismatch'
            return False, 0.0, 0.0, debug

        lead = now - last_stamp + fire_delay
        pred_u = u_last_fit + velocity * lead
        recent_v = [entry[2] for entry in self._segment[-5:]]
        pred_v = float(np.median(np.asarray(recent_v, dtype=float)))
        debug.update({
            'vu': velocity,
            'acceleration': acceleration,
            'samples': len(self._segment),
            'pred_u': pred_u,
            'pred_v': pred_v,
            'u_min': self._u_min,
            'u_max': self._u_max,
            'reversals': self._reversals,
        })

        width = self._u_max - self._u_min
        if width <= 0.0:
            debug['reason'] = 'no_range'
            return False, pred_u, pred_v, debug
        low, high = self._u_min + deadzone * width, self._u_max - deadzone * width
        if pred_u <= low or pred_u >= high:
            debug['reason'] = 'deadzone'
            return False, pred_u, pred_v, debug
        if abs(pred_u - u_hit) > tol_u or abs(pred_v - v_hit) > tol_v:
            debug['reason'] = 'out_of_tolerance'
            return False, pred_u, pred_v, debug

        debug['reason'] = 'ok'
        return True, pred_u, pred_v, debug


__all__ = ['AimError', 'FireDecision', 'angular_z_sign',
           'WheelInterceptor', 'MovingInterceptor']
