import math
from typing import Dict, List, Optional, Sequence, Tuple


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class APFController:
    """High-speed Predictive Omnidirectional APF with obstacle-aware heading alignment."""

    def __init__(
        self,
        k_att: float = 1.85,
        k_rep: float = 0.90,
        d_influence: float = 0.48,
        d_safe: float = 0.21,
        front_margin: float = 0.05,
        vortex_deg: float = 25.0,
        goal_tol: float = 0.10,
        max_vel: float = 0.42,
        max_wz: float = 0.85,
        kp_yaw: float = 1.05,
        cmd_alpha: float = 0.30,
        wz_alpha: float = 0.20,
        horizon_steps: int = 14,
        step_size: float = 0.065,
        lookahead_dist: float = 0.38,
        replan_interval: int = 3,
    ) -> None:
        self.k_att = float(k_att)
        self.k_rep = float(k_rep)
        self.d_influence = max(float(d_influence), 0.12)
        self.d_safe = _clamp(float(d_safe), 0.04, self.d_influence - 0.04)
        self.front_margin = max(float(front_margin), 0.0)
        self.vortex_rad = math.radians(float(vortex_deg))
        self.goal_tol = max(float(goal_tol), 0.02)
        self.max_vel = max(float(max_vel), 0.01)
        self.max_wz = max(float(max_wz), 0.01)
        self.kp_yaw = float(kp_yaw)
        self.cmd_alpha = _clamp(float(cmd_alpha), 0.05, 1.0)
        self.wz_alpha = _clamp(float(wz_alpha), 0.05, 1.0)

        self.horizon_steps = max(int(horizon_steps), 4)
        self.step_size = max(float(step_size), 0.02)
        self.lookahead_dist = max(float(lookahead_dist), 0.08)
        self.replan_interval = max(int(replan_interval), 1)

        self._f1_vx = self._f1_vy = self._f1_wz = 0.0
        self._f2_vx = self._f2_vy = self._f2_wz = 0.0

        self._locked_sign: Optional[float] = None
        self._cached_path: List[Tuple[float, float]] = []
        self._cached_min_obs: float = float("inf")
        self._tick_count: int = 0

    def reset(self) -> None:
        self._f1_vx = self._f1_vy = self._f1_wz = 0.0
        self._f2_vx = self._f2_vy = self._f2_wz = 0.0
        self._locked_sign = None
        self._cached_path = []
        self._cached_min_obs = float("inf")
        self._tick_count = 0

    def _smooth_cmd(
        self, target_vx: float, target_vy: float, target_wz: float
    ) -> Tuple[float, float, float]:
        a = self.cmd_alpha
        aw = self.wz_alpha

        self._f1_vx = (1.0 - a) * self._f1_vx + a * target_vx
        self._f1_vy = (1.0 - a) * self._f1_vy + a * target_vy
        self._f1_wz = (1.0 - aw) * self._f1_wz + aw * target_wz

        self._f2_vx = (1.0 - a) * self._f2_vx + a * self._f1_vx
        self._f2_vy = (1.0 - a) * self._f2_vy + a * self._f1_vy
        self._f2_wz = (1.0 - aw) * self._f2_wz + aw * self._f1_wz

        vx, vy, wz = self._f2_vx, self._f2_vy, self._f2_wz
        if math.hypot(vx, vy) < 1e-4 and abs(wz) < 1e-4:
            vx = vy = wz = 0.0
        return vx, vy, wz

    def _eval_force_dir(
        self,
        px: float,
        py: float,
        heading: float,
        goal_xy: Tuple[float, float],
        obstacles: Sequence[Tuple[float, float]],
    ) -> Tuple[float, float, float]:
        gx, gy = goal_xy
        dx = gx - px
        dy = gy - py
        dist_goal = math.hypot(dx, dy)
        if dist_goal < 1e-6:
            return 0.0, 0.0, float("inf")

        ux_goal = dx / dist_goal
        uy_goal = dy / dist_goal
        fwd_x = math.cos(heading)
        fwd_y = math.sin(heading)

        near_items = []
        min_obs_dist = float("inf")
        closest_u = (0.0, 0.0)

        for ox, oy in obstacles:
            to_rx = px - ox
            to_ry = py - oy
            dist_c = math.hypot(to_rx, to_ry)
            if dist_c < 1e-4:
                continue

            front_align = ((-to_rx) * fwd_x + (-to_ry) * fwd_y) / dist_c
            margin = self.front_margin * max(0.0, front_align)
            eff_dist = max(dist_c - margin, 0.02)

            if eff_dist >= self.d_influence:
                continue

            ux = to_rx / dist_c
            uy = to_ry / dist_c
            if eff_dist < min_obs_dist:
                min_obs_dist = eff_dist
                closest_u = (ux, uy)

            near_items.append((ux, uy, eff_dist, max(0.0, front_align)))

        if not near_items:
            self._locked_sign = None
            return ux_goal, uy_goal, float("inf")

        if self._locked_sign is None:
            cross = closest_u[0] * dy - closest_u[1] * dx
            self._locked_sign = 1.0 if cross >= 0.0 else -1.0

        phi = self._locked_sign * self.vortex_rad
        cp = math.cos(phi)
        sp = math.sin(phi)
        eff_inf = max(self.d_influence - self.d_safe, 0.05)

        sum_x = sum_y = 0.0
        peak_mag = 0.0
        peak_x = peak_y = 0.0

        for ux, uy, eff_d, front_align in near_items:
            denom = max(eff_d - self.d_safe, 0.025)
            mag = self.k_rep * ((1.0 / denom) - (1.0 / eff_inf))
            mag *= 1.0 + 0.40 * front_align
            mag = _clamp(mag, 0.0, 4.5)

            tx = cp * ux - sp * uy
            ty = sp * ux + cp * uy
            vx_i = mag * tx
            vy_i = mag * ty

            sum_x += vx_i
            sum_y += vy_i
            if mag > peak_mag:
                peak_mag = mag
                peak_x, peak_y = vx_i, vy_i

        n = float(len(near_items))
        rep_x = 0.65 * peak_x + 0.35 * (sum_x / n)
        rep_y = 0.65 * peak_y + 0.35 * (sum_y / n)

        rep_along_goal = rep_x * ux_goal + rep_y * uy_goal
        max_back = 0.65 * self.k_att
        if rep_along_goal < -max_back:
            excess = rep_along_goal + max_back
            rep_x -= excess * ux_goal
            rep_y -= excess * uy_goal

        att_scale = 0.55 if min_obs_dist < self.d_safe + 0.05 else 1.0
        fx = self.k_att * att_scale * ux_goal + rep_x
        fy = self.k_att * att_scale * uy_goal + rep_y

        f_norm = math.hypot(fx, fy)
        if f_norm < 1e-6:
            sign = self._locked_sign if self._locked_sign is not None else 1.0
            return -uy_goal * sign, ux_goal * sign, min_obs_dist
        return fx / f_norm, fy / f_norm, min_obs_dist

    def _rollout_predicted_path(
        self,
        robot_pose: Tuple[float, float, float],
        goal_xy: Tuple[float, float],
        obstacles: Sequence[Tuple[float, float]],
    ) -> Tuple[List[Tuple[float, float]], float]:
        px, py, heading = robot_pose
        gx, gy = goal_xy

        path: List[Tuple[float, float]] = [(px, py)]
        immediate_min_obs = float("inf")

        for step_idx in range(self.horizon_steps):
            rem_goal = math.hypot(gx - px, gy - py)
            if rem_goal <= self.goal_tol:
                path.append((gx, gy))
                break

            dir_x, dir_y, step_min_obs = self._eval_force_dir(
                px, py, heading, goal_xy, obstacles
            )
            if step_idx == 0:
                immediate_min_obs = step_min_obs

            step_len = min(self.step_size, rem_goal)
            px += dir_x * step_len
            py += dir_y * step_len
            path.append((px, py))

        return path, immediate_min_obs

    def compute(
        self,
        robot_pose: Tuple[float, float, float],
        goal_xy: Tuple[float, float],
        obstacles: Sequence[Tuple[float, float]],
        goal_yaw: Optional[float] = None,
    ) -> Dict[str, object]:
        rx, ry, ryaw = robot_pose
        gx, gy = goal_xy

        dx = gx - rx
        dy = gy - ry
        dist_goal = math.hypot(dx, dy)

        if dist_goal <= self.goal_tol:
            vx, vy, wz = self._smooth_cmd(0.0, 0.0, 0.0)
            return {
                "reached": True,
                "dist_goal": dist_goal,
                "min_obs_dist": float("inf"),
                "vx": vx,
                "vy": vy,
                "wz": wz,
            }

        if not self._cached_path or (self._tick_count % self.replan_interval == 0):
            self._cached_path, self._cached_min_obs = self._rollout_predicted_path(
                robot_pose, goal_xy, obstacles
            )
        self._tick_count += 1

        pred_path = self._cached_path
        min_obs_dist = self._cached_min_obs

        target_x, target_y = pred_path[-1]
        for wx, wy in pred_path[1:]:
            if math.hypot(wx - rx, wy - ry) >= self.lookahead_dist:
                target_x, target_y = wx, wy
                break

        to_tx = target_x - rx
        to_ty = target_y - ry
        to_t_norm = math.hypot(to_tx, to_ty)
        if to_t_norm < 1e-6:
            dir_x = dx / max(dist_goal, 1e-6)
            dir_y = dy / max(dist_goal, 1e-6)
        else:
            dir_x = to_tx / to_t_norm
            dir_y = to_ty / to_t_norm

        far_x, far_y = pred_path[-1]
        far_dx = far_x - rx
        far_dy = far_y - ry
        far_norm = math.hypot(far_dx, far_dy)

        if dist_goal < 0.20 and goal_yaw is not None:
            yaw_err = _normalize_angle(goal_yaw - ryaw)
            target_wz = (
                0.0
                if abs(yaw_err) < 0.06
                else _clamp(self.kp_yaw * yaw_err, -0.55 * self.max_wz, 0.55 * self.max_wz)
            )
        elif far_norm > 0.12:
            desired_yaw = math.atan2(far_dy, far_dx)
            heading_err = _normalize_angle(desired_yaw - ryaw)
            clearance_scale = _clamp(
                (min_obs_dist - self.d_safe) / max(self.d_influence - self.d_safe, 0.05),
                0.20,
                1.0,
            )
            target_wz = _clamp(
                self.kp_yaw * clearance_scale * heading_err,
                -self.max_wz,
                self.max_wz,
            )
        else:
            target_wz = 0.0

        fwd_x = math.cos(ryaw)
        fwd_y = math.sin(ryaw)
        body_x = fwd_x * dir_x + fwd_y * dir_y
        body_y = -fwd_y * dir_x + fwd_x * dir_y

        body_norm = math.hypot(body_x, body_y)
        if body_norm > 1e-6:
            body_x /= body_norm
            body_y /= body_norm

        goal_scale = _clamp(dist_goal / 0.35, 0.55, 1.0)
        obs_scale = 1.0
        if min_obs_dist < self.d_influence:
            span = max(self.d_influence - self.d_safe, 0.05)
            obs_scale = _clamp((min_obs_dist - self.d_safe + 0.05) / (span + 0.05), 0.60, 1.0)

        speed = self.max_vel * min(goal_scale, obs_scale)
        target_vx = speed * body_x
        target_vy = speed * body_y

        vx, vy, wz = self._smooth_cmd(target_vx, target_vy, target_wz)

        return {
            "reached": False,
            "dist_goal": dist_goal,
            "min_obs_dist": min_obs_dist,
            "vx": vx,
            "vy": vy,
            "wz": wz,
        }
