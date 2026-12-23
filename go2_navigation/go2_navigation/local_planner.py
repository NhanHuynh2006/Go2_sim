#!/usr/bin/env python3
"""Model Predictive Path Integral control: plan a trajectory, not a heading.

What this replaces, and why
---------------------------
The first version picked one heading per tick out of a fan of candidates and
drove at it. That is a reflex, not a plan. It cannot tell that a heading which
looks clear now runs into a wall a metre later, and it has no notion of getting
back to the route afterwards, so around an obstacle it wandered.

The obvious next step is trajectory rollout (ROS 1's base_local_planner, Nav2's
DWB): roll out a grid of constant-curvature arcs, score them, take the best.
That plans, but the winner jumps between discrete arcs from one cycle to the
next, and the robot feels every jump. Nav2's maintainers now recommend MPPI
over DWB for exactly this reason, and this is MPPI.

How it works
------------
Carry a nominal control sequence U over a two-second horizon. Each cycle:

1. draw K noisy variations of U;
2. roll all K out through the motion model at once, giving K trajectories;
3. cost each one against obstacles, the path it should be following, and the
   effort it spends;
4. weight the samples by exp(-(cost - best) / lambda) and take the weighted
   mean as the new U -- so the answer is a blend of every trajectory that
   worked, not a jump to whichever single one scored best;
5. execute U[0], shift U along by one, and start again.

Step 4 is what makes it smooth, and step 5 (warm starting from last cycle's
answer) is what keeps successive plans consistent.

Costs are all grid lookups. A local window is rasterised once per cycle into
two distance fields -- one to the nearest obstacle, one to the path -- so
scoring six thousand trajectory points costs two fancy-index operations rather
than six thousand searches.
"""

import math

import numpy as np
from scipy import ndimage

try:                                    # optional: the Go2 EDU carries an Orin
    import torch
    _TORCH = torch.cuda.is_available()
except Exception:                       # noqa: BLE001 - any import failure is fine
    torch = None
    _TORCH = False


def cuda_available():
    return _TORCH


class LocalWindow:
    """A square of the world around the robot, as two distance fields."""

    def __init__(self, half_size=4.0, res=0.10):
        self.half = half_size
        self.res = res
        # The distance transform measures to the centre of an occupied cell, so
        # a real obstacle can be up to half a cell diagonal nearer than the
        # field says. Consumers add this to the body radius before deciding a
        # pose is safe; without it the simulated robot passed obstacles at
        # 0.29 m with a 0.34 m body.
        self.raster_margin = 0.5 * res * math.sqrt(2.0)
        self.n = int(2 * half_size / res)
        self.origin = (0.0, 0.0)
        self.obstacle = np.full((self.n, self.n), half_size, float)
        self.path = np.full((self.n, self.n), half_size, float)

    def _cells(self, xs, ys):
        cols = np.floor((xs - self.origin[0]) / self.res).astype(int)
        rows = np.floor((ys - self.origin[1]) / self.res).astype(int)
        inside = (rows >= 0) & (rows < self.n) & (cols >= 0) & (cols < self.n)
        return rows, cols, inside

    def build(self, centre, obstacles, path_points):
        """obstacles and path_points are (N, 2) arrays in the same frame as centre."""
        self.origin = (centre[0] - self.half, centre[1] - self.half)

        occupied = np.zeros((self.n, self.n), bool)
        if len(obstacles):
            rows, cols, inside = self._cells(obstacles[:, 0], obstacles[:, 1])
            occupied[rows[inside], cols[inside]] = True
        self.obstacle = (ndimage.distance_transform_edt(~occupied) * self.res
                         if occupied.any() else
                         np.full((self.n, self.n), self.half))

        on_path = np.zeros((self.n, self.n), bool)
        if len(path_points):
            rows, cols, inside = self._cells(path_points[:, 0], path_points[:, 1])
            on_path[rows[inside], cols[inside]] = True
        # No path in the window means every cell is equally far from it, which
        # would make the path term meaningless; leave it flat and let the goal
        # term carry the plan instead.
        self.path = (ndimage.distance_transform_edt(~on_path) * self.res
                     if on_path.any() else
                     np.zeros((self.n, self.n)))

    def lookup(self, field, xs, ys, outside):
        rows, cols, inside = self._cells(xs, ys)
        out = np.full(xs.shape, outside, float)
        out[inside] = field[rows[inside], cols[inside]]
        return out

    def obstacle_at(self, xs, ys):
        return self.lookup(self.obstacle, xs, ys, self.half)

    def path_at(self, xs, ys):
        return self.lookup(self.path, xs, ys, self.half)


class MPPI:

    def __init__(self, horizon=2.0, dt=0.1, samples=320, temperature=0.25,
                 max_speed=0.45, max_turn=0.7, accel=0.8, ang_accel=3.0,
                 sigma_v=0.18, sigma_w=0.65, radius=0.34, keep_clear=0.55,
                 seed=0, device='auto'):
        # MPPI is embarrassingly parallel, so the Orin's GPU can run thousands
        # of rollouts per cycle. Measured, that buys nothing here: over 24
        # obstacle scenarios, 8192 samples and 320 samples reach the same place
        # in the same time with the same clearance (tools/tune_mppi.py). The
        # decision in a 1.6 m corridor is close to binary -- left, right, or it
        # does not fit -- and no amount of sampling changes the geometry. So
        # `samples` is left where the caller puts it; the GPU is used to keep
        # that work off the CPU, which the localiser wants, not to do more of
        # it. The branchy work (A*, Dijkstra, scan matching) stays on the CPU,
        # where branches are cheap and a GPU would be slower.
        self.use_gpu = _TORCH if device == 'auto' else (device == 'cuda' and _TORCH)
        if self.use_gpu:
            self.device = torch.device('cuda')
            self.generator = torch.Generator(device=self.device).manual_seed(seed)
        self.dt = dt
        self.steps = max(2, int(round(horizon / dt)))
        self.samples = samples
        self.temperature = temperature
        self.max_speed = max_speed
        self.max_turn = max_turn
        self.accel = accel
        self.ang_accel = ang_accel
        self.sigma = np.array([sigma_v, sigma_w])
        self.radius = radius              # m: body half-diagonal plus a margin
        self.keep_clear = keep_clear      # m beyond which extra room earns nothing
        self.rng = np.random.default_rng(seed)
        self.nominal = np.zeros((self.steps, 2))
        # Cost weights. Every per-step term is a *mean* over the horizon, not a
        # sum, so the weights mean the same thing whatever the horizon is -- and
        # so that deviating from the path for twenty steps is not twenty times
        # as expensive as deviating for one. Summing them made standing still
        # (cost ~11) cheaper than stepping 0.4 m aside to get past something
        # (cost ~48), and the controller dithered in front of obstacles instead
        # of going round.
        #
        # Reaching the goal has to outweigh hugging the path, or there is no
        # reason to leave the line. Obstacles outweigh both: a plan that hits
        # something is not a plan.
        self.weights = {'obstacle': 30.0, 'collision': 200.0, 'path': 4.0,
                        'goal': 8.0, 'turn': 0.5, 'slow': 2.0, 'reverse': 3.0}
        # Beyond this the path term stops growing. Without the cap, going two
        # metres round an obstacle costs twice what going one metre round it
        # does, so the optimiser preferred to sit still against the obstacle
        # rather than commit to a way past.
        self.path_saturation = 1.2

        if self.use_gpu:
            self.nominal_t = torch.zeros((self.steps, 2), device=self.device)

    def backend(self):
        return 'cuda' if self.use_gpu else 'cpu'

    def reset(self):
        self.nominal[:] = 0.0
        if self.use_gpu:
            self.nominal_t.zero_()

    # -- the motion model ----------------------------------------------------
    #
    # Both of these were written as a Python loop over the twenty horizon steps
    # first. On the CPU that was merely slow; on the Orin's GPU it was slower
    # than the CPU, because each iteration launched a handful of tiny CUDA
    # kernels over a few thousand elements and the launch overhead swamped the
    # arithmetic. Written as cumulative sums they are three or four kernels
    # total, and the GPU finally does what a GPU is for.
    def rollout(self, controls, pose):
        """(K, T, 2) controls -> (K, T) world x and y, by cumulative sum."""
        x, y, th = pose
        heading = th + np.cumsum(controls[:, :, 1], axis=1) * self.dt
        step = controls[:, :, 0] * self.dt
        xs = x + np.cumsum(step * np.cos(heading), axis=1)
        ys = y + np.cumsum(step * np.sin(heading), axis=1)
        return xs, ys

    def clamp(self, controls, v_now, w_now):
        """Speed, turn rate and acceleration limits, without stepping in time.

        The acceleration limit chains from one step to the next, which looks
        sequential. It is not: clamp the *differences* and cumulative-sum them
        back, and every sample obeys the limit exactly.
        """
        np.clip(controls[:, :, 0], -0.15, self.max_speed, out=controls[:, :, 0])
        np.clip(controls[:, :, 1], -self.max_turn, self.max_turn, out=controls[:, :, 1])
        for axis, now, rate in ((0, v_now, self.accel), (1, w_now, self.ang_accel)):
            limit = rate * self.dt
            u = controls[:, :, axis]
            first = now + np.clip(u[:, :1] - now, -limit, limit)
            rest = np.clip(np.diff(u, axis=1), -limit, limit)
            controls[:, :, axis] = np.concatenate(
                [first, first + np.cumsum(rest, axis=1)], axis=1)
        np.clip(controls[:, :, 0], -0.15, self.max_speed, out=controls[:, :, 0])
        np.clip(controls[:, :, 1], -self.max_turn, self.max_turn, out=controls[:, :, 1])
        return controls

    # -- one control cycle ---------------------------------------------------
    def step(self, pose, v_now, w_now, window, goal_xy):
        """Returns (v, w) to execute now, and the planned trajectory for display."""
        if self.use_gpu:
            return self.step_cuda(pose, v_now, w_now, window, goal_xy)
        noise = self.rng.normal(0.0, 1.0, (self.samples, self.steps, 2)) * self.sigma
        controls = self.clamp(self.nominal[None, :, :] + noise, v_now, w_now)
        xs, ys = self.rollout(controls, pose)

        n = float(self.steps)
        safe = self.radius + window.raster_margin
        room = window.obstacle_at(xs.ravel(), ys.ravel()).reshape(xs.shape)
        hit = room < safe
        obstacle_cost = (self.weights['collision'] * hit.mean(1)
                         + self.weights['obstacle']
                         * np.maximum(0.0, self.keep_clear - room).sum(1) / n)

        path_cost = self.weights['path'] * np.minimum(
            window.path_at(xs.ravel(), ys.ravel()).reshape(xs.shape),
            self.path_saturation).sum(1) / n

        goal_cost = self.weights['goal'] * np.hypot(xs[:, -1] - goal_xy[0],
                                                    ys[:, -1] - goal_xy[1])

        effort = (self.weights['turn'] * np.abs(controls[:, :, 1]).sum(1) / n
                  + self.weights['slow']
                  * (self.max_speed - controls[:, :, 0]).clip(0).sum(1) / n
                  + self.weights['reverse']
                  * (-controls[:, :, 0]).clip(0).sum(1) / n)

        cost = obstacle_cost + path_cost + goal_cost + effort

        best = float(cost.min())
        weights = np.exp(-(cost - best) / self.temperature)
        total = weights.sum()
        if not np.isfinite(total) or total <= 1e-12:
            # Every sample is hopeless: say so rather than returning a blend of
            # collisions. The caller decides whether to back off or re-plan.
            return None, None, best
        self.nominal = np.tensordot(weights / total, controls, axes=(0, 0))
        self.nominal = self.clamp(self.nominal[None], v_now, w_now)[0]

        chosen_x, chosen_y = self.rollout(self.nominal[None], pose)
        plan = np.column_stack([chosen_x[0], chosen_y[0]])

        # A plan whose own trajectory hits something is not usable either.
        if (window.obstacle_at(plan[:, 0], plan[:, 1]) < safe).any():
            return None, plan, best

        command = (float(self.nominal[0, 0]), float(self.nominal[0, 1]))
        self.nominal = np.roll(self.nominal, -1, axis=0)
        self.nominal[-1] = self.nominal[-2]
        return command, plan, best

    # -- the same cycle, on the Orin's GPU ------------------------------------
    def _clamp_t(self, controls, v_now, w_now):
        controls[:, :, 0].clamp_(-0.15, self.max_speed)
        controls[:, :, 1].clamp_(-self.max_turn, self.max_turn)
        for axis, now, rate in ((0, float(v_now), self.accel),
                                (1, float(w_now), self.ang_accel)):
            limit = rate * self.dt
            u = controls[:, :, axis]
            first = now + (u[:, :1] - now).clamp(-limit, limit)
            rest = torch.diff(u, dim=1).clamp(-limit, limit)
            controls[:, :, axis] = torch.cat(
                [first, first + torch.cumsum(rest, dim=1)], dim=1)
        controls[:, :, 0].clamp_(-0.15, self.max_speed)
        controls[:, :, 1].clamp_(-self.max_turn, self.max_turn)
        return controls

    def _rollout_t(self, controls, pose):
        x, y, th = pose
        heading = float(th) + torch.cumsum(controls[:, :, 1], dim=1) * self.dt
        step = controls[:, :, 0] * self.dt
        xs = float(x) + torch.cumsum(step * torch.cos(heading), dim=1)
        ys = float(y) + torch.cumsum(step * torch.sin(heading), dim=1)
        return xs, ys

    def _sample_t(self, field, xs, ys, origin, res, n, outside):
        cols = ((xs - origin[0]) / res).long()
        rows = ((ys - origin[1]) / res).long()
        inside = (rows >= 0) & (rows < n) & (cols >= 0) & (cols < n)
        flat = (rows.clamp(0, n - 1) * n + cols.clamp(0, n - 1)).reshape(-1)
        out = field.reshape(-1)[flat].reshape(xs.shape)
        return torch.where(inside, out, torch.full_like(out, outside))

    def step_cuda(self, pose, v_now, w_now, window, goal_xy):
        dev, n, res = self.device, window.n, window.res
        obstacle = torch.as_tensor(window.obstacle, dtype=torch.float32, device=dev)
        path_field = torch.as_tensor(window.path, dtype=torch.float32, device=dev)
        sigma = torch.as_tensor(self.sigma, dtype=torch.float32, device=dev)

        noise = torch.randn((self.samples, self.steps, 2), device=dev,
                            generator=self.generator) * sigma
        controls = self._clamp_t(self.nominal_t.unsqueeze(0) + noise, v_now, w_now)
        xs, ys = self._rollout_t(controls, pose)

        steps = float(self.steps)
        safe = self.radius + window.raster_margin
        room = self._sample_t(obstacle, xs, ys, window.origin, res, n, window.half)
        hit = (room < safe).float().mean(1)
        obstacle_cost = (self.weights['collision'] * hit
                         + self.weights['obstacle']
                         * (self.keep_clear - room).clamp(min=0.0).sum(1) / steps)
        path_cost = self.weights['path'] * self._sample_t(
            path_field, xs, ys, window.origin, res, n, window.half).clamp(
                max=self.path_saturation).sum(1) / steps
        goal_cost = self.weights['goal'] * torch.hypot(xs[:, -1] - float(goal_xy[0]),
                                                       ys[:, -1] - float(goal_xy[1]))
        effort = (self.weights['turn'] * controls[:, :, 1].abs().sum(1) / steps
                  + self.weights['slow']
                  * (self.max_speed - controls[:, :, 0]).clamp(min=0.0).sum(1) / steps
                  + self.weights['reverse']
                  * (-controls[:, :, 0]).clamp(min=0.0).sum(1) / steps)
        cost = obstacle_cost + path_cost + goal_cost + effort

        best = float(cost.min())
        weights = torch.exp(-(cost - best) / self.temperature)
        total = float(weights.sum())
        if not math.isfinite(total) or total <= 1e-12:
            return None, None, best
        self.nominal_t = self._clamp_t(
            (weights.view(-1, 1, 1) * controls).sum(0).div(total).unsqueeze(0),
            v_now, w_now)[0]

        cx, cy = self._rollout_t(self.nominal_t.unsqueeze(0), pose)
        plan = torch.stack([cx[0], cy[0]], dim=1)
        if bool((self._sample_t(obstacle, cx, cy, window.origin, res, n,
                                window.half) < safe).any()):
            return None, plan.cpu().numpy(), best

        command = (float(self.nominal_t[0, 0]), float(self.nominal_t[0, 1]))
        self.nominal_t = torch.roll(self.nominal_t, -1, dims=0)
        self.nominal_t[-1] = self.nominal_t[-2]
        self.nominal = self.nominal_t.cpu().numpy()
        return command, plan.cpu().numpy(), best


class RegulatedPurePursuit:
    """Track a path smoothly, slowing for bends and for anything close.

    Pure pursuit aims at a point a lookahead ahead on the path and follows the
    arc that reaches it. On its own it takes corners at full speed; the
    "regulated" part scales the speed down by the curvature of that arc and by
    how close the nearest obstacle is, which is what produces a continuous
    velocity profile instead of the accelerate-brake-accelerate the sampling
    planners fall into when their winner changes.

    Chosen as the primary tracker on the strength of Macenski et al.,
    "Regulated Pure Pursuit for Robot Path Tracking" (Autonomous Robots, 2023)
    and of a quadruped mine-navigation system that reached 100 % success over
    717 m at 0.38-0.48 m/s on CPU alone with exactly this controller. The route
    here is a planned path down mostly empty corridors, so tracking it well
    matters far more than re-deciding where to go sixty times a second; MPPI
    takes over only when something is actually in the way.
    """

    def __init__(self, max_speed=0.45, min_speed=0.12, max_turn=0.7,
                 lookahead_gain=1.6, lookahead_min=0.7, lookahead_max=1.8,
                 curvature_radius=0.9, proximity_scale=1.0, approach_distance=0.8,
                 rotate_above=0.9, radius=0.34, accel=0.8, ang_accel=3.0, dt=0.1,
                 check_horizon=2.5):
        self.max_speed = max_speed
        self.min_speed = min_speed
        self.max_turn = max_turn
        self.lookahead_gain = lookahead_gain
        self.lookahead_min = lookahead_min
        self.lookahead_max = lookahead_max
        self.curvature_radius = curvature_radius    # m: bends tighter than this slow it
        self.proximity_scale = proximity_scale
        self.approach_distance = approach_distance  # m: ease off at the very end
        self.rotate_above = rotate_above            # rad of error that turns in place
        self.radius = radius
        # Nav2 puts the acceleration limit in a separate velocity_smoother
        # node. There is none here, and without it the tracker stepped the
        # speed by a quarter of a metre per second in one cycle -- which the
        # Go2 plants a foot for. Slew here instead.
        self.accel = accel
        self.ang_accel = ang_accel
        self.dt = dt
        self.check_horizon = check_horizon          # s of arc tested for collisions
        self.v = 0.0
        self.w = 0.0

    def lookahead(self, speed):
        return min(self.lookahead_max,
                   max(self.lookahead_min, self.lookahead_gain * speed))

    def command(self, pose, speed, path, index, window, remaining):
        """(v, w, target_index, arc) for the current pose, or None if the path ends."""
        x, y, th = pose
        look = self.lookahead(speed)
        j, acc = index, 0.0
        while j < len(path) - 1 and acc < look:
            acc += float(np.hypot(*(path[j + 1] - path[j])))
            j += 1
        goal = path[j]

        c, s = math.cos(-th), math.sin(-th)
        dx, dy = goal[0] - x, goal[1] - y
        lx, ly = c * dx - s * dy, s * dx + c * dy
        dist2 = lx * lx + ly * ly
        if dist2 < 1e-6:
            return 0.0, 0.0, j, np.empty((0, 2))

        heading_error = math.atan2(ly, lx)
        if abs(heading_error) > self.rotate_above:
            # Pure pursuit cannot reach a point behind the robot: the arc to it
            # is a circle it would drive round forever. Turn on the spot first.
            turn = math.copysign(min(self.max_turn, 1.2 * abs(heading_error)),
                                 heading_error)
            return self.smooth(0.0, turn, j, np.empty((0, 2)))

        curvature = 2.0 * ly / dist2
        v = self.max_speed

        if abs(curvature) > 1e-6:                       # slow for the bend
            radius = 1.0 / abs(curvature)
            if radius < self.curvature_radius:
                v *= radius / self.curvature_radius

        room = window.obstacle_at(np.array([x]), np.array([y]))[0]
        if room < self.proximity_scale:                 # slow for what is close
            v *= max(0.0, room / self.proximity_scale)

        if remaining < self.approach_distance:          # ease into the end
            v *= max(0.0, remaining / self.approach_distance)
            v = min(v, self.max_speed)
        else:
            v = max(v, self.min_speed)

        v = min(v, self.max_speed)
        w = float(np.clip(v * curvature, -self.max_turn, self.max_turn))
        return self.smooth(v, w, j, None, pose)

    def smooth(self, v, w, target, arc, pose=None):
        """Apply the acceleration limits, then report the arc actually commanded."""
        dv = self.accel * self.dt
        dw = self.ang_accel * self.dt
        self.v += max(-dv, min(dv, v - self.v))
        self.w += max(-dw, min(dw, w - self.w))
        if arc is None:
            arc = self.arc(pose, self.v, self.w, horizon=self.check_horizon)
        return float(self.v), float(self.w), target, arc

    def reset(self):
        self.v = self.w = 0.0

    def arc(self, pose, v, w, horizon=2.5, dt=0.2):
        """Where this command takes the robot, for collision checking and display."""
        x, y, th = pose
        pts = []
        for _ in range(max(1, int(horizon / dt))):
            th += w * dt
            x += v * math.cos(th) * dt
            y += v * math.sin(th) * dt
            pts.append((x, y))
        return np.array(pts) if pts else np.empty((0, 2))

    def arc_is_clear(self, arc, window):
        if len(arc) == 0:
            return True
        safe = self.radius + window.raster_margin
        return bool((window.obstacle_at(arc[:, 0], arc[:, 1]) >= safe).all())


def clear_goal(near, here, window, min_ahead=2.5, max_ahead=4.0, room=0.65):
    """The first path point far enough ahead that is itself clear of obstacles.

    Aiming the avoidance at the tracker's carrot put the goal on the far side of
    -- or inside -- whatever blocked the path, and MPPI then waited in front of
    it: a person standing in the corridor stopped the tour for good. In the
    tools/eval/eval_controllers.py scenarios (with the Go2's response lag) this
    goal took the tiered controller from 6/7 to 7/7 and the standing-person case
    from stuck to 20.7 s.
    """
    d = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(near[here:], axis=0).T))])
    for i in range(len(d)):
        if d[i] < min_ahead:
            continue
        if d[i] > max_ahead:
            break
        x, y = near[here + i]
        if window.obstacle_at(np.array([x]), np.array([y]))[0] >= room:
            return near[here + i]
    return near[min(len(near) - 1, here + int(np.searchsorted(d, max_ahead)))]
