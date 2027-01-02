"""Linear time-varying bicycle MPC in reference error coordinates."""
import math

import numpy as np
import osqp
from scipy import sparse

from ..vehicle.bicycle_model import ControlCommand, VehicleParams


class MPC:
    """One instance per vehicle. Inputs alternate acceleration and steering."""
    def __init__(self, params=VehicleParams(), *, horizon=12, dt=0.1, max_jerk=4.0):
        if (not isinstance(horizon, int) or horizon < 2 or
                not 0 < dt < math.inf or not 0 < max_jerk < math.inf):
            raise ValueError("Invalid MPC horizon, timestep or jerk")
        self.params = params
        self.dt = dt
        self.horizon = horizon
        self.max_jerk = max_jerk
        self.status = "idle"
        self.failures = 0
        self._accel = 0.0
        self._warm = None
        # D @ U starts with u0, followed by u1-u0, ..., uN-u(N-1).
        eye = np.eye(2*horizon)
        self._diff = eye - np.eye(2*horizon, k=-2)
        speed = dt * np.tril(np.ones((horizon, horizon)))
        self._constraints = sparse.csc_matrix(np.vstack(
            (eye, self._diff, np.kron(speed, [1., 0.]))))
        self._rate = np.tile([max_jerk, params.max_steer_rate], horizon) * dt
        self._q = np.tile([4., 4., 2., 8.], horizon)  # x, y, v, yaw
        self._q[-4:] *= 3
        self._r = np.tile([0.1, 1.0], horizon)
        self._rd = np.tile([0.4, 8.0], horizon)

    def _prediction(self, state, path, elapsed):
        """Stack e[k+1] = A[k] e[k] + B[k] (u[k] - u_ref[k])."""
        n, dt = self.horizon, self.dt
        times = elapsed + dt * np.arange(n+1)
        yaw = np.interp(times, path.t, np.unwrap(path.yaw))
        speed = np.interp(times, path.t, path.v)
        delta_yaw = state.yaw - yaw[0]
        x = np.interp(times, path.t, path.x)
        y = np.interp(times, path.t, path.y)
        error = np.array([state.x - x[0], state.y - y[0],
                          state.v - speed[0], math.remainder(delta_yaw, math.tau)])
        ref = np.empty(2*n)
        ref[::2] = np.diff(speed) / dt
        wheelbase = self.params.wheelbase
        curvature = np.interp(times[:-1] + dt/2, path.t, path.curvature)
        ref[1::2] = np.arctan(wheelbase * curvature)
        free = np.empty(4*n)
        gain = np.zeros((4*n, 2*n))
        sensitivity = np.zeros((4, 2*n))
        for i in range(n):
            # Midpoint integration. Retain the nominal prediction residual:
            # sampled spline positions and headings need not exactly satisfy the model.
            distance = dt * (speed[i] + speed[i+1]) / 2
            turn = distance * curvature[i]
            mid = yaw[i] + turn / 2
            c, s = math.cos(mid), math.sin(mid)
            slope = distance / (wheelbase * math.cos(ref[2*i+1])**2)
            dx = c - s * turn / 2
            dy = s + c * turn / 2
            a = np.eye(4)
            a[0, 2:] = (dt*dx, -distance*s)
            a[1, 2:] = (dt*dy, distance*c)
            a[3, 2] = dt * curvature[i]
            error = a @ error
            error[0] += x[i] + distance*c - x[i+1]
            error[1] += y[i] + distance*s - y[i+1]
            error[3] += yaw[i] + turn - yaw[i+1]
            sensitivity = a @ sensitivity
            half_dt2 = dt**2 / 2
            sensitivity[:, 2*i] = (half_dt2*dx, half_dt2*dy, dt, half_dt2*curvature[i])
            sensitivity[:, 2*i+1] = (-distance*s*slope/2, distance*c*slope/2, 0, slope)
            free[4*i:4*i+4] = error
            gain[4*i:4*i+4] = sensitivity
        return free, gain, ref

    def _optimize(self, state, path, elapsed, previous):
        p, n = self.params, self.horizon
        free, gain, ref = self._prediction(state, path, elapsed)
        # Condense state errors into a QP over absolute controls U.
        weighted = gain.T * self._q
        smooth = self._diff.T * self._rd
        h = weighted @ gain + np.diag(self._r) + smooth @ self._diff
        q = weighted @ (free - gain @ ref) - self._r * ref - smooth @ previous
        lo = np.r_[np.tile([-p.max_decel, -p.max_steer], n),
                   previous - self._rate, np.full(n, -state.v)]
        hi = np.r_[np.tile([p.max_accel, p.max_steer], n),
                   previous + self._rate, np.full(n, p.max_speed - state.v)]
        solver = osqp.OSQP()
        solver.setup(P=sparse.csc_matrix(np.triu(h)), q=q, A=self._constraints,
                     l=lo, u=hi, verbose=False, eps_abs=1e-5, eps_rel=1e-5)
        if self._warm is not None:
            solver.warm_start(x=self._warm)
        return solver.solve(raise_error=False)

    def solve(self, state, path, elapsed=0.0, *, applied_acceleration=None):
        """Return the first control. On failure request braking and hold steering."""
        p = self.params
        if applied_acceleration is not None:
            self._accel = applied_acceleration
        previous = np.zeros(2*self.horizon)
        previous[:2] = (self._accel, state.steering)
        self.status = "missing or expired trajectory"
        if path is not None and 0 <= elapsed and elapsed + self.horizon*self.dt <= path.t[-1]+1e-9:
            try:
                result = self._optimize(state, path, elapsed, previous)
                self.status = result.info.status
                if self.status == "solved" and np.isfinite(result.x).all():
                    self._warm = np.r_[result.x[2:], result.x[-2:]]
                    u = np.clip(result.x[:2], previous[:2] - self._rate[:2],
                                previous[:2] + self._rate[:2])
                    self._accel = float(np.clip(u[0], -p.max_decel, p.max_accel))
                    steer = float(np.clip(u[1], -p.max_steer, p.max_steer))
                    return ControlCommand(self._accel, steer)
            except (osqp.OSQPException, ValueError, FloatingPointError):
                self.status = "solver error"
        self.failures += 1
        self._warm = None
        self._accel = -p.max_decel
        return ControlCommand(self._accel, state.steering)
