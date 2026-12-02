"""Traseul: încărcarea punctelor, profilul de viteză și referința pe orizont.

Profilul de viteză e cel scris în Lab 5 / Lab 7 (curbură Menger, frânare înapoi, accelerare înainte),
mutat aici ca funcții ca să-l poată folosi orice nod.
"""
import numpy as np


def load_xy(path):
    """Primele două coloane (x, y) dintr-un CSV cu ',' și comentarii '#'."""
    return np.loadtxt(path, delimiter=',', comments='#', usecols=(0, 1))


def load_centerline(path):
    """Linia de mijloc cu lățimile pistei (format TUM): x, y, w_right, w_left, cu ',' și comentarii '#'."""
    data = np.loadtxt(path, delimiter=',', comments='#', usecols=(0, 1, 2, 3))
    return data[:, :2], data[:, 2], data[:, 3]


def compute_curvature(wp):
    p0 = np.roll(wp, 1, axis=0)
    p1 = wp
    p2 = np.roll(wp, -1, axis=0)

    a = np.linalg.norm(p1 - p0, axis=1)
    b = np.linalg.norm(p2 - p1, axis=1)
    c = np.linalg.norm(p0 - p2, axis=1)

    u = p1 - p0
    w = p2 - p0
    aria = 0.5 * (np.abs(u[:, 0] * w[:, 1] - u[:, 1] * w[:, 0]))

    return 4 * aria / (a * b * c + 1e-9)


def turn_speed(kappa, a_lat, vmin, vmax):
    v = np.sqrt(a_lat / (kappa + 1e-6))
    return np.clip(v, vmin, vmax)


def brake_profile(wp, v, a_brake):
    v = v.copy()
    N = len(v)
    for _ in range(2):
        for i in range(N - 1, -1, -1):
            j = (i + 1) % N
            d = np.linalg.norm(wp[j] - wp[i])
            v[i] = min(v[i], np.sqrt(v[j] * v[j] + 2 * a_brake * d))
    return v


def accel_profile(wp, v, a_acc):
    v = v.copy()
    N = len(v)
    for _ in range(2):
        for i in range(N):
            j = (i + 1) % N
            d = np.linalg.norm(wp[i] - wp[j])
            v[j] = min(v[j], np.sqrt(v[i] * v[i] + 2 * a_acc * d))
    return v


def speed_profile(wp, vmax, vmin, a_lat, a_brake, a_acc):
    kappa = compute_curvature(wp)
    return accel_profile(wp, brake_profile(wp, turn_speed(kappa, a_lat, vmin, vmax), a_brake), a_acc)


class Track:
    """Traseu închis, parametrizat după lungimea de arc s."""

    def __init__(self, xy, v, w_right=None, w_left=None):
        self.xy = xy
        self.v = v
        self.w_right = w_right
        self.w_left = w_left
        seg = np.linalg.norm(np.roll(xy, -1, axis=0) - xy, axis=1)
        self.s = np.concatenate(([0.0], np.cumsum(seg)))  # s[i] = distanța până la punctul i; s[N] = lungimea
        self.length = self.s[-1]
        d = np.roll(xy, -1, axis=0) - xy
        self.yaw = np.arctan2(d[:, 1], d[:, 0])

    def project(self, x, y):
        """Lungimea de arc s a celui mai apropiat punct de pe traseu (proiecție pe segment)."""
        nxt = np.roll(self.xy, -1, axis=0)
        d = nxt - self.xy
        t = np.einsum('ij,ij->i', np.array([x, y]) - self.xy, d) / np.einsum('ij,ij->i', d, d)
        t = np.clip(t, 0.0, 1.0)
        proj = self.xy + t[:, None] * d
        i = int(np.argmin(np.sum((proj - [x, y]) ** 2, axis=1)))
        return self.s[i] + t[i] * (self.s[i + 1] - self.s[i])

    def at(self, s):
        """Poziția, orientarea și viteza din profil la lungimea de arc s (cu buclare)."""
        s = np.mod(s, self.length)
        i = np.clip(np.searchsorted(self.s, s, side='right') - 1, 0, len(self.xy) - 1)
        j = (i + 1) % len(self.xy)
        t = (s - self.s[i]) / (self.s[i + 1] - self.s[i])
        xy = (1 - t)[..., None] * self.xy[i] + t[..., None] * self.xy[j]
        v = (1 - t) * self.v[i] + t * self.v[j]
        return xy, self.yaw[i], v

    def widths(self, s):
        """Lățimea pistei la dreapta și la stânga liniei de mijloc, la lungimea de arc s."""
        s = np.mod(s, self.length)
        i = np.clip(np.searchsorted(self.s, s, side='right') - 1, 0, len(self.xy) - 1)
        return self.w_right[i], self.w_left[i]

    def reference(self, x, y, psi, v_now, N, dt, a_acc, v_min=1.0):
        """Referința pe orizont, N+1 puncte: X, Y, psi, v.

        Pozițiile se întind cu o viteză pe care mașina o poate atinge (pornind de la cea actuală și
        accelerând cel mult cu a_acc), ca la start să nu fie puse prea departe (problema din Lab 7).
        Orientarea e desfăcută (unwrap) în jurul lui psi, ca să nu sară cu 2π.
        """
        s = self.project(x, y)
        ss = np.empty(N + 1)
        vs = np.empty(N + 1)
        v_reach = max(v_now, v_min)
        ss[0] = s
        for k in range(N + 1):
            _, _, v_prof = self.at(ss[k])
            vs[k] = min(v_prof, v_reach)
            if k < N:
                ss[k + 1] = ss[k] + vs[k] * dt
                v_reach = vs[k] + a_acc * dt
        xy, yaw, _ = self.at(ss)
        yaw = psi + np.arctan2(np.sin(yaw - psi), np.cos(yaw - psi))
        yaw = np.unwrap(yaw)
        return xy[:, 0], xy[:, 1], yaw, vs
