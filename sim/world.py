"""2D world: obstacles (line segments and circles), maps, lidar raycasting and footprint clearance."""

import math

import numpy as np


def _cross(ax, ay, bx, by):
    return ax * by - ay * bx


class World:
    def __init__(self, name="empty", start=(0.0, 0.0, 0.0)):
        self.name = name
        self.start = start
        self.segments = np.zeros((0, 4))   # x1, y1, x2, y2
        self.circles = np.zeros((0, 3))    # cx, cy, r
        self.polygons = []                 # filled shapes, for drawing only
        self.walls = []                    # thin walls, for drawing only

    # ---------- construction ----------
    def add_wall(self, x1, y1, x2, y2):
        self.segments = np.vstack([self.segments, [x1, y1, x2, y2]])
        self.walls.append((x1, y1, x2, y2))

    def add_polygon(self, pts):
        pts = np.asarray(pts, dtype=float)
        segs = np.hstack([pts, np.roll(pts, -1, axis=0)])
        self.segments = np.vstack([self.segments, segs])
        self.polygons.append(pts)

    def add_box(self, cx, cy, w, h, angle_deg=0.0):
        a = math.radians(angle_deg)
        R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        local = np.array([[-w, -h], [w, -h], [w, h], [-w, h]]) / 2.0
        self.add_polygon(local @ R.T + [cx, cy])

    def add_circle(self, cx, cy, r):
        self.circles = np.vstack([self.circles, [cx, cy, r]])

    def remove_circle_near(self, x, y, max_dist=0.5):
        if not len(self.circles):
            return False
        d = np.hypot(self.circles[:, 0] - x, self.circles[:, 1] - y) - self.circles[:, 2]
        i = int(np.argmin(d))
        if d[i] > max_dist:
            return False
        self.circles = np.delete(self.circles, i, axis=0)
        return True

    def add_room(self, x0, y0, x1, y1):
        self.add_wall(x0, y0, x1, y0)
        self.add_wall(x1, y0, x1, y1)
        self.add_wall(x1, y1, x0, y1)
        self.add_wall(x0, y1, x0, y0)

    def bounds(self):
        pts = [self.segments[:, :2], self.segments[:, 2:]] if len(self.segments) else []
        if len(self.circles):
            c = self.circles
            pts += [c[:, :2] - c[:, 2:3], c[:, :2] + c[:, 2:3]]
        if not pts:
            return -5.0, -5.0, 5.0, 5.0
        p = np.vstack(pts)
        return p[:, 0].min(), p[:, 1].min(), p[:, 0].max(), p[:, 1].max()

    # ---------- sensing ----------
    def raycast(self, origin, angles, max_range):
        """Ranges along world-frame ray angles from origin; inf where nothing is hit within max_range."""
        ox, oy = origin
        dx, dy = np.cos(angles)[:, None], np.sin(angles)[:, None]
        best = np.full(len(angles), np.inf)

        if len(self.segments):
            s = self.segments
            px, py = s[:, 0][None, :], s[:, 1][None, :]
            ex, ey = (s[:, 2] - s[:, 0])[None, :], (s[:, 3] - s[:, 1])[None, :]
            denom = _cross(dx, dy, ex, ey)
            with np.errstate(divide="ignore", invalid="ignore"):
                t = _cross(px - ox, py - oy, ex, ey) / denom
                u = _cross(px - ox, py - oy, dx, dy) / denom
            valid = (np.abs(denom) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
            t = np.where(valid, t, np.inf)
            best = np.minimum(best, t.min(axis=1))

        if len(self.circles):
            c = self.circles
            fx, fy = ox - c[:, 0][None, :], oy - c[:, 1][None, :]
            b = dx * fx + dy * fy
            cc = fx * fx + fy * fy - (c[:, 2] ** 2)[None, :]
            disc = b * b - cc
            sq = np.sqrt(np.maximum(disc, 0.0))
            t = np.where(cc > 0, -b - sq, -b + sq)  # origin inside a circle: exit point
            t = np.where((disc >= 0) & (t > 0), t, np.inf)
            best = np.minimum(best, t.min(axis=1))

        best[best > max_range] = np.inf
        return best

    # ---------- geometry checks ----------
    def _to_body(self, pts, pos, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        d = pts - pos
        return np.stack([c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1]], axis=-1)

    @staticmethod
    def _point_rect_dist(p, hl, hw):
        dx = np.maximum(np.abs(p[..., 0]) - hl, 0.0)
        dy = np.maximum(np.abs(p[..., 1]) - hw, 0.0)
        return np.hypot(dx, dy)

    @staticmethod
    def _point_seg_dist(p, a, b):
        """p: (..., 2), a/b: (..., 2) broadcastable."""
        ab = b - a
        l2 = np.maximum((ab ** 2).sum(-1), 1e-12)
        t = np.clip(((p - a) * ab).sum(-1) / l2, 0.0, 1.0)
        proj = a + t[..., None] * ab
        return np.linalg.norm(p - proj, axis=-1)

    def clearance(self, pos, yaw, length, width, center_point=(0.0, 0.0)):
        """(footprint clearance, distance from center_point (base frame) to the closest obstacle).
        Clearance <= 0 means contact."""
        hl, hw = length / 2.0, width / 2.0
        clear, center = np.inf, np.inf
        cpt = np.asarray(center_point, dtype=float)

        if len(self.circles):
            cb = self._to_body(self.circles[:, :2], pos, yaw)
            r = self.circles[:, 2]
            clear = min(clear, float((self._point_rect_dist(cb, hl, hw) - r).min()))
            center = min(center, float((np.linalg.norm(cb - cpt, axis=1) - r).min()))

        if len(self.segments):
            a = self._to_body(self.segments[:, :2], pos, yaw)
            b = self._to_body(self.segments[:, 2:], pos, yaw)
            center = min(center, float(self._point_seg_dist(cpt, a, b).min()))

            corners = np.array([[hl, hw], [-hl, hw], [-hl, -hw], [hl, -hw]])
            d_end = np.minimum(self._point_rect_dist(a, hl, hw), self._point_rect_dist(b, hl, hw))
            d_corner = self._point_seg_dist(corners[None, :, :], a[:, None, :], b[:, None, :]).min(axis=1)
            d = np.minimum(d_end, d_corner)

            # segments crossing a rectangle edge
            ca, cb2 = corners, np.roll(corners, -1, axis=0)
            r_ = (b - a)[:, None, :]
            s_ = (cb2 - ca)[None, :, :]
            qp = ca[None, :, :] - a[:, None, :]
            den = _cross(r_[..., 0], r_[..., 1], s_[..., 0], s_[..., 1])
            with np.errstate(divide="ignore", invalid="ignore"):
                t = _cross(qp[..., 0], qp[..., 1], s_[..., 0], s_[..., 1]) / den
                u = _cross(qp[..., 0], qp[..., 1], r_[..., 0], r_[..., 1]) / den
            crosses = ((np.abs(den) > 1e-12) & (t >= 0) & (t <= 1) & (u >= 0) & (u <= 1)).any(axis=1)
            d = np.where(crosses, 0.0, d)
            clear = min(clear, float(d.min()))

        return clear, center


# ---------------------------------------------------------------- maps

def map_playground():
    w = World("playground", start=(-6.0, 0.0, 0.0))
    w.add_room(-8, -6, 8, 6)
    # pillars of various sizes, incl. a thin pole
    w.add_circle(-3.0, 0.4, 0.3)
    w.add_circle(-1.5, -1.6, 0.15)
    w.add_circle(-3.2, -3.5, 0.05)   # thin pole
    w.add_circle(-1.0, 2.5, 0.5)
    # boxes
    w.add_box(0.5, 0.0, 1.0, 1.0, 20)
    w.add_box(-4.5, 3.5, 2.0, 0.4, -30)
    # thin wall
    w.add_wall(2.0, -4.0, 2.0, -1.5)
    # concave U-trap opening towards -x
    w.add_wall(3.5, 1.0, 5.5, 1.0)
    w.add_wall(5.5, 1.0, 5.5, 3.5)
    w.add_wall(5.5, 3.5, 3.5, 3.5)
    # wall with a 1.6 m doorway
    w.add_wall(4.0, -6.0, 4.0, -3.3)
    w.add_wall(4.0, -1.7, 4.0, -0.5)
    return w


def map_corridor():
    w = World("corridor", start=(-7.0, 0.0, 0.0))
    # L-shaped corridor, 2.0 m wide
    w.add_wall(-8, -1, 3, -1)
    w.add_wall(-8, 1, 1, 1)
    w.add_wall(-8, -1, -8, 1)
    w.add_wall(3, -1, 3, 8)
    w.add_wall(1, 1, 1, 8)
    # 1.2 m door (passable with epsilon 0.45), 0.8 m door (not passable: < 2 * epsilon)
    w.add_wall(-4, -1, -4, -0.6)
    w.add_wall(-4, 0.6, -4, 1)
    w.add_wall(1, 4.5, 1.6, 4.5)
    w.add_wall(2.4, 4.5, 3, 4.5)
    # pillar in the corridor
    w.add_circle(-1.0, 0.45, 0.15)
    w.add_wall(1, 8, 3, 8)
    return w


def map_forest(seed=3):
    rng = np.random.default_rng(seed)
    w = World("forest", start=(-7.0, 0.0, 0.0))
    w.add_room(-8, -6, 8, 6)
    placed = []
    while len(placed) < 45:
        x, y = rng.uniform(-5.5, 7.5), rng.uniform(-5.5, 5.5)
        r = rng.choice([0.05, 0.1, 0.2, 0.3])
        if all(math.hypot(x - px, y - py) > r + pr + 1.0 for px, py, pr in placed):
            placed.append((x, y, r))
            w.add_circle(x, y, r)
    return w


def map_wall():
    w = World("wall", start=(-4.0, 0.0, 0.0))
    w.add_wall(0.0, -5.0, 0.0, 5.0)
    w.add_wall(-6.0, 3.0, -1.5, 3.0)
    return w


MAPS = {"playground": map_playground, "corridor": map_corridor, "forest": map_forest, "wall": map_wall}
MAP_KEYS = list(MAPS)
