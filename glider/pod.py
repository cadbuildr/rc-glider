"""This glider's fuselage pod and what sits inside it.

The pod is a lathe-turned fibreglass shell: a super-elliptic nose, a
parallel mid-section and a cosine tail cone down to the boom socket. A
clear canopy hatch, a lite-ply servo tray and a lead nose slug complete it.

Frame: nose at the origin, +X aft (flight is -X), span along Y, +Z up.
Densities and the wall thickness are estimates (``*_EST``).
"""

from __future__ import annotations

import math
from typing import List

from cadbuildr.foundation import (
    Axis,
    Circle,
    CustomClosedShape,
    Extrusion,
    Lathe,
    Line,
    Part,
    Point,
    Polygon,
    Sketch,
    Spline,
    make_anchor,
)
from cadbuildr.foundation.interfaces import PlaneFace
from cadbuildr.robotics.interfaces import ServoPocket
from cadbuildr.robotics.servos import SERVOS

#: Densities, g/mm^3. Lead is a physical constant; the rest are estimates.
LEAD_DENSITY = 11.34e-3
GLASS_DENSITY_EST = 1.9e-3
PLY_DENSITY_EST = 0.6e-3
#: Pod shell (fibreglass) wall, mm (estimate).
POD_WALL_EST = 0.6
#: Pod outline (shape choices): nose length and parallel section as
#: fractions of the pod length, nose super-ellipse exponent (2 = ellipse;
#: 2.5 is fuller, leaving room for ballast in the tip).
POD_NOSE_FRAC, POD_PARALLEL_FRAC, POD_NOSE_EXP = 0.22, 0.60, 2.5
#: Boom plugged into the pod over this length, mm (estimate).
BOOM_SOCKET_EST = 40.0

POD_RED = "#c8452f"
#: smoke-tinted clear canopy (PETG)
CANOPY, CANOPY_TRANSPARENCY = "#33424f", 0.7
PLY = "#c9a66b"
LEAD_GREY = "#7c8087"


# --------------------------------------------------------------------------- #
# sketch helpers
# --------------------------------------------------------------------------- #
def _poly(part: Part, plane, pts, z0, z1, cut=False) -> None:
    s = Sketch(plane)
    pts = [tuple(map(float, p)) for p in pts]
    part.add_operation(Extrusion(Polygon.from_points(s, pts), z0, z1, cut=cut))


def _box_xy(part, x0, x1, y0, y1, z0, z1, cut=False) -> None:
    _poly(part, part.xy(), [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], z0, z1, cut)


def _face(p: Part, name: str, pos, **kw) -> None:
    p.add_interface(
        PlaneFace(name=name), p.add_anchor(make_anchor(name, tuple(pos), **kw))
    )


ALONG_X = dict(z_axis=(1.0, 0.0, 0.0), x_axis=(0.0, 0.0, 1.0))


# --------------------------------------------------------------------------- #
# pod outline
# --------------------------------------------------------------------------- #
def pod_radius(x: float, length: float, r: float, r_end: float) -> float:
    """Outside radius at ``x``: super-elliptic nose tangent to the parallel
    section, then a cosine blend to the boom-socket radius (no kinks)."""
    xn, xt = POD_NOSE_FRAC * length, POD_PARALLEL_FRAC * length
    if x <= 0.0:
        return 0.0
    if x <= xn:
        u = 1.0 - x / xn
        return r * max(0.0, 1.0 - u**POD_NOSE_EXP) ** (1.0 / POD_NOSE_EXP)
    if x <= xt:
        return r
    u = min(1.0, (x - xt) / (length - xt))
    return r_end + (r - r_end) * 0.5 * (1.0 + math.cos(math.pi * u))


def _stations(x0: float, x1: float, n: int) -> List[float]:
    """Cosine-clustered stations (dense at both ends, where curvature is)."""
    return [
        x0 + (x1 - x0) * 0.5 * (1 - math.cos(math.pi * i / n)) for i in range(n + 1)
    ]


def _skin(s: Sketch, length, r, r_end, offset, x0, x1) -> List:
    """Outline ``offset`` inside the skin from ``x0`` to ``x1``: nose spline,
    straight parallel run, tail spline."""
    xn, xt = POD_NOSE_FRAC * length, POD_PARALLEL_FRAC * length

    def pt(x):
        rr = pod_radius(x, length, r, r_end) - offset
        return Point(s, x, max(0.3, rr) if offset > 0 else max(0.0, rr))

    out = []
    if x0 < xn:
        out.append(Spline(points=[pt(x) for x in _stations(x0, min(xn, x1), 10)]))
    a, b = max(x0, xn), min(x1, xt)
    if b > a:
        out.append(Line(pt(a), pt(b)))
    if x1 > xt:
        out.append(Spline(points=[pt(x) for x in _stations(max(xt, x0), x1, 8)]))
    return out


def _first(e) -> Point:
    return e.p1 if isinstance(e, Line) else e.points[0]


def _last(e) -> Point:
    return e.p2 if isinstance(e, Line) else e.points[-1]


def _reverse(elements: List) -> List:
    return [
        Line(e.p2, e.p1) if isinstance(e, Line) else Spline(points=e.points[::-1])
        for e in reversed(elements)
    ]


def _shell_x(part: Part, s: Sketch, outer: List, inner: List, close: List) -> None:
    """Lathe about X the band between an outer and an inner skin; ``close``
    runs from the inner skin's start back to the outer skin's start."""
    loop = outer + [Line(_last(outer[-1]), _last(inner[-1]))] + _reverse(inner) + close
    axis = Axis(Line(Point(s, 0, 0), Point(s, 1, 0)))
    part.add_operation(Lathe(CustomClosedShape(loop), axis))


# --------------------------------------------------------------------------- #
# parts
# --------------------------------------------------------------------------- #
class GliderPod(Part):
    """Hollow fibreglass pod along +X with a hatch opening, a wing saddle,
    the boom socket and two pushrod exits in the tail cone.

    Anchors (PlaneFace): ``wing_saddle`` (at the wing's aerodynamic centre),
    ``boom_socket`` and ``ballast`` (+Z aft), ``hatch``, ``tray``,
    ``battery_bay``; plain anchors ``wing_bolt_1/2`` (bolt heads).
    """

    def __init__(
        self,
        length,
        diameter,
        boom_od,
        hatch_start,
        hatch_end,
        wing_ac_x,
        wing_le_x,
        wing_chord,
        saddle_z,
        tray_x,
        tray_z,
        battery_x,
        battery_z,
        bolts,
    ):
        L, r, w = float(length), float(diameter) / 2.0, POD_WALL_EST
        r_end = float(boom_od) / 2.0 + w + 0.2
        nose_t = 4.0
        s = Sketch(self.xz())
        outer = _skin(s, L, r, r_end, 0.0, 0.0, L)
        inner = _skin(s, L, r, r_end, w, nose_t, L)
        floor = Point(s, nose_t, 0.0)
        _shell_x(
            self,
            s,
            outer,
            inner,
            [Line(_first(inner[0]), floor), Line(floor, _first(outer[0]))],
        )
        # hatch opening (the PodHatch fills it)
        z_cut = 0.3 * r
        hx0, hx1 = float(hatch_start), float(hatch_end)
        if not 0 < hx0 < hx1 < L:
            raise ValueError("the hatch must open between the nose and the pod end")
        hatch = [(hx0, z_cut), (hx1, z_cut), (hx1, r + 2), (hx0, r + 2)]
        _poly(self, self.xz(), hatch, -r - 2, r + 2, cut=True)
        # wing saddle: a fairing block from the pod top to the chord line
        x_le, zs = float(wing_le_x), float(saddle_z)
        _box_xy(
            self,
            x_le + 6.0,
            x_le + float(wing_chord) - 18.0,
            -13.0,
            13.0,
            r - 4.0,
            zs - 1.0,
        )
        # boom socket bore and the two pushrod exits in the tail cone
        bore = Circle(Point(Sketch(self.yz()), 0, 0), float(boom_od) / 2.0 + 0.1)
        self.add_operation(Extrusion(bore, L - BOOM_SOCKET_EST, L + 0.1, cut=True))
        x_exit = 0.72 * L
        r_exit = pod_radius(x_exit, L, r, r_end)
        for y in (-1, 1):
            hole = Circle(Point(Sketch(self.xy()), x_exit, y * (r_exit - w / 2.0)), 1.3)
            self.add_operation(Extrusion(hole, -1.5, 1.5, cut=True))
        _face(self, "wing_saddle", (float(wing_ac_x), 0.0, zs))
        _face(self, "hatch", (0.0, 0.0, 0.0))
        _face(self, "tray", (float(tray_x), 0.0, float(tray_z)))
        _face(self, "battery_bay", (float(battery_x), 0.0, float(battery_z)))
        _face(self, "boom_socket", (L - BOOM_SOCKET_EST, 0.0, 0.0), **ALONG_X)
        _face(self, "ballast", (nose_t, 0.0, 0.0), **ALONG_X)
        for k, (bx, bz) in enumerate(bolts, start=1):
            self.add_anchor(make_anchor(f"wing_bolt_{k}", (float(bx), 0.0, float(bz))))
        self.length, self.radius, self.wall, self.hatch_z = L, r, w, z_cut
        self.r_end, self.nose_t, self.x_exit, self.r_exit = (
            r_end,
            nose_t,
            x_exit,
            r_exit,
        )
        # shell mass: lateral area x wall
        area = sum(
            2 * math.pi * pod_radius(L * (i + 0.5) / 40, L, r, r_end) * L / 40
            for i in range(40)
        )
        self.mass_g = area * w * GLASS_DENSITY_EST
        self.paint(POD_RED)


class PodHatch(Part):
    """Clear canopy: the pod shell between ``hatch_start`` and ``hatch_end``
    above the cut line, in pod coordinates (``seat`` mates the pod's ``hatch``)."""

    def __init__(self, length, diameter, boom_od, hatch_start, hatch_end):
        L, r = float(length), float(diameter) / 2.0
        r_end = float(boom_od) / 2.0 + POD_WALL_EST + 0.2
        hx0, hx1 = float(hatch_start) + 0.3, float(hatch_end) - 0.3
        s = Sketch(self.xz())
        outer = _skin(s, L, r, r_end, 0.0, hx0, hx1)
        inner = _skin(s, L, r, r_end, 0.8, hx0, hx1)
        _shell_x(self, s, outer, inner, [Line(_first(inner[0]), _first(outer[0]))])
        z_cut = 0.3 * r + 0.3
        _box_xy(self, hx0 - 1, hx1 + 1, -r - 2, r + 2, -r - 2, z_cut, cut=True)
        _face(self, "seat", (0.0, 0.0, 0.0), z_down=True)
        self.paint(CANOPY, transparency=CANOPY_TRANSPARENCY)


class ServoTray(Part):
    """Lite-ply tray along +X: a flat ``receiver`` area at the front, then
    one cut-out per servo in tandem (``servo_<k>`` ServoPocket on the top
    face). ``base`` is the front edge of the underside (+Z down)."""

    def __init__(
        self, servo="SG90", servos=2, width=30.0, thickness=2.0, receiver_length=34.0
    ):
        sp = SERVOS[servo]
        t, W = float(thickness), float(width)
        pitch = sp["ear_span"] + 4.0
        x0 = float(receiver_length) + 2.0
        L = x0 + int(servos) * pitch + 2.0
        _box_xy(self, 0.0, L, -W / 2.0, W / 2.0, 0.0, t)
        self.pockets = []
        for k in range(int(servos)):
            xc = x0 + pitch * (k + 0.5)
            bl, bw = sp["body_l"] / 2.0, sp["body_w"] / 2.0  # 0.3 mm clearance
            x0c, x1c, y0c, y1c = xc - bl - 0.3, xc + bl + 0.3, -bw - 0.3, bw + 0.3
            _box_xy(self, x0c, x1c, y0c, y1c, -0.1, t + 0.1, cut=True)
            a = self.add_anchor(make_anchor(f"servo_{k + 1}", (xc, 0.0, t)))
            self.add_interface(ServoPocket(frame=sp["frame"]), a)
            self.pockets.append(xc)
        _face(self, "receiver", (float(receiver_length) / 2.0 + 1.0, 0.0, t))
        _face(self, "base", (0.0, 0.0, 0.0), z_down=True)
        self.length, self.mass_g = L, L * W * t * PLY_DENSITY_EST
        self.paint(PLY)


class NoseBallast(Part):
    """Lead slug of ``mass`` grams: a cylinder along +Z from ``front``
    (+Z down: sit it on the pod's ``ballast`` face)."""

    def __init__(self, mass=15.0, diameter=12.0):
        r = float(diameter) / 2.0
        h = float(mass) / (LEAD_DENSITY * math.pi * r * r)
        self.add_operation(Extrusion(Circle(Point(Sketch(self.xy()), 0, 0), r), 0.0, h))
        _face(self, "front", (0.0, 0.0, 0.0), z_down=True)
        self.length, self.mass_g = h, float(mass)
        self.paint(LEAD_GREY)
