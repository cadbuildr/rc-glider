"""Where the radio goes: the pod is sized around the pack, tray and servos.

The pack sits as far forward as the nose lets it, the servo tray behind it
(receiver ahead of the two servos), and the pod ends 40 mm behind the wing
trailing edge. Everything must fit ahead of 60 % of the wing root chord.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from cadbuildr.fluids.models import PlaneLayout
from cadbuildr.robotics.rc import LEAD_BEND_EST, RC_RECEIVERS, RECEIVER_PACKS

from .pod import BOOM_SOCKET_EST, POD_WALL_EST, ServoTray, pod_radius

HATCH_START = 24.0


@dataclass
class RadioLayout:
    """Stations along the pod, mm from the nose."""

    servo: str
    receiver: str
    pack: str
    pod_length: float
    pod_radius: float
    pack_front: float
    battery_x: float
    battery_z: float
    tray_x: float
    tray: ServoTray
    hatch_end: float
    saddle_z: float


def radio_layout(
    lay: PlaneLayout, pod_d: float, servo: str, receiver: str, pack: str
) -> RadioLayout:
    """Place pack, tray and hatch; raise when the radio does not fit."""
    xw, cr = lay.wing_le_x, lay.planform.root_chord
    rp = float(pod_d) / 2.0
    Lp = xw + cr + 40.0
    if lay.length - Lp < 3 * BOOM_SOCKET_EST:
        raise ValueError("fuselage too short for the pod and a boom")
    pk, rx = RECEIVER_PACKS[pack], RC_RECEIVERS[receiver]
    pack_l = pk["cell_l"] + 0.6
    pack_h = pk["rows"] * pk["cell_d"] + 0.6
    pack_w = pk["cells"] // pk["rows"] * pk["cell_d"] + 0.6
    # the pack goes as far forward as the nose lets its section (and the
    # plug folded on top) clear the inner skin
    reach = max(
        math.hypot(pack_w / 2.0, pack_h / 2.0), math.hypot(3.8, pack_h / 2.0 + 4.0)
    )
    pack_front = 4.0 + 2 * LEAD_BEND_EST
    while pod_radius(pack_front, Lp, rp, 0.0) - POD_WALL_EST < reach + 0.5:
        pack_front += 0.5
        if pack_front > 0.3 * Lp:
            raise ValueError(f"the {pack} pack does not fit the pod: raise pod_d")
    battery_x = pack_front + pack_l / 2.0
    tray_x = battery_x + pack_l / 2.0 + 4.0
    tray = ServoTray(servo, 2, 2 * rp - 8.0, receiver_length=rx["body_l"] + 2.0)
    if tray_x + tray.length > xw + 0.6 * cr:
        raise ValueError("radio gear does not fit ahead of the wing: move the wing aft")
    return RadioLayout(
        servo=servo,
        receiver=receiver,
        pack=pack,
        pod_length=Lp,
        pod_radius=rp,
        pack_front=pack_front,
        battery_x=battery_x,
        battery_z=-pack_h / 2.0,
        tray_x=tray_x,
        tray=tray,
        hatch_end=min(tray_x + tray.length + 4.0, xw + 0.5 * cr),
        saddle_z=rp + 2.0,
    )
