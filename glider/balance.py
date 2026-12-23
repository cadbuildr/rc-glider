"""Mass budget, nose ballast and the flight check.

Every item is ``(name, mass_g, x)`` with x its CG from the nose. The
library's ``ballast_for_cg`` gives the lead that cancels the moment about
the balance point; the slug goes in the nose, ahead of the pack.
"""

from __future__ import annotations

from typing import Dict, List, Tuple

from cadbuildr.foundation import Assembly
from cadbuildr.fluids.models import PlaneLayout, aircraft, ballast_for_cg
from cadbuildr.fluids.models.rc_parts import FOAM_WING_AREAL_EST
from cadbuildr.robotics.rc import LEAD_BEND_EST, RC_RECEIVERS
from cadbuildr.robotics.servos import SERVOS

from .layout import RadioLayout
from .pod import BOOM_SOCKET_EST, POD_WALL_EST, GliderPod, NoseBallast, pod_radius

Item = Tuple[str, float, float]


def mass_budget(
    lay: PlaneLayout, radio: RadioLayout, pod: GliderPod, spar, tail, gear
) -> List[Item]:
    """Every item with its mass (g) and CG x (mm from the nose)."""
    geo, t, L, xw = lay.planform, lay.tail, lay.length, lay.wing_le_x
    tray, tray_x = gear.tray, radio.tray_x
    x_boom = pod.length - BOOM_SOCKET_EST
    mass_servo = SERVOS[radio.servo]["mass_g"]
    rx_l = RC_RECEIVERS[radio.receiver]["body_l"]
    return [
        ("pod shell", pod.mass_g, 0.55 * pod.length),
        ("wing (foam, film)", geo.area * FOAM_WING_AREAL_EST,
         xw + geo.x_mac_le + 0.4 * geo.mac_chord),
        ("spar cap", spar.mass_g, xw + 0.25 * geo.root_chord),
        ("boom", tail.boom.mass_g, x_boom + tail.boom.length / 2.0),
        ("stabiliser + elevator", tail.stab.mass_g + tail.elevator.mass_g,
         L - 0.6 * t.chord_h),
        ("fin + rudder", tail.fin.mass_g + tail.rudder.mass_g, L - 0.5 * t.chord_v),
        ("servo tray", tray.mass_g, tray_x + tray.length / 2.0),
        (f"receiver {radio.receiver}", gear.receiver.mass_g, tray_x + rx_l / 2.0 + 2.0),
        (f"pack {radio.pack}", gear.pack.mass_g, radio.battery_x),
    ] + [
        (f"servo {radio.servo} #{i + 1}", mass_servo, tray.pockets[i] + tray_x)
        for i in range(2)
    ]  # fmt: skip


def add_ballast(
    glider: Assembly, pod: GliderPod, radio: RadioLayout, items: List[Item], x_cg: float
) -> float:
    """Lead slug in the nose that puts the CG on ``x_cg``; appends it to
    ``items`` and returns its mass (0 when the glider is already nose-heavy)."""
    ballast = ballast_for_cg(items, x_cg, pod.nose_t + 6.0)
    if ballast <= 0.5:
        return 0.0
    # the slug fills the nose: as wide as the inner skin at the nose floor
    r_in = pod_radius(pod.nose_t, pod.length, pod.radius, 0.0) - POD_WALL_EST
    nb = NoseBallast(mass=round(ballast, 1), diameter=round(2 * r_in - 1.0, 1))
    if nb.length > radio.pack_front - 2 * LEAD_BEND_EST - pod.nose_t - 1.0:
        raise ValueError(
            f"{ballast:.0f} g of nose ballast does not fit: move the wing aft"
        )
    glider.connect(nb.interface("front"), pod.interface("ballast"))
    items.append(("nose ballast (lead)", ballast, pod.nose_t + nb.length / 2.0))
    return ballast


def flight_check(lay: PlaneLayout, design_cl: float) -> List[Dict]:
    """Drela's design rules with the CG on the balance point."""
    t = lay.tail
    return aircraft.check(
        lay.planform, lay.x_cg - lay.mac_le_x, t.sh, t.lh, t.sv, t.lv,
        lay.ar_h, lay.dihedral, design_cl,
    )  # fmt: skip
