"""Build steps: each one adds a group of parts to the glider by ``connect``.

The wing, spar, boom, tails, horns and pushrods are ``cadbuildr.fluids``
blocks; the servos, horns, receiver and pack are ``cadbuildr.robotics``
parts; the pod, hatch and tray are this project's (``pod.py``).
"""

from __future__ import annotations

from types import SimpleNamespace

from cadbuildr.foundation import Assembly
from cadbuildr.fluids import WingPanel
from cadbuildr.fluids.models import (
    CARBON_TUBES,
    CarbonBoom,
    ControlHorn,
    Elevator,
    Fin,
    PlaneLayout,
    Pushrod,
    Rudder,
    SparCap,
    Stabilizer,
    outermost_hole,
    upper_surface_z,
    world_position,
)
from cadbuildr.fluids.models.rc_parts import (
    ELEVATOR_CHORD_EST,
    HINGE_GAP_EST,
    PUSHROD_SLEEVE_EST,
    RUDDER_CHORD_EST,
)
from cadbuildr.robotics.horns import ServoHorn
from cadbuildr.robotics.rc import RCReceiver, ReceiverPack
from cadbuildr.robotics.servos import SERVOS, HobbyServo
from cadbuildr.stdlib.fasteners import PanHeadScrew, connect_with_screw

from .layout import HATCH_START, RadioLayout
from .pod import BOOM_SOCKET_EST, GliderPod, PodHatch

FOAM_WHITE = "#f1efe7"
NYLON = "#f4f4f2"
SLEEVE = "#e8c547"
#: Servo-horn arm (hub to outer hole), mm: a cut-down cross horn that clears
#: the pod sides (stock SG90 arms are 15 mm).
HORN_ARM_EST = 7.0


def add_pod(
    glider: Assembly, lay: PlaneLayout, radio: RadioLayout, section: str, boom: str
) -> GliderPod:
    """The pod, grounded at the origin, with the wing saddle at the wing's
    aerodynamic centre and two hold-down bolt seats on the wing's top skin."""
    xw, cr = lay.wing_le_x, lay.planform.root_chord
    bolts = [
        (xw + f * cr, radio.saddle_z + upper_surface_z(section, f) * cr)
        for f in (0.12, 0.78)
    ]
    pod = GliderPod(
        radio.pod_length,
        2 * radio.pod_radius,
        CARBON_TUBES[boom][0],
        HATCH_START,
        radio.hatch_end,
        wing_ac_x=xw + lay.planform.x_ac,
        wing_le_x=xw,
        wing_chord=cr,
        saddle_z=radio.saddle_z,
        tray_x=radio.tray_x,
        tray_z=-2.0,
        battery_x=radio.battery_x,
        battery_z=radio.battery_z,
        bolts=bolts,
    )
    glider.ground(pod)
    return pod


def add_wing(
    glider: Assembly, pod: GliderPod, lay: PlaneLayout, section: str, taper: float
):
    """Foam wing (library ``WingPanel``) with its carbon ``SparCap`` on the
    saddle, held by two nylon M4 bolts. Returns ``(wing, spar)``."""
    kw = dict(
        section=section,
        span=lay.planform.span,
        root_chord=lay.planform.root_chord,
        taper=float(taper),
        dihedral=lay.dihedral,
    )
    wing = WingPanel(**kw)
    wing.paint(FOAM_WHITE)
    glider.connect(wing.interface("mount"), pod.interface("wing_saddle"))
    spar = SparCap(**kw)
    glider.connect(spar.interface("mount"), pod.interface("wing_saddle"))
    for k in (1, 2):
        b = PanHeadScrew("M4", 20, with_thread=False)
        b.paint(NYLON)
        connect_with_screw(glider, b, pod.anchor(f"wing_bolt_{k}"), drill=False)
    return wing, spar


def add_tail(glider: Assembly, pod: GliderPod, lay: PlaneLayout, boom: str):
    """Carbon boom in the pod's socket, tails with their trailing edges at
    the boom end, hinged elevator and rudder with control horns."""
    t, L = lay.tail, lay.length
    x_boom = pod.length - BOOM_SOCKET_EST
    tube = CarbonBoom(
        tube=boom,
        length=L - x_boom,
        tail_x=L - 0.75 * t.chord_h - x_boom,
        saddle_length=min(t.chord_h, 70.0),
    )
    glider.connect(tube.interface("front"), pod.interface("boom_socket"))
    fin_x = (L - 0.75 * t.chord_v) - (L - t.chord_h)  # from the stab LE
    stab = Stabilizer(span=t.span_h, chord=t.chord_h, fin_x=fin_x)
    glider.connect(stab.interface("mount"), tube.interface("tail_seat"))
    e_chord = t.chord_h * ELEVATOR_CHORD_EST - HINGE_GAP_EST
    elev = Elevator(span=t.span_h, chord=e_chord, horn_y=tube.od / 2.0 + 8.0)
    glider.connect(elev.interface("hinge"), stab.interface("elevator_hinge"))
    fin = Fin(height=t.height_v, chord=t.chord_v)
    glider.connect(fin.interface("mount"), stab.interface("fin_seat"))
    r_chord = t.chord_v * RUDDER_CHORD_EST - HINGE_GAP_EST
    rud = Rudder(height=t.height_v, chord=r_chord, horn_z=12.0)
    glider.connect(rud.interface("hinge"), fin.interface("rudder_hinge"))
    e_horn, r_horn = ControlHorn(), ControlHorn()
    glider.connect(e_horn.interface("base"), elev.interface("horn"))
    glider.connect(r_horn.interface("base"), rud.interface("horn"))
    return SimpleNamespace(
        boom=tube, stab=stab, elevator=elev, fin=fin, rudder=rud,
        elevator_horn=e_horn, rudder_horn=r_horn,
    )  # fmt: skip


def add_radio(glider: Assembly, pod: GliderPod, radio: RadioLayout):
    """Servo tray, receiver, pack and two servos with cut-down cross horns:
    servo 1 drives the rudder (arm 4, to -Y), servo 2 the elevator (arm 2)."""
    tray = radio.tray
    glider.connect(tray.interface("base"), pod.interface("tray"))
    rx = RCReceiver(radio.receiver)
    glider.connect(rx.interface("base"), tray.interface("receiver"))
    pack = ReceiverPack(radio.pack, folded=True)
    glider.connect(pack.interface("base"), pod.interface("battery_bay"))
    horns = []
    for k, arm in ((1, 4), (2, 2)):
        s = HobbyServo(radio.servo)
        glider.connect(s.interface("flange"), tray.interface(f"servo_{k}"))
        spline = SERVOS[radio.servo]["spline"]
        h = ServoHorn("cross", spline=spline, arm_length=HORN_ARM_EST)
        glider.connect(h.interface("spline"), s.interface("output"))
        horns.append((h, arm))
    return SimpleNamespace(tray=tray, receiver=rx, pack=pack, horns=horns)


def add_pushrods(glider: Assembly, pod: GliderPod, gear, tail) -> None:
    """Wire in a nylon sleeve from each servo horn out of the tail cone and
    along its side of the boom to the control horn's middle hole."""
    y_boom = tail.boom.od / 2.0 + PUSHROD_SLEEVE_EST / 2.0 + 0.2
    runs = ((gear.horns[0], tail.rudder_horn, -1.0),
            (gear.horns[1], tail.elevator_horn, 1.0))  # fmt: skip
    for (h, arm), ctl, side in runs:
        a = world_position(h, outermost_hole(h, arm))
        hole = world_position(ctl, "hole_2")
        p1 = (a[0] + 14.0, a[1], a[2])
        p2 = (pod.x_exit, side * (pod.r_exit - 0.5), 0.0)
        p3 = (pod.length + 12.0, side * y_boom, 0.0)
        p4 = (hole[0] - 40.0, side * y_boom, 0.0)
        glider.ground(Pushrod([a, p1, p2, p3, p4, hole], clevis=True))
        glider.ground(Pushrod([p2, p3, p4], diameter=PUSHROD_SLEEVE_EST, color=SLEEVE))


def add_hatch(glider: Assembly, pod: GliderPod, radio: RadioLayout, boom: str) -> None:
    """Clear canopy over the radio bay."""
    hp = PodHatch(
        radio.pod_length,
        2 * radio.pod_radius,
        CARBON_TUBES[boom][0],
        HATCH_START,
        radio.hatch_end,
    )
    glider.connect(hp.interface("seat"), pod.interface("hatch"))
