"""A complete 1 m NACA 2412 RC glider, sized by the design rules.

A rudder-elevator hand-launch glider, built step by step:

1. size the airframe with Drela's design rules (``cadbuildr.fluids``
   ``size_layout``): tails from the tail-volume coefficients Vh / Vv,
   dihedral from the spiral parameter, balance point at a 10 % static margin
2. lay the radio out in the pod: 4.8 V NiMH pack in the nose, then a ply
   tray with the FrSky Archer R4 receiver and two SG90 servos
3. fibreglass pod with a clear canopy hatch, wing saddle and boom socket
4. tapered NACA 2412 foam wing with a carbon spar cap and two nylon bolts
5. 8 x 6 mm carbon tail boom, balsa stabilizer and fin with hinged elevator
   and rudder, nylon control horns
6. pushrods from the servo horns out of the tail cone to the control horns
7. the lead nose ballast that puts the CG on the balance point

The wing, tails, boom, horns and pushrods are ``cadbuildr.fluids`` blocks,
the servos, receiver and pack ``cadbuildr.robotics`` parts. The pod, the
layout and the assembly are this project's (``glider/``).

Set ``HATCH = False`` to see the radio inside the pod.

Run it with Play in CADbuildr Prototype, or ``python main.py``.
"""

from cadbuildr.foundation import Assembly, show
from cadbuildr.fluids.models import size_layout

from glider import (
    add_ballast,
    add_hatch,
    add_pod,
    add_pushrods,
    add_radio,
    add_tail,
    add_wing,
    flight_check,
    mass_budget,
    radio_layout,
)

SECTION, SPAN, ROOT_CHORD, TAPER = "2412", 1000, 140, 0.6
LENGTH, WING_LE_X = 800, 150  # nose to boom end, nose to wing root LE (mm)
POD_D, BOOM = 38.0, "8x6"
SERVO, RECEIVER, PACK = "SG90", "Archer R4", "4xAAA 2x2"
DESIGN_CL = 0.6  # the CL the glider trims at (sets the dihedral)
HATCH = True

lay = size_layout(SPAN, ROOT_CHORD, TAPER, LENGTH, WING_LE_X, design_cl=DESIGN_CL)
radio = radio_layout(lay, POD_D, SERVO, RECEIVER, PACK)

glider = Assembly()
pod = add_pod(glider, lay, radio, SECTION, BOOM)
wing, spar = add_wing(glider, pod, lay, SECTION, TAPER)
tail = add_tail(glider, pod, lay, BOOM)
gear = add_radio(glider, pod, radio)
add_pushrods(glider, pod, gear, tail)
items = mass_budget(lay, radio, pod, spar, tail, gear)
ballast_g = add_ballast(glider, pod, radio, items, lay.x_cg)
if HATCH:
    add_hatch(glider, pod, radio, BOOM)

mass_g = sum(m for _, m, _ in items)
print(
    f"aspect ratio {lay.planform.aspect_ratio:.1f}, dihedral {lay.dihedral:.1f} deg, "
    f"balance {lay.x_cg:.0f} mm from the nose with {ballast_g:.1f} g of lead, "
    f"all-up {mass_g:.0f} g"
)
for row in flight_check(lay, DESIGN_CL):
    print(f"  {row['rule']:<22} {row['value']:.3f} {'ok' if row['ok'] else 'FAIL'}")

show(glider)
