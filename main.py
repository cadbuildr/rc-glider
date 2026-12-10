"""A complete 1 m NACA 2412 RC glider, sized by the design rules.

``RCGlider`` sizes the airframe from Drela's design rules (tapered NACA 2412
wing, tails from the tail-volume coefficients Vh / Vv, dihedral from the
spiral parameter, balance point at a 10 % static margin) and builds the
flyable model:

- fibreglass pod with a clear canopy hatch
- 8 x 6 mm carbon tail boom
- spar-capped wing panels
- balsa stabilizer and fin with hinged elevator and rudder
- two SG90 servos with pushrods to nylon control horns
- a FrSky Archer R4 receiver and a 4.8 V NiMH pack
- the lead nose ballast that puts the CG on the balance point

Set ``hatch=False`` to see the radio inside the pod.

Run it with Play in CADbuildr Prototype, or ``python main.py``.
"""

from cadbuildr.foundation import show
from cadbuildr.fluids import RCGlider

glider = RCGlider(section="2412", span=1000, root_chord=140, length=800, hatch=True)

print(
    f"aspect ratio {glider.planform.aspect_ratio:.1f}, dihedral {glider.dihedral:.1f} deg, "
    f"balance {glider.x_cg:.0f} mm from the nose with {glider.ballast_g:.1f} g of lead, "
    f"all-up {glider.mass_g:.0f} g"
)
for row in glider.flight_check():
    print(f"  {row['rule']:<22} {row['value']:.3f} {'ok' if row['ok'] else 'FAIL'}")

show(glider)
