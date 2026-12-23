"""3D view: 1 m NACA 2412 tapered foam wing panel with carbon spar cap."""
from cadbuildr.foundation import Assembly, show
from cadbuildr.fluids import WingPanel
from cadbuildr.fluids.models import SparCap, size_layout

SECTION, SPAN, ROOT_CHORD, TAPER = "2412", 1000, 140, 0.6
LENGTH, WING_LE_X = 800, 150
DESIGN_CL = 0.6

lay = size_layout(SPAN, ROOT_CHORD, TAPER, LENGTH, WING_LE_X, design_cl=DESIGN_CL)
kw = dict(
    section=SECTION,
    span=lay.planform.span,
    root_chord=lay.planform.root_chord,
    taper=float(TAPER),
    dihedral=lay.dihedral,
)

wing_assy = Assembly()
wing = WingPanel(**kw)
wing.paint("#f1efe7")
wing_assy.ground(wing)
spar = SparCap(**kw)
# Same planform, same frame: the cap sits in place on the wing, as in main.py.
wing_assy.add_component(spar)

show(wing_assy)
