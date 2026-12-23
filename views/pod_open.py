"""3D view: fuselage pod with canopy hatch removed to show radio gear and nose ballast."""
from cadbuildr.foundation import Assembly, show
from cadbuildr.fluids.models import size_layout

from glider import (
    add_ballast,
    add_pod,
    add_radio,
    add_tail,
    add_wing,
    mass_budget,
    radio_layout,
)

SECTION, SPAN, ROOT_CHORD, TAPER = "2412", 1000, 140, 0.6
LENGTH, WING_LE_X = 800, 150
POD_D, BOOM = 38.0, "8x6"
SERVO, RECEIVER, PACK = "SG90", "Archer R4", "4xAAA 2x2"
DESIGN_CL = 0.6

lay = size_layout(SPAN, ROOT_CHORD, TAPER, LENGTH, WING_LE_X, design_cl=DESIGN_CL)
radio = radio_layout(lay, POD_D, SERVO, RECEIVER, PACK)

# Compute full airframe mass budget to size the nose ballast accurately,
# then build a pod-only assembly with hatch omitted.
ref = Assembly()
ref_pod = add_pod(ref, lay, radio, SECTION, BOOM)
_, ref_spar = add_wing(ref, ref_pod, lay, SECTION, TAPER)
ref_tail = add_tail(ref, ref_pod, lay, BOOM)
ref_gear = add_radio(ref, ref_pod, radio)
items = mass_budget(lay, radio, ref_pod, ref_spar, ref_tail, ref_gear)

# A layout holds its own tray part, which can sit in one assembly only.
radio = radio_layout(lay, POD_D, SERVO, RECEIVER, PACK)
pod_bay = Assembly()
pod = add_pod(pod_bay, lay, radio, SECTION, BOOM)
add_radio(pod_bay, pod, radio)
add_ballast(pod_bay, pod, radio, items, lay.x_cg)

show(pod_bay)
