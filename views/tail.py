"""3D view: carbon tail boom, balsa stabilizer, fin, hinged elevator, rudder, and control horns."""
from cadbuildr.foundation import Assembly, show
from cadbuildr.fluids.models import size_layout

from glider import add_pod, add_tail, radio_layout

SECTION, SPAN, ROOT_CHORD, TAPER = "2412", 1000, 140, 0.6
LENGTH, WING_LE_X = 800, 150
POD_D, BOOM = 38.0, "8x6"
SERVO, RECEIVER, PACK = "SG90", "Archer R4", "4xAAA 2x2"
DESIGN_CL = 0.6

lay = size_layout(SPAN, ROOT_CHORD, TAPER, LENGTH, WING_LE_X, design_cl=DESIGN_CL)
radio = radio_layout(lay, POD_D, SERVO, RECEIVER, PACK)

empennage = Assembly()
pod = add_pod(empennage, lay, radio, SECTION, BOOM)
add_tail(empennage, pod, lay, BOOM)

show(empennage)
