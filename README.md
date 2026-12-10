# 1 m RC glider

A complete, flyable 1 m glider with a NACA 2412 wing, sized by the design rules
and built as parametric CADbuildr code. The tails come from tail-volume
coefficients, the dihedral from the spiral-stability parameter, and the nose
ballast puts the balance point at a 10 % static margin.

![The complete glider](images/iso.png)

[Open in CADbuildr](https://hub.cadbuildr.com/prototype?repo=cadbuildr/rc-glider@main) ·
[Project on the Hub](https://hub.cadbuildr.com/projects/cadbuildr/rc-glider)

## What's in it

| Part | Detail |
|---|---|
| Wing | 1000 mm span, NACA 2412, tapered from a 140 mm root, spar caps, dihedral joint |
| Pod | Fibreglass pod with a clear canopy hatch |
| Boom | 8 x 6 mm carbon tube |
| Tails | Balsa stabilizer and fin with hinged elevator and rudder, sized from Vh 0.45 and Vv 0.035 |
| Servos | 2x SG90 with pushrods to nylon control horns |
| Radio | FrSky Archer R4 receiver, 4.8 V 4xAAA NiMH pack |
| Ballast | Lead nose weight, computed to put the CG on the balance point |

![Top view](images/top.png)

## Run it

Open the project in CADbuildr Prototype and press Play, or locally:

```bash
pip install -e .
python main.py
```

`main.py` prints the sizing and the flight check (tail volumes, spiral
stability, rudder authority) before it shows the model. Its constants at the
top are the design inputs:

```python
SECTION, SPAN, ROOT_CHORD, TAPER = "2412", 1000, 140, 0.6
LENGTH, WING_LE_X = 800, 150
HATCH = True
```

Set `HATCH = False` to see the radio inside the pod, or change the section,
span and chord: the tails, dihedral and ballast resize to match.

## How it's built

The glider is assembled in this repo. The libraries supply the blocks and the
design rules; this project decides the pod, where the radio goes and how the
pieces fit together.

- `main.py` builds it step by step: size, lay out the radio, pod, wing,
  tail, radio, pushrods, ballast, hatch.
- `glider/layout.py` places the pack as far forward as the nose allows,
  then the servo tray, and sizes the pod and the hatch around them.
- `glider/pod.py` is this glider's fibreglass pod (lathe-turned shell, wing
  saddle, boom socket, pushrod exits), its canopy hatch, the ply servo tray
  and the lead nose slug.
- `glider/assemble.py` connects the wing, boom, tails, horns, servos,
  receiver and pack, and routes the pushrods along the boom.
- `glider/balance.py` lists every item's mass and position, adds the lead
  that puts the CG on the balance point, and runs the flight check.

Design-rule functions it uses (`cadbuildr-fluids`, Drela's MIT 16.01 rules):
`size_layout`, which chains `neutral_point`, `cg_for_static_margin`,
`horizontal_tail_area` / `vertical_tail_area` (via `Tail.from_volume`) and
`dihedral_for_spiral`; `ballast_for_cg` for the nose lead; `aircraft.check`
for the flight check.

Library blocks it uses:

| Block | Library |
|---|---|
| `WingPanel`, `SparCap`, `CarbonBoom`, `Stabilizer`, `Elevator`, `Fin`, `Rudder`, `ControlHorn`, `Pushrod`, `upper_surface_z`, `world_position`, `outermost_hole` | `cadbuildr-fluids` |
| `HobbyServo` (SG90), `ServoHorn`, `RCReceiver` (Archer R4), `ReceiverPack` (4xAAA NiMH) | `cadbuildr-robotics` |
| `PanHeadScrew` (M4 wing bolts) | `cadbuildr-stdlib` |

## Built with

[`cadbuildr-fluids`](https://pypi.org/project/cadbuildr-fluids/) (wing, tails, boom, horns, pushrods, design rules),
[`cadbuildr-robotics`](https://pypi.org/project/cadbuildr-robotics/) (servos, horns, receiver, pack),
[`cadbuildr-stdlib`](https://pypi.org/project/cadbuildr-stdlib/) and
[`cadbuildr-foundation`](https://pypi.org/project/cadbuildr-foundation/).

MIT licensed.
