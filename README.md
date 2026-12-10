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
stability, rudder authority) before it shows the model:

```python
glider = RCGlider(section="2412", span=1000, root_chord=140, length=800, hatch=True)
```

Set `hatch=False` to see the radio inside the pod, or change the section, span
and chord: the tails, dihedral and ballast resize to match.

## Built with

[`cadbuildr-fluids`](https://pypi.org/project/cadbuildr-fluids/) (airfoils, wing, glider),
[`cadbuildr-robotics`](https://pypi.org/project/cadbuildr-robotics/) (servos, horns, receiver, pack),
[`cadbuildr-stdlib`](https://pypi.org/project/cadbuildr-stdlib/) and
[`cadbuildr-foundation`](https://pypi.org/project/cadbuildr-foundation/).

MIT licensed.
