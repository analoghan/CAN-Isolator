# GW7 laser-engraving jig (xTool F1 Ultra)

Two printed parts. Built by `../scripts/laser_jig_gw7.py GW7` from the v55 housing in `../housing_pins_bolts/` (needs `trimesh manifold3d shapely lxml`).

| File | What |
|---|---|
| `GW7_laser_adapter_F1U.stl/.3mf` | Plate that screws to the bed. 191 × 111 × 8 mm, with two 5 mm locating pins |
| `GW7_laser_nest.stl/.3mf` | Holds two housings on their long sides. 166 × 64 × 26 mm. Drops onto the pins |
| `assembly_preview.stl`, `jig_views.png` | Both parts with two housings in place |

## Use
1. Screw the adapter to the bed with 2–4 M4 socket-head screws, using any of its 15 counterbored holes. They sit on the bed's 35 mm grid (5 × 3 positions around one bed hole). The plate is 3.5 mm thick under the heads; check how deep your bed's threads are before choosing screw length (M4 × 8 leaves 4.5 mm of thread in the bed).
2. Drop the nest onto the pins: round pin on the left, slot on the right.
3. **Pocket A** (lower floor): housing back side down. Fusion's **Front** faces of the ports face up.
   **Pocket B** (raised floor): housing front side down. Fusion's **Back** faces of the ports face up.
4. Both engraving faces sit **41.55 mm above the adapter top** (49.55 mm above the bed), so one focus covers both pockets. The tallest point is 68.3 mm above the bed.
5. To mark both sides of every housing, engrave the front of one housing and the back of another in each run, then move the first housing from A to B.

## Fit (checked in the model)
- 0.35 mm clearance on each side. Each housing seats without overlap and lifts straight out, with 0.5 mm heads allowed on the M3 screws.
- The nest sits on the pins with 0.25 mm clearance: a round pin and a slot, so it locates without over-constraining.
- Prints flat with no supports. The only overhangs are the two short bridges over the pin holes on the nest's underside.

## Not verified
- Nothing has been printed or run on the laser.
- The bed hole grid comes from third-party plates and a camera image of your bed, not an xTool drawing.
- Thread depth in the bed.
- Whether the laser's field reaches both pockets at full engrave quality. They are 64 mm across together.

The GW8 nest (`../../Gateway8/laser_jig/`) fits this same adapter.
