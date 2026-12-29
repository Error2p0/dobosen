# Machine reference

Worked out from the wiring photos, `SysPara`, the last job (`G5.dat`) and the behaviour of the original program.

## Axes (card axis number, pulses per unit)

| Axis | Drive | Units | Pulses/unit | Home input | Home direction | Zero after switch |
|---|---|---|---|---|---|---|
| X 1 | strip feed 送料 | mm | 157.9525 | IN2 (not fitted) | - | - |
| Y 2 | bender 折弯 | deg | 166.6667 | IN8 | + | -70 |
| Z 3 | cutter up/down 升降 | mm | 36.2364 | IN14 | - | +1 |
| A 4 | cutter swing 摆刀 | deg | 27.7778 | IN20 | - | +34 |

Pulse + direction (card default). Speeds are units/min; acceleration = value x 10000 x 125 pulses/s2.
Switches are active low. Feed encoder on X: 106.3957 pulses/mm.

## Inputs and outputs

| Terminal | Meaning |
|---|---|
| OUT0 | cutter motor |
| OUT3 | clamp valve |
| OUT4 | bender in/out (single bender only) |
| OUT7 | on while the strip is pulled back |
| IN3 | clamp closed (low) |
| IN16 | remote start in the original program; deliberately unused here |
| IN18 / IN19 | feed / back buttons. Also the card's limit inputs of axis A, so those limits are switched off |

## Slot

Settle, correct X from the encoder, clamp, swing to 0 (or 180 for the back), motor on, then `PDNU`: swing P,
down, swing N, up. Motor off, swing back, release.

The strip stands upright. Z carries the cutter down across its width (178 mm). There is no motor for the cut depth: the
original supports one only when `进退刀控制` is 1, here it is 0, and the cabinet has four drives.

Swing = (corner angle - blade angle 61) / 2, limited to 14.5. In a corner P = +swing and N = -swing. At the start of
a piece both are -swing, at the end both +swing. Mode 1 or a negative limit (flat strip, group 1) means no swing.

## Bend

The bender sits 301 mm behind the cutter. For radius R: angle = table(R) x strength + backlash (16.2 or 13.2),
limited to 80. Left turns are positive. Strip and bender move together between the points of a curve. Below R17 the
bender taps: go to the angle, back off by 25, feed on. Radii above 550 count as straight.

The Y values in `G5.dat` are scrambled: each program start multiplies them with a random number. In the sample it is
0.21178. The true value is the bender angle in degrees.
