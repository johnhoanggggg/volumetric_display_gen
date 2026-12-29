# Aligning a Real Projector to a Real Etched Block

The physical cloud in the glass never sits exactly where Blender put it. The shop centres the model by its own rules, the etching machine has its own tolerances, and the block is only nominally 50 × 50 × 80 mm. The physical projector never sits exactly where the Blender camera is either. Each of these errors is small, but at a typical distance **1 mm equals about 14–17 projector pixels**, while `volemetric_display_gen.py` puts one point every 5 px. Nudging the projector cannot fix a 6-DOF error by eye.

This workflow etches **fiducials into every block**, measures which projector pixel *actually* lights each one, solves where the projector really is relative to the etched cloud, and **renders the image for that measured pose**. The projector only has to be roughly placed and then held still.

## 1. Simulated result

The simulation (`volemetric_display_gen.py`, 50 × 50 × 80 mm block, projector 110 mm away) used realistic physical errors:

* the shop etched the cloud 0.7 / −0.5 / 0.8 mm off and rotated 0.3°
* the projector stand is off by a few mm and 0.2–0.3°
* the glass is K9 (n = 1.517), not the 1.50 the scripts assume

The fiducials then light up as far as **19 px** from their design pixels. Projecting the generated image and checking which etched points light up gives:

| Image | Intended points lit | Lit points that are wrong |
|---|---|---|
| Original code, perfect placement, no physical error at all | 0 % | ~100 % |
| Bugs fixed, nominal image, physical errors above | 29 % | 73 % |
| Bugs fixed, image rendered for the pose measured from 15 fiducials | **100 %** | 3 % (3×3 spot overlap) |

### Error budget

Projector-pixel error over the safe zone (`alignment_tool/alignment_core.js`):

| Physical error | Raw (median / worst px) | After pose solve (px) |
|---|---|---|
| Cloud etched 1 mm off sideways | 13.8 / 16.7 | 0.2 / 0.3 |
| Cloud etched 1 mm deeper | 1.2 / 2.8 | 0.2 / 0.4 |
| Projector 1 mm sideways | 13.8 / 16.7 | 0.2 / 0.3 |
| Projector 2 mm closer / further | 3.5 / 8.6 | 0.2 / 0.5 |
| Projector yaw 0.2° | 6.6 / 6.8 | 0.3 / 0.3 |
| Projector roll 0.5° | 2.1 / 4.3 | 0.1 / 0.2 |
| Lens offset (principal point) 10 px | 10.0 / 10.0 | 0.2 / 0.4 |
| HFOV off by 0.3° | 2.1 / 4.2 | 0.2 / 0.7 |
| Shop rescaled the model by 1 % | 2.4 / 5.9 | 0.1 / 0.2 |
| Glass IOR 1.500 vs 1.517 | 0.5 / 1.2 | 0.3 / 1.2 |
| Red vs blue dispersion | 0.3 / 0.7 | 0.3 / 0.7 |

* **Position dominates; IOR barely matters.** A cloud offset and a projector offset look identical to the projector, so one pose solve absorbs both. You never need to know which one happened.
* **Measuring the IOR more precisely is low value.** K9 is ≈1.517 in green and the scripts use 1.50, which costs about 1 px at the back corners. The tool can fit the IOR (±0.02) if you are curious.
* **Calibrate and display in green.** With full RGB, the red and blue copies of a voxel land up to 0.7 px apart.

## 2. Bugs that made alignment impossible

These were fixed in `volemetric_display_gen.py`, `projector_3d_image.py`, `projector_fov_calibration.py` and `volumetric_display_fullsize.py`.

* **Projector images were vertically mirrored.** Blender stores image rows from the bottom, and the ray grid also counts rows from the bottom. The image writers flipped the rows anyway, as did the input-image reader, which flipped them back consistently. Projected, each pixel therefore lit the ray mirrored about the horizontal centre. That gives the right 2D silhouette for a centred, symmetric shape, but at the wrong depths, so it looks like "almost aligned" no matter where the projector goes. *If you turned on a projector flip or ceiling mode to compensate, turn it off.*
* **Rays drifted away from their pixels.** `proj_to_cam()` spread pixels over `RES − 1` instead of centring them at `k + 0.5`, and the tracer added half a pixel of the wider Blender camera, so many rays fell into a neighbouring 5×5 image block (up to 5.6 px from the block centre with a 46° camera). Fixing only the mirror bug still lit just 25 % of the right points; fixing both lights 100 %. `INFLATE` mode now also lights the ray's centre pixel instead of the block corner.
* **The DXF bounding box was off-centre.** In the test scene its centre was 1.2–1.9 mm off the block centre in depth. A shop that centres the bounding box etches the whole cloud that far off. `SYMMETRIC_BBOX` (on by default) adds 6 points to make the bounding box symmetric. The script also prints the offset and **warns about points within 2 mm of a glass face**. The alignment border is traced in the full block, so some border points sit on the surface. A shop may refuse those points, clip them, or shrink the whole model to fit.

## 3. Physical setup checklist

1. Send **exactly 1280×720** from the laptop (the AnyBeam's native resolution) with display scaling at 100 %. A 1080p signal is resampled and breaks 1:1 pixel mapping.
2. Turn **keystone off**, use normal front/table mode, and no digital zoom.
3. Mount the projector **rigidly** on a base plate. Register the block against two stops (an L-bracket) so it goes back to the same place every time.
4. Work in a dark room, in green.

**Ask the etching shop** not to scale the model and to place the DXF origin at the block centre. When the block arrives, check the "F" glyph with a flashlight. It should read correctly from the projector side, near the front top-left. If it is mirrored or rotated, the shop swapped axes, which calibration cannot fix.

## 4. Procedure for each block

1. **Fiducials.** In the same scene and with the same `PROJECTOR_HFOV_DEG` as the display, run `projector_alignment_fiducials.py`. It writes `alignment_fiducials.json`: 15 single points at known projector pixels on a 5×3 grid, alternating front and back depth so the fit can separate a sideways shift from a rotation. It also writes a calibration-only DXF (fiducials, corner anchors, glyph) and `AlignmentCheck.png`.
2. **Cloud.** In `volemetric_display_gen.py`, set `FIDUCIAL_JSON_PATH` to that JSON and run it. The DXF now contains the fiducials and glyph. Cloud rays within ±`KEEP_OUT_PX` (20) of a fiducial's pixel are dropped, so while you measure a fiducial, only it lights up. Read the printed bounding-box and surface warnings. **Etch this DXF.**
3. **Rough placement.** Project `AlignmentCheck.png` and place the projector until some fiducials glow. Within ~±30 px is enough. Then lock it down.
4. **Measure.** Open `alignment_tool/index.html` in Chrome or Edge on the laptop (no install) and load the JSON. Click **Open projector window**, drag the window to the projector screen and press **F**; the status line must read *1:1 pixel mapping OK*. Then, for each fiducial:
   * The cursor starts at the predicted pixel. Use `←`/`→` to move a vertical line until the fiducial glows. Use `.` for a wider band and `Shift` + arrow keys for coarse steps.
   * Press `Space` for a horizontal line and use `↑`/`↓`.
   * Press `Space` again for a single dot to confirm, then `Enter`.
   * The fit updates after every reading. From the third reading on, predictions usually land within 1–2 px.
   * Press `A` to light every fiducial at its predicted pixel. They should all glow together.
5. **Read the diagnosis.** It shows how far the projector is, in mm and degrees, from where it should be relative to *this block's* cloud, with ± uncertainty. It also gives the physical move that would fix it. Readings off by more than 2 px are flagged; usually the wrong point lit, so re-measure. Tick *Principal point* if residuals stay above ~1 px, because many projectors have a lens offset.
6. **Render for the measured pose.** Click **Export result**. In `volemetric_display_gen.py`, also set `ALIGNMENT_RESULT_PATH` to that file and re-run it. Keep every other setting and `RANDOM_SEED` unchanged so the identical cloud is regenerated; set `DO_EXPORT = False` if you like. `ProjectorImage.png` now lights, for each selected etched point, the pixel the *measured* projector maps onto it, as a (2·`SPOT_RADIUS_PX`+1)² spot.
   * For `projector_3d_image.py`, run `apply_projector_alignment.py` instead. It moves the scene camera to the measured pose and keeps the original as `Camera_Nominal`.
7. **Re-check.** After anything is bumped, press `A` in the tool. If all fiducials still glow, nothing changed. If not, re-measure 3–4 of them; a fit that starts close needs only a few readings.

## 5. Aligning a block that is already etched

A block made before the fiducials existed can still be used, as long as you have the `LaserOutput.dxf` it was etched from and the `LaserOutput_config.txt` written with it. Do **not** regenerate its cloud: the pixel mapping fix in section 2 moved every ray, so images from the current `volemetric_display_gen.py` do not match a cloud etched before it.

Open `alignment_tool/block.html` in Chrome or Edge and load the two files. The alignment border in the cloud is made of straight rows of 20 points that alternate between a front and a back layer. The tool lights a short line and you move it until a whole row glows.

1. Put the projector 25 mm further back than the design (the page gives the numbers), so that even a rough placement keeps all four sides of the border inside the picture. **Edge strips** lights only the rim of the picture, which must fall outside the border: no short rows should glow just behind the front face, well in from the block's edges. Dots right along the block's edges belong to the safe-zone outline and can be ignored. If the border is cut off, shift towards that side or move further back. This matters: losing a whole side makes the fit unreliable.
2. Measure at least 16 rows, ideally 24. Readings that disagree with the rest are flagged and left out (up to a fifth of them). A miss of about 10 px usually means the edge of the main cloud was mistaken for the row.
   While you look for rows, the 3D view is also shown in the middle of the projector window, clear of the border, so everything can be done from there. It lights cloud dots in the middle of the block: press `V` to hide it. It hides itself when a finished picture is shown.
   From 8 readings on, the fit also measures the lens (field of view and shifted optical axis), and from 20 the glass. This is not optional: the first real data set, 38 rows, fitted to 3.7 px with position and angle alone and to 0.9 px with the lens included. It gave a field of view of 34 to 35 degrees instead of 38 and an optical axis about 200 px below the middle of the picture. A later wall test measured 38.0 degrees (75.5 cm wide at 109.5 cm), so the 34 degrees was the fit's way of absorbing a different glass index or shallower dots. Both descriptions give the same picture to within 0.6 px.
3. Show **Front frame** and look from the side: broken lines around the edge of the cloud, all just behind the front face. Then **Clear dots**: 60 well separated dots at that same depth. If the frame is right but the clear dots are not, the middle of the picture is off: do the next step. **Front layer** has many more dots and is a test of sharpness as well.

   Distance matters for crowding. Every dot has its own 5 px cell only when seen from the lens position the cloud was designed for. In the example block the typical gap to the next dot falls to 3.9 px at 17 mm from that position and 3.3 px at 24 mm; with 2 px of blur, lighting one layer at 24 mm also lights about a thousand dots at other depths, however good the alignment. Within about 10 mm it stays near 5 px. Only the lens position counts for this, not its tilt or field of view.
4. **Tune the middle** (`T`). The rows only measure the rim, and a pinhole lens model carries that inwards. A scanning laser projector such as the Nebra AnyBeam can bend the picture in between. The tool aims at the gaps between dots, in five parts of the picture. When the aim is right that part of the block goes dark; a few pixels off, it glows. `Space` tries the next position, the arrow keys nudge, `Enter` records. It fits a smooth cubic correction on top of the lens model. **Dark test** then does the same over the whole picture. In simulation a patch is at 0 to 17 % of its normal glow when right for a beam up to 4.5 px wide, and 30 to 53 % for a 6.5 px beam.

   Laser projectors need no focusing, but the beam still has a width. If the clear dots are right and dense pictures are not, the beam covers several dots: make the spot smaller with `W`, and move the lens closer to the designed position.
5. **Convert an old image** turns an old `ProjectorImage.png` into one that lights the points it was meant to light.

**Practise on a virtual block** hides a random projector position so you can learn the routine first.

Simulated on a real 120 x 80 x 30 mm design, with 0.3 degrees of HFOV error, a 5 px lens offset, n = 1.517 instead of 1.50 and 0.2 % scale error: 24 readings light about 92 % of the wanted points (85 % in the worst case) with about 1 % strays. Not yet tried on real glass.

The original display this project follows (James Brown, "Solid State Volumetric Display") uses about 38,000 points. On a 1280 x 720 picture that is at most 24 pixels per point, about 5 x 5 (a Hackaday commenter's "like 5 x 6" cannot be exact: it would need more pixels than the picture has). The projector is aligned physically on a stack of positioning stages, and the setup was checked by mounting a small camera where the projector goes: from the right spot, the scattered dots line up into a regular grid. A phone camera held at the designed lens position gives the same check for any block made this way.

## 6. A block that is easy to align

`node alignment_tool/design_block.js <folder>` writes a DXF and a config for a 120 x 80 x 30 mm block built around alignment. Load both in `alignment_tool/block.html`.

- **Cloud:** 13,864 dots, 7 px apart on a honeycomb, one per beam. Depths are arranged so dots stay apart when the projector is off: 0 % come within 3.5 px of another at 3 to 5 mm off. The older 5 x 5 px fill has 59 % at 4 mm sideways.
- **Rows:** 16 around the frame, 50 px inside the picture with clear space around them, and 5 crosses inside the cloud. The crosses measure the bend of the picture in the middle, so the "make it go dark" step is only a check.
- **Guide lines:** 8 lines of 14 dots, each along one beam. How far their dots spread apart in the fitted model gives the move back to the planned position (`bestMove`), typically within 2 mm once 20 or more rows are recorded.
- **Glass index 1.6 on purpose:** K9 is 1.517, but the first block measured like 1.62 to 1.67 (or its dots are 7 to 10 % shallower than drawn). At 1.6 every row stays at least 30 px inside the picture for any index from 1.517 to 1.65. The projector's best distance then differs by up to 9 mm, which the tool reports.

Simulated with a hidden pose, lens, glass and picture-bend error, a ball drawn 2 mm off position lights 0 % wrong dots (worst run 2 %) for a 4.6 px beam. The older block lights 23 to 36 % (worst 51 %), even after tuning. The price is fewer dots (13,864 against 35,280) and a slightly smaller image, about 87 x 46 mm at the front and 96 x 50 mm at the back. None of this has been etched yet.

**Working up in resolution.** The second argument sets the spacing: `node alignment_tool/design_block.js <folder> 5`. Rows, crosses and guide lines stay the same, so the alignment steps do too. Wrong dots lit when drawing a ball, as a share of its dots, simulated with the projector 0.5 to 3 mm off (typical run, worst run in brackets):

| Spacing | Picture dots | Beam 4.6 px | Beam 6.4 px |
|---|---|---|---|
| 7 px | 13,864 | 0 % (0) | 0 % (0.5) |
| 6 px | 18,826 | 0 % (0) | 0 % (3) |
| 5 px | 26,976 | 0 % (2) | 0 to 8 % (23) |
| 4.5 px | 33,267 | 0 to 2 % (8) | 12 to 26 % (63) |

The beam width is the limit, not the alignment, and it has not been measured. 6 px is the sensible first order. Cloud dots stay at least 0.31 mm apart at 4.5 px.

## 7. Choosing the resolution

* After the pose solve, the residual error is under ~1 px. A point every 3–5 px with a ~1 px laser spot is therefore safe.
* Dropping to a lower resolution only makes an *unmeasured* block work if the point spacing exceeds the physical error, which is ~15 px per mm here. Measuring is far cheaper than throwing away resolution.
* Use both depths. Fiducials all on one plane cannot tell a sideways shift from a yaw or pitch; the front/back checkerboard provides that parallax.

## 8. Further: per-point camera lookup table

If residuals stay above ~1 px even with the principal point free, the remaining error is unmodelled. Possible causes are MEMS scan non-linearity, etch-machine distortion, or a non-flat face. The next step is measuring every point instead of fitting a model:

1. Put a phone on a tripod and project Gray-code column and row patterns (11 + 10 frames).
2. Decode which projector pixel lights each etched point.
3. Render through that table.

The camera needs no calibration; it only has to see which points light.
