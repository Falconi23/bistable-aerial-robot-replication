# Replication package — Jia et al., IEEE/ASME T-MECH 31(1), 2026

*"An Aerial Robot Passively Transforming Between Hovering and Forward Flight via Aerodynamically Bistable Structure"*

Paper: [doi.org/10.1109/TMECH.2025.3590574](https://doi.org/10.1109/TMECH.2025.3590574)

Project for *Aerial Robotics for Physical Interaction and Manipulation* (Sapienza University of Rome, DIAG, a.y. 2025–26) — Federico Falconi and Andrea Raponi.

[![3-D animation of both transformations on the replicated geometry](figures/robot_transformation_3d.gif)](figures/robot_transformation_3d.mp4)

*Both transformations (forward → revolving → forward) animated on the replicated geometry (Eq. 1–4). Kinematic animation, timing illustrative. Click for the full-resolution video.*

MATLAB (tested on R2025b). Run `run_all` from this folder. It prints a summary to the console and saves every figure to `figures/` as a PNG with a white background.

## Files

| File | Role | Type |
|---|---|---|
| `params_robot.m` | All parameters, each tagged `[Tab. I]`, `[Sec./Eq.]` or `[ASSUMED]` | — |
| `design_reversal_joint.m` | Solves Eq. (3)–(4) for the joint axis **j**, angle γ, parameter c; computes the revolving axis | Replication |
| `joint_torque_normalized.m` | Closed-form normalised joint torque, Eq. (6)–(7), optional chordwise CoP shift | Replication + extension |
| `fig6a_bistability.m` | Fig. 6(a) replica + fit of two hypotheses for the model/measurement offset | Replication + extension |
| `check_trim_forward.m` | Force balance of the flat-plate model at the measured cruise point | Check |
| `sim_rev2fwd_deceleration.m` | Spin-down after motor cut-off (Supplementary simulation, Sec. IV-B) + hover consistency check | Replication + check |
| `sim_fwd2rev_reversal.m` | 1-DOF joint dynamics with one-sided stoppers: torque landscape and snap-through | Extension |
| `fig3_power_loading.m` | Fig. 3 replica (digitised) + mass-consistency check | Replication + check |
| `fig7d_replica.m` | Fig. 7(d) replica: 3-D trajectory reconstructed from its three drawn projections, snapshots, labels | Replication + check |
| `tools/digitize_fig7d.py` | Calibrates the 3-D view, extracts the three projected curves, rebuilds the 3-D trajectory and its timing → `data/fig7d_*.csv` | Data recovery |
| `fig7e_replica.m` | Fig. 7(e) replica from digitised experimental curves + checks against the text | Replication + check |
| `tools/digitize_fig7e.py` | Extracts the Fig. 7(e) curves from the vector PDF figure → `data/fig7e_*.csv` | Data recovery |
| `anim_robot_3d.m` | 3-D video (~13 s) of both transformations on the replicated geometry (Eq. 1–4, j, γ, n_rev, τ̂(θ)); kinematic, timing illustrative → `figures/robot_transformation_3d.mp4` (+ `.gif` preview) | Illustration |
| `compare_with_paper.m` | Side-by-side images: published figure vs replica (`figures/comparison_*.png`) | Verification |
| `flatplate_force.m`, `wing_elements.m`, `wing_frames.m`, `rot_axis.m`, `Rx_rad.m`, `Rz_rad.m`, `fig_light.m` | Shared building blocks | — |

## Replicated figures

| Paper figure | Replica | Side-by-side check |
|---|---|---|
| Fig. 3 | `figures/fig3_replica.png` | `figures/comparison_fig3.png` |
| Fig. 6(a) | `figures/fig6a_replica.png` | `figures/comparison_fig6a.png` |
| Fig. 7(d) | `figures/fig7d_replica.png` | `figures/comparison_fig7d.png` |
| Fig. 7(e) | `figures/fig7e_replica.png` | `figures/comparison_fig7e.png` |

The side-by-side images contain the published figures and are therefore not included in this repository; they are created locally by `compare_with_paper.m` from your own crops of the paper in `figures/paper_originals/`.

Figs. 1, 2, 4, 5, 6(b), 7(a–c), 8, 9 and 10 are photos or drawings and cannot be replicated. Critique and extension figures are `fig3_critique.png`, `fig6a_critique.png`, `fig6a_extension.png`, `sim_rev2fwd_spindown.png` and `sim_fwd2rev_joint.png`.

**Expected difference in Fig. 6(a).** Our model line crosses zero at Δθ = 18.1° (θ* = 2.64°, solved from Eq. 3–4). The paper's line crosses at 17.8°. Digitising the published line (209 pixels, residual 0.001) gives τ̂ = 0.038 cos θ − 0.962 sin θ, i.e. θ* = 2.26°. This differs both from the text (2.7°) and from the printed j (2.97°). The difference therefore comes from the paper, not from the replica.

## Main results (`run_all` output)

1. **Joint design reproduced.** Solving Eq. (3)–(4) from Table I gives j = [0.046, 0.995, 0.092], γ = −143.8° / 216.2° and a threshold θ* = 2.64°. The paper reports [0.05, 0.96, 0.09], −142° / 218° and 2.7°. The printed j is not a unit vector (norm 0.966), and taken literally it gives 2.97°, so "0.96" is very likely a typo for 0.99.
2. **Closed form of the bistability condition.** τ̂(θ) = j·x_l(θ) = j₁cos θ − (j₂cos ψ/2 + j₃sin ψ/2) sin θ. A rotation about j preserves the component along j, so τ_rev = −τ_fwd. The two stoppers therefore make both configurations stable under the same condition θ < θ*. The threshold depends almost entirely on j₁ ≈ 0.05.
3. **Revolving axis.** The paper says y_lγ × y_l is the rotational-symmetry axis. About that axis the two wings have pitch 27.7° and 10.3°: only their mean is 19°, because Eq. (4) constrains the *relative* angle between the two normals. The true two-fold symmetry axis (bisector of z_r and −z_lγ) lies 8.7° away and gives 19°/19°.
4. **Fig. 6(a) offset.** A rigid sweep offset (−5.2°, the authors' explanation) and a chordwise CoP shift of 13.6 mm (≈ 20 % of the chord) fit the 15 digitised points equally well (RMSE 0.027 for both; nominal model 0.093, and the line drawn in the paper itself 0.084). Sensitivity is about 0.4° of threshold per mm of CoP shift, and quasi-steady flat-plate theory cannot predict the CoP that precisely.
5. **Flat-plate model vs measured flight.** In cruise (5.2 m/s, 18°), wings and tail provide 74 % of the weight; the thrust needed for horizontal and vertical balance differs by a factor of 3. In hover at the measured 16 rad/s, wing lift plus thrust provide only 27 % of the weight, and the model would need about 34 rad/s. The model explains the bistability *sign* but not the force *magnitudes* (missing: propwash over the wings, unsteady/LEV lift).
6. **Spin-down.** ω reaches 0 after 0.82 s with 1.50 m of descent. The authors' simulation gives 0.53 s / 0.6 m; the experiment gives about 0.5 s / 1.4 m.
7. **Snap-through.** The propeller mounted on the left wing applies a direct, always-stabilising torque −l·T·(j·z_l) on the joint, which the paper neglects. It raises the release sweep from 2.7° to 6.5° in our model. Once released, the joint flips in about 0.1 s, so the ~0.9 s observed in Fig. 7 is dominated by body dynamics, not by the joint.
8. **Fig. 7(e) checks (digitised).** Steady yaw rate 16.3 ± 1.1 rad/s (text: about 16). The yaw rate exceeds 15 rad/s at about 1.3 s. Altitude loss from the launch height is 1.1–1.4 m (text: about 1.2 m), or 1.4–1.8 m measured from the initial climb peak.
9. **Fig. 7(d) checks (reconstructed 3-D trajectory).**
   - *Calibration check:* the t = 0.12 s marker rebuilt from its floor and back-wall projections agrees on x to 1 cm and re-projects 3 px from the drawn dot.
   - *Reconstruction check:* the re-projected trajectory passes 1–9 px from the snapshot bodies in forward flight, and up to about 30 px during the tumble, where the snapshot centres are ambiguous.
   - *Results:* mean speed before the transformation 4.3 m/s (cruise in Sec. V-B: 5.2 ± 0.7 m/s); start height 1.50 m (Fig. 7(e) shows about 1.6 m); final hover at 0.19–0.24 m (text: 0.25 m); altitude loss 1.3 m from the start or 1.6 m from the climb peak (text: about 1.2 m).
10. **Mass inconsistency.** The claimed 10.24 / 7.11 g/W follow from 47.4 g (Sec. V-F), not from the 38.8 g of Table I. With 38.8 g they become 8.38 / 5.82 g/W.

## Data provenance

- **No raw data are published** (Table S1 and the flight logs are not available), so all experimental values are recovered from the published figures:
  - **Fig. 3 and Fig. 6(a):** pixel centroids of the coloured markers, with axes calibrated on ticks and frame (300 dpi). Accuracy is about ±1 % in mass, ±0.05 g/W and ±0.002 in τ̂. As a sanity check, the "This work" stars come out at 47.4 g, 10.23 g/W and 7.09 g/W.
  - **Fig. 7(e):** `tools/digitize_fig7e.py` processes the vector figure rendered at 600 dpi. Per pixel column it finds the runs of each colour and chains them into 3 curves; segments hidden under another colour are bridged by straight lines. The three trials share one colour in the paper, so after a crossing the trial label of a segment cannot be recovered: the *set* of curves is faithful, while "curve 1/2/3" are not necessarily trials 1/2/3.
  - **Fig. 7(d):** `tools/digitize_fig7d.py` reconstructs the trajectory from the figure (see its header for the method and the checks):
    - the orthographic view is calibrated from the grid/axis crossings (affine fit, 0.6 px residual);
    - the three dotted projections are extracted and chained in time order, then inverted onto their planes (floor z = 0, back wall y = −1, side wall x = 4.605);
    - floor and back wall are aligned on x and floor and side wall on y (monotone DTW), and the two z estimates are fused (median disagreement 7 cm);
    - time comes from the snapshots, drawn every 0.15 s.
    
    The replica draws each projected curve from its own extracted, smoothed curve. It shows only where the original figure has ink, so the motion-capture dots, the solid (dense) stretches and the occlusions follow the paper.

    The snapshot drawings (wings, body, tail and edge-on strokes) are extracted from the figure and placed on the plane through each snapshot position, normal to the view, so in the paper's view they look as published. They are *not* 3-D attitudes: the paper's motion-capture attitudes cannot be recovered from one 2-D view.
- The cropped original figures in `figures/paper_originals/` are for a local visual check only. They are IEEE-copyrighted, must not be redistributed, and are not part of this repository; crop them yourself from the PDF to run `compare_with_paper.m` and the digitisers.
- `[ASSUMED]` parameters (`Ix`, joint inertia and friction, thrust→sweep map) are used **only** in the extension simulations (items 5–7). Items 1–4 and 8 depend only on Table I and the text.
