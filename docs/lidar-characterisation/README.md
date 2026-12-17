# RPLIDAR A2M12 characterisation

Team 5 · Preliminary Design Review · supports the Software Design Optioneering, section 4 (RQ2.3, RQ3.3, RQ7.1).

We measured the RPLIDAR A2M12 now fitted to the rover, in the Robotic Systems laboratory: 78 clean recordings (Lab 1 and Lab 2), 0.1–12 m, white and black targets, several materials and angles. This folder holds the results and plots. The full analysis notebook and raw recordings (44 MB) are kept with the module coursework and can be supplied on request.

| Result | Value | Plot | Design choice |
| --- | --- | --- | --- |
| Range bias (reads long) | +13 mm at 2 m, +63 mm at 4 m, +232 mm at 7 m, +574 mm at 12 m. Triangulation model fits to 12 mm RMS (R² = 0.994, d0 = 5.04 mm, ε = 0.003655 m⁻¹). Linear fit: 46 mm RMS. | [range-bias.png](range-bias.png) | Correct each scan in `scan_correction`: d′ = d / (1 + 0.00366 d) − 0.005 m. Residual 11 mm RMS, worst case 40 mm. |
| Repositioning repeatability | 0.6–1.1 mm between runs | | The bias is systematic, not random, so it can be corrected. |
| Noise | σ = 0.23 d² mm (white), 0.57 d² mm (black), 2.5 times more. 6 mm and 14 mm at 5 m. | [noise.png](noise.png) | Keep 0.05 m map cells, which are coarser than the noise. |
| Minimum range | No returns at 10 and 12 cm. Returns from 14 cm. | [min-range.png](min-range.png) | `min_laser_range` 0.2 m. |
| Maximum range | 100% of pulses return up to 6 m, about 67% at 10–12 m. | | `max_laser_range` 8 m. |
| Surface angle | White foam board: 100% returns at all 11 angles to ±75°. Radial noise under 2.7 mm. | [incidence-angle.png](incidence-angle.png) | Arena walls are reliably mapped (RQ7.1). |
| Gaps and thin objects | Gaps read about 2.1–2.7 cm narrower at 1 m (a 2 cm gap closes). A 64 mm object is seen at 100% to 5 m, a 23 mm object at 74% at 1 m and 11% or less beyond, a 7 mm object never. | [resolution.png](resolution.png) | Leave small obstacles to the depth camera. |

The unit measured is the exact unit fitted to the rover, so the correction applies directly.
