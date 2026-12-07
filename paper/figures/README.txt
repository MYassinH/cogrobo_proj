RECORDED CONTROL FIGURES

Figure 8: assisted_position.pdf / .png
  Original Assisted contact-tip XYZ in gazebo_world metres, versus elapsed
  simulation time. Black dashed references are the hemisphere automatic
  approach target (not the flower centre). Red dashed references use the
  independently saved old camera estimate below.

Figure 9: manual_position.pdf / .png
  Original Manual XYZ curves. Black approach-target references removed.
  The same red flower-centre references are added. The Y panel is extended
  at its original scale so that its red reference is visible; the Z panel
  is translated down without changing its scale or curve.

Figure 10: assisted_force_run.pdf / .png
  Touch X device-axis commanded forces and magnitude after handover.
  The footer below the time label is cropped; the original time label and
  recorded curve are retained. The blue panel fill is neutralized to white
  with subtle grey grid lines. This is commanded stylus feedback rather
  than flower-contact force.

Figure 11: assisted_normal_alignment.pdf / .png
  Measured normal-angle error from the same run as the Assisted XYZ plot.
  Initial error is about 95 degrees, then falls smoothly to near zero
  during preparation and stays small in later haptic control and waiting.
  The left-margin window shadow is removed and Y tick labels retained.
  A 24-pixel header extension provides the same phase legend as Figure 8.

SHARED RED REFERENCE
  Old camera estimate: X=0.13793341464200526 m,
  Y=1.3719671471581107 m, Z=0.6881808873032415 m.
  Source: old vision-integration-result.json, selected Flower 1.
  This estimate was NOT recovered from these screenshot runs. It agrees
  within about 2.7 mm with the current mesh-derived nearby flower centre.
  The Gazebo world frame is Z-up. Unity's Y-up display is a different
  coordinate mapping; the exported robot plots retain Gazebo axes.

REPRODUCIBILITY
  source/ contains the unchanged four supplied JPEG files.
  prepare_figures.py wraps those JPEGs in PDF pages and adds documented
  vector overlays. It does not regenerate or interpolate recorded curves.
  Assisted phase backgrounds use the same distinct palette in both plots:
  purple waiting/planning, blue automatic approach, orange haptic control,
  green PC Assisted input. Background boundaries are read from the original
  raster colours, including brief interruptions, to source-pixel precision.
  Use --only assisted_position --only assisted_normal_alignment to refresh
  these plots without regenerating the other exports.
  It requires Pillow and ReportLab plus Poppler's pdftoppm command.
  Ordinary paper builds use the prepared PDFs and need none of these
  figure-preparation dependencies.
  figure-provenance.json records hashes, clipping and annotation details.
  flower-coordinate-check.json records the independent coordinate check.

INTERPRETATION
  The different starting poses, time ranges and independently recovered
  reference do not constitute a matched experimental comparison. XYZ
  crossings alone do not quantify penetration for a tilted flower; that
  needs the run-specific locked centre/normal and measured tip trajectory.
  Biological plant damage and contact forces were not measured.
