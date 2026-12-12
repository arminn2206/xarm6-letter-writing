UCI Character Trajectories | Ben H. Williams, 2008 | CC BY 4.0
https://archive.ics.uci.edu/dataset/175/character+trajectories
https://creativecommons.org/licenses/by/4.0/

Merge matlab/, data/ and strokes/ into the project root. Keep the existing starter files.
The two original dataset files in data/ are included for local use. The index maps each
export to the original one-based MATLAB mixout index. Use the sample_id as a filename stem.

In MATLAB, open matlab/ and run M2_plot_strokes to check the supplied CSVs.
Run M2_uci_loader to regenerate them, then M2_plot_strokes to save results/M2_strokes.png.
The loader replaces matching UCI CSVs and the index. It leaves A_001.csv and splits.json alone.

Processing choices for this first export:
Restore x/y velocity scales with consts.datanorm. Keep the interval from the first to the
last speed above 1% of the recording's peak. Integrate at 200 Hz using the trapezoidal rule.
Interpolate to 100 evenly spaced samples across the retained duration. Shift the bounding
box to the origin and divide both axes by the same height. Coordinates are dimensionless.
Time is in seconds. Pen and stroke are both 1. Some cursive letters have natural exit tails.
The supplied CSVs were produced with equivalent Python processing. MATLAB execution is pending.
Expected counts: 141 o, 171 a and 142 c. The example split is separate from these 454 samples.
