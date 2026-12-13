UCI Character Trajectories | Ben H. Williams, 2008 | CC BY 4.0
https://archive.ics.uci.edu/dataset/175/character+trajectories
https://creativecommons.org/licenses/by/4.0/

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

MATLAB verification
M2_uci_loader exported 141 o, 171 a and 142 c recordings (454 total).
M2_plot_strokes generated results/M2_strokes.png. An independent Python
reconstruction from the original MAT file matched all 454 committed CSVs
to within 7e-15 absolute difference.

UCI split in splits.json
Each ID is the CSV filename without its extension. Each complete recording
belongs to exactly one set. The synthetic A_001 example stays outside the split.
Use Python 3 random.Random(42) once, then process a, c, o in that order.
For each letter, sort the matching uci_<letter>_*.csv stems alphabetically,
then shuffle this list in place with the same generator. For N samples,
take the first round(0.70*N) for training, the next round(0.15*N) for
validation and the rest for testing. Keep these assignments when adding
uppercase recordings.

Letter    Train    Validation    Test
a           120            26      25
c            99            21      22
o            99            21      21
Total       318            68      68
