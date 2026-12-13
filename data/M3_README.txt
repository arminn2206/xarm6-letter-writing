M3 | Uppercase handwriting

Pick one recorder per session. A pen tablet connected to a computer can
act like a mouse. Use MATLAB on the computer, or use the browser recorder
on a device that opens local HTML with JavaScript and permits downloads.

MATLAB
Copy matlab/M3_recorder.m into the repository's matlab folder. Open that
folder in desktop MATLAB and run M3_recorder. Choose a letter. Draw one
stroke at a time, from green to orange. Lift after each stroke. Use Undo
for a correction or Clear for a fresh attempt. Review the shape and click
Save letter. The next free CSV is saved directly in the project's strokes/.
Use normal desktop MATLAB with Java enabled for exclusive file creation.

TABLET BROWSER
Extract M3_tablet.html and open it in a browser. A file preview that shows
no drawing guides cannot run the recorder. Check one download first.
Use the stylus or one finger. Select a free number and draw all strokes.
Tap Download CSV, verify the download, then Clear. Copy each downloaded
CSV to strokes/. The browser cannot check your repository for conflicts.
Check the next number after reloading the page. Avoid duplicate names
with suffixes such as (1).

TEAM
Keep A_001.csv as a demo. Record A_002, A_003 and A_004 first. For parallel
recording on separate devices, one possible allocation is Muhammed IDs
002-005, Armin 006-008 and Davud 009-011 for each letter. In MATLAB use
M3_recorder(2), M3_recorder(6) or M3_recorder(9) to choose the first ID.
Stop at your assigned last number. Pull latest files before merging.
Review each letter visually. Guides check endpoints and overall direction,
but cannot detect every poor shape. Keep natural timing. Save at least ten
real examples per letter across the team. Exclude the demo from the split.

FORMAT
t,x,y,pen,stroke. Seconds from first contact, with original event timing.
Each release adds a row at the last contact position with pen=0, stroke=0.
Time to the next press includes the pen lift. Hover coordinates are omitted.
The drawing uses positive y upward and one height divisor for both axes.
