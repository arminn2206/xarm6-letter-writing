function strokes = read_letter_csv(file)
% READ_LETTER_CSV  Read one letter recording (strokes/<id>.csv) and split it into strokes.
%
%   strokes = read_letter_csv(file)
%
%   File format (interface in the project plan, written by Muhammed's M2/M3):
%     columns t [s], x, y [letter heights; origin at the letter's lower left],
%     pen (1 = down, 0 = up), stroke (1, 2, ...; 0 on pen-up rows)
%   strokes : 1xS cell, one entry per pen-down stroke, in stroke order, each a struct
%               t  Nx1 time from the stroke's first sample [s]
%               y  Nx2 pen position [x y] in the letter frame [letter heights]

M = readmatrix(file);                          % the header row is skipped automatically
ids = unique(M(M(:,4) == 1, 5))';              % stroke numbers that have pen-down rows (sorted)
strokes = cell(1, numel(ids));
for k = 1:numel(ids)
    r = M(:,4) == 1 & M(:,5) == ids(k);
    strokes{k}.t = M(r,1) - M(find(r, 1), 1);
    strokes{k}.y = M(r,2:3);
end
end
