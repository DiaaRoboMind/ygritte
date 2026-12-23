%% build_eezy.m
% Builds the first stage of the EEZYbotARM model in Simscape Multibody:
%   basement (fixed) -> J0 (base rotation) -> round plate + part 001
% All geometry values are computed from the STL files, in mm.
% Run it from MATLAB:   build_eezy

%% 0) Folder with the STL files
here   = fileparts(mfilename('fullpath'));
stlDir = fullfile(here, 'stl');
if ~isfile(fullfile(stlDir, 'EBA_01.00.001.STL'))
    error('Put the EEZYbotARM STL files in %s (see README).', stlDir);
end

fBase  = 'EBA_01.00.010_basement.STL';
fPlate = 'EBA_01.00.011_round_plate.STL';
f001   = 'EBA_01.00.001.STL';

%% 1) Measure the parts (mm)
% Basement: use only the top rim (the circle), not the side wings
B   = stlread(fullfile(stlDir, fBase));   B = B.Points;
top = B(B(:,3) > max(B(:,3)) - 1, :);
baseCx = (min(top(:,1)) + max(top(:,1))) / 2;
baseCy = (min(top(:,2)) + max(top(:,2))) / 2;
baseTop = max(B(:,3));

% Round plate: a full circle, so the box center is the circle center
P = stlread(fullfile(stlDir, fPlate));    P = P.Points;
plateCx = (min(P(:,1)) + max(P(:,1))) / 2;
plateCy = (min(P(:,2)) + max(P(:,2))) / 2;
plateH  = max(P(:,3)) - min(P(:,3));

% Part 001: box center (printed only, the J0 axis comes from its screw holes)
Q = stlread(fullfile(stlDir, f001));      Q = Q.Points;
c001x = (min(Q(:,1)) + max(Q(:,1))) / 2;
c001y = (min(Q(:,2)) + max(Q(:,2))) / 2;

fprintf('Basement rim center : [%.2f %.2f]  top z = %.2f\n', baseCx, baseCy, baseTop);
fprintf('Plate center        : [%.2f %.2f]  thickness = %.2f\n', plateCx, plateCy, plateH);
fprintf('Part 001 box center : [%.2f %.2f]\n', c001x, c001y);

%% 2) New model
mdl = 'EEZY_auto';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
open_system(mdl);
load_system('sm_lib');
load_system('nesl_utility');
set_param(mdl, 'StopTime', '2');

%% 3) Blocks
add_block('sm_lib/Frames and Transforms/World Frame',     [mdl '/World'],       'Position', [ 40 200  80 240]);
add_block('nesl_utility/Solver Configuration',            [mdl '/Solver'],      'Position', [ 40 320 100 350]);
add_block('sm_lib/Utilities/Mechanism Configuration',     [mdl '/MechConfig'],  'Position', [ 40  80  80 120]);

add_block('sm_lib/Body Elements/File Solid',              [mdl '/Basement'],    'Position', [400 200 440 240]);
add_block('sm_lib/Frames and Transforms/Rigid Transform', [mdl '/Base-to-J0'],  'Position', [180  60 220 100]);
add_block('sm_lib/Joints/Revolute Joint',                 [mdl '/J0'],          'Position', [300  60 340 100]);
add_block('sm_lib/Frames and Transforms/Rigid Transform', [mdl '/J0-to-Plate'], 'Position', [420  20 460  60]);
add_block('sm_lib/Body Elements/File Solid',              [mdl '/RoundPlate'],  'Position', [540  20 580  60]);
add_block('sm_lib/Frames and Transforms/Rigid Transform', [mdl '/J0-to-001'],   'Position', [420 110 460 150]);
add_block('sm_lib/Body Elements/File Solid',              [mdl '/Part001'],     'Position', [540 110 580 150]);

%% 4) Parameters
setTransform([mdl '/Base-to-J0'],  [baseCx  baseCy  baseTop]);
setTransform([mdl '/J0-to-Plate'], [-plateCx -plateCy 0]);
setTransform([mdl '/J0-to-001'],   [-26.26 -41.511 plateH]);   % J0 axis = middle of the two bottom screw holes of part 001

setSolid([mdl '/Basement'],   fullfile(stlDir, fBase));
setSolid([mdl '/RoundPlate'], fullfile(stlDir, fPlate));
setSolid([mdl '/Part001'],    fullfile(stlDir, f001));

%% 5) Connections
connect(mdl, 'World',  'R', 'Basement',    'A');   % basement sits on the ground
connect(mdl, 'Solver', 'A', 'World',       'R');
connect(mdl, 'MechConfig', 'A', 'World',   'R');
connect(mdl, 'World',  'R', 'Base-to-J0',  'L');   % branch from the basement frame
connect(mdl, 'Base-to-J0', 'R', 'J0',      'L');
connect(mdl, 'J0', 'R', 'J0-to-Plate',     'L');
connect(mdl, 'J0-to-Plate', 'R', 'RoundPlate', 'A');
connect(mdl, 'J0', 'R', 'J0-to-001',       'L');   % second branch, turns with J0
connect(mdl, 'J0-to-001', 'R', 'Part001',  'A');

%% 6) Save next to this script
save_system(mdl, fullfile(here, [mdl '.slx']));
fprintf('\nDone. Model "%s" saved in: %s\nPress Run in Simulink to see it.\n', mdl, here);


%% ---------- helper functions ----------
function setTransform(blk, offset)
    set_param(blk, 'RotationMethod', 'None', ...
                   'TranslationMethod', 'Cartesian', ...
                   'TranslationCartesianOffset', mat2str(offset, 6), ...
                   'TranslationCartesianOffsetUnits', 'mm');
end

function setSolid(blk, file)
    set_param(blk, 'ExtGeomFileName', file, 'UnitType', 'Custom', 'ExtGeomFileUnits', 'mm');
    try
        set_param(blk, 'InertiaType', 'CalculateFromGeometry', ...
                       'BasedOnType', 'Density', ...
                       'Density', '1240', 'DensityUnits', 'kg/m^3');
    catch err
        fprintf(2, '\nCould not set the density on %s:\n  %s\n', blk, err.message);
        fprintf('Set Inertia -> Density = 1240 by hand in this block.\n');
        dp = get_param(blk, 'DialogParameters');
        names = fieldnames(dp);
        for k = find(contains(names, {'InertiaType', 'Based', 'Density'}, 'IgnoreCase', true))'
            n = names{k};
            fprintf('  %s', n);
            if isfield(dp.(n), 'Enum'), fprintf('  options: %s', strjoin(dp.(n).Enum, ' | ')); end
            fprintf('\n');
        end
    end
end

function connect(mdl, blkA, sideA, blkB, sideB)
    plA = portOf([mdl '/' blkA], sideA);
    plB = portOf([mdl '/' blkB], sideB);
    add_line(mdl, plA, plB, 'autorouting', 'on');
end

function h = portOf(blk, side)
    ph = get_param(blk, 'PortHandles');
    switch side
        case 'L', h = ph.LConn(1);
        case 'R', h = ph.RConn(1);
        otherwise                       % single-port block, take whichever side it has
            c = [ph.LConn ph.RConn];
            h = c(1);
    end
end
