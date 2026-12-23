%% build_arm.m
% Builds the whole EEZYbotARM in Simscape Multibody, in one go:
%   base + J0 (from build_eezy), then the arm linkage:
%   lower arm 004, crank 002, upper arm 005, three links 003,
%   triangular link 006, claw support 012 and the two fingers.
% The three parallelograms are closed loops; J1 (shoulder) and J2 (crank)
% are driven by sine waves, all other joints just follow.
% Joint positions come from the pin holes measured in the STL files (mm).
% Run it from MATLAB:   build_arm

build_eezy;                     % rebuilds EEZY_auto: basement, J0, plate, part 001
mdl = 'EEZY_auto';

% axis of J0 on part 001 = middle of its two bottom screw holes (26.26, 41.511)
setRT([mdl '/J0-to-001'], [-26.26 -41.511 8.5], [0 0 1], 0);

%% Tables (computed from the STL pin holes, home pose: lower arm 100 deg, upper arm level)
BODIES = {
    {'LowerArm004', 'EBA_01.00.004_forward_drive_arm.STL'}
    {'Crank002', 'EBA_01.00.002_vertical_drive_arm.STL'}
    {'UpperArm005', 'EBA_01.00.005_horizontal_arm.STL'}
    {'Link1', 'EBA_01.00.003_link.STL'}
    {'Link2', 'EBA_01.00.003_link.STL'}
    {'Link3', 'EBA_01.00.003_link.STL'}
    {'Triangle006', 'EBA_01.00.006_triangular_link.STL'}
    {'ClawSupport012', 'EBA_01.00.012_R01_claw_support.STL'}
    {'FingerR013', 'EBA_01.00.013_R01_right_finger.STL'}
    {'FingerL014', 'EBA_01.00.014_R01_left_finger.STL'}
};

% {joint, base body, follower body, base->joint offset (mm), axis, angle (deg), joint->follower offset, axis, angle}
JOINTS = {
    {'fix', 'ClawSupport012', 'FingerR013', [68.059999999999988 32.206999999999994 4.5], [0 0 1], 180, [], [], 0}
    {'fix', 'ClawSupport012', 'FingerL014', [68.059999999999988 7.1999999999999886 4.5], [0 0 1], 180, [], [], 0}
    {'J1', 'Part001', 'LowerArm004', [28.199999999999999 41.511000000000003 30.399999999999999], [0.57735026918962584 0.57735026918962584 0.57735026918962584], 119.99999999999999, [8.9630343276517266 -5.8673048021503682 18.250000000000004], [-0.49830466167757709 -0.61306299193084368 0.61306299193084346], 127.02542018490246}
    {'J2', 'Part001', 'Crank002', [13.550000000000001 41.511000000000003 30.399999999999999], [0.57735026918962584 0.57735026918962584 0.57735026918962584], 119.99999999999999, [-40.049999999999997 -6.5650000000000013 -3.75], [0 0 1], 0}
    {'J3', 'LowerArm004', 'UpperArm005', [87.535928028950195 17.70000000000001 5.0750022501922629], [0.49830466167757709 0.61306299193084379 -0.61306299193084368], 127.02542018490246, [-42.575000000000003 -7.5749999999999886 -4], [0 0 1], 7.016709298534876e-15}
    {'J4', 'LowerArm004', 'Triangle006', [87.535928028950195 6.2500000000000071 5.0750022501922629], [0.49830466167757709 0.61306299193084379 -0.61306299193084368], 127.02542018490246, [-42.520000000000003 23.461999999999989 2.3999999999999986], [0.57735026918962584 0.57735026918962584 -0.57735026918962584], 119.99999999999999}
    {'J5', 'Part001', 'Link2', [44.700000000000003 5.4109999999999996 47.630000000000003], [0.57735026918962584 0.57735026918962584 0.57735026918962584], 119.99999999999999, [7.1591614820491216 -5.7034732290021495 -2.5], [0 0 1], 100}
    {'J6', 'Link2', 'Triangle006', [86.860000000000014 6.0599999999999952 2.5], [-0 -0 -1], 100, [-6.4200000000000017 6.2319999999999851 -2.1000000000000014], [0.57735026918962584 0.57735026918962584 -0.57735026918962584], 119.99999999999999}
    {'J7', 'Crank002', 'Link1', [5.0499999999999972 6.5650000000000048 10], [0 0 1], 0, [7.1591614820491216 -5.7034732290021495 -2.5], [0 0 1], 100}
    {'J8', 'Link1', 'UpperArm005', [86.860000000000014 6.0599999999999969 2.5], [-0 -0 -1], 100, [-7.5750000000000028 -7.5749999999999886 4.9499999999999993], [0 0 1], 7.016709298534876e-15}
    {'J9', 'UpperArm005', 'ClawSupport012', [122.575 7.5749999999999886 4], [0 0 1], 7.016709298534876e-15, [-6.0600000000000023 -15.150000000000006 12.625], [-1 -3.061616997868383e-17 -3.061616997868383e-17], 89.999999999999986}
    {'J10', 'Triangle006', 'Link3', [1.8999999999999986 52.674999999999997 6.2319999999999851], [-0.57735026918962584 -0.57735026918962584 0.57735026918962584], 119.99999999999999, [-6.8599999999999994 -6.0600000000000023 -2.5], [0 0 1], 7.016709298534876e-15}
    {'J11', 'Link3', 'ClawSupport012', [86.861999999999995 6.0589999999999975 2.5], [0 0 1], 7.016709298534876e-15, [-16.216999999999999 -32.379000000000005 0.67499999999999716], [-1 -3.061616997868383e-17 -3.061616997868383e-17], 89.999999999999986}
};

%% 1) Bodies
for i = 1:numel(BODIES)
    nm = BODIES{i}{1};
    add_block('sm_lib/Body Elements/File Solid', [mdl '/' nm], 'Position', [1150 40+i*90 1190 80+i*90]);
    setSolid([mdl '/' nm], fullfile(stlDir, BODIES{i}{2}));
end

%% 2) Joints and fixed transforms
for i = 1:numel(JOINTS)
    r = JOINTS{i};
    y = 40 + i*90;
    if strcmp(r{1}, 'fix')
        rt = [mdl '/' r{3} '_mount'];
        add_block('sm_lib/Frames and Transforms/Rigid Transform', rt, 'Position', [850 y 890 y+40]);
        setRT(rt, r{4}, r{5}, r{6});
        connect(mdl, r{2}, 'A', [r{3} '_mount'], 'L');
        connect(mdl, [r{3} '_mount'], 'R', r{3}, 'A');
    else
        j = r{1};
        add_block('sm_lib/Frames and Transforms/Rigid Transform', [mdl '/' j '_in'],  'Position', [750 y 790 y+40]);
        add_block('sm_lib/Joints/Revolute Joint',                 [mdl '/' j],        'Position', [850 y 890 y+40]);
        add_block('sm_lib/Frames and Transforms/Rigid Transform', [mdl '/' j '_out'], 'Position', [950 y 990 y+40]);
        setRT([mdl '/' j '_in'],  r{4}, r{5}, r{6});
        setRT([mdl '/' j '_out'], r{7}, r{8}, r{9});
        connect(mdl, r{2}, 'A', [j '_in'], 'L');
        connect(mdl, [j '_in'], 'R', j, 'L');
        connect(mdl, j, 'R', [j '_out'], 'L');
        connect(mdl, [j '_out'], 'R', r{3}, 'A');
    end
end

%% 3) Motion: J0 turns the base, J1 moves the shoulder, J2 moves the crank (upper arm)
addMotion(mdl, 'J0', 45, 1.0, [600 200]);
addMotion(mdl, 'J1', 15, 1.5, [600 300]);
addMotion(mdl, 'J2', 20, 1.0, [600 400]);

set_param(mdl, 'StopTime', '6');
save_system(mdl, fullfile(here, [mdl '.slx']));
fprintf('\nDone. The whole arm is in "%s". Press Run, then Play in Mechanics Explorer.\n', mdl);


%% ---------- helper functions ----------
function setRT(blk, offset, ax, angDeg)
    set_param(blk, 'TranslationMethod', 'Cartesian', ...
                   'TranslationCartesianOffset', mat2str(offset, 17), ...
                   'TranslationCartesianOffsetUnits', 'mm');
    if angDeg < 1e-6
        set_param(blk, 'RotationMethod', 'None');
        return
    end
    [m, axName, angName] = rotationNames(blk);
    set_param(blk, 'RotationMethod', m, axName, mat2str(ax, 17), angName, num2str(angDeg, 17));
    try
        set_param(blk, [angName 'Units'], 'deg');
    catch
    end
end

function [m, axName, angName] = rotationNames(blk)
    % finds the "Arbitrary Axis" option and its parameter names in this MATLAB version
    persistent cache
    if isempty(cache)
        dp = get_param(blk, 'DialogParameters');
        n  = fieldnames(dp);
        e  = dp.RotationMethod.Enum;
        m  = e{find(contains(e, 'Arbitrary', 'IgnoreCase', true), 1)};
        axName  = n{find(contains(n, 'Arbitrary') & contains(n, 'Axis') & ~contains(n, 'conf') & ~contains(n, 'Unit'), 1)};
        angName = n{find(startsWith(n, 'RotationAngle') & ~contains(n, 'conf') & ~contains(n, 'Unit'), 1)};
        cache = {m, axName, angName};
        fprintf('Rigid Transform rotation: method "%s", axis "%s", angle "%s"\n', m, axName, angName);
    end
    [m, axName, angName] = cache{:};
end

function setSolid(blk, file)
    set_param(blk, 'ExtGeomFileName', file, 'UnitType', 'Custom', 'ExtGeomFileUnits', 'mm');
    set_param(blk, 'InertiaType', 'CalculateFromGeometry', 'BasedOnType', 'Density', ...
                   'Density', '1240', 'DensityUnits', 'kg/m^3');
end

function addMotion(mdl, joint, ampDeg, freq, xy)
    j = [mdl '/' joint];
    set_param(j, 'TorqueActuationMode', 'ComputedTorque', 'MotionActuationMode', 'InputMotion');
    s = [mdl '/' joint '_angle'];
    c = [mdl '/' joint '_toPS'];
    add_block('simulink/Sources/Sine Wave', s, 'Position', [xy(1) xy(2) xy(1)+40 xy(2)+40]);
    set_param(s, 'Amplitude', sprintf('%g*pi/180', ampDeg), 'Frequency', num2str(freq));
    add_block('nesl_utility/Simulink-PS Converter', c, 'Position', [xy(1)+80 xy(2)+5 xy(1)+110 xy(2)+35]);
    try
        set_param(c, 'Unit', 'rad', 'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2');
    catch err
        fprintf(2, 'Could not set %s: %s\nSet it by hand: Units = rad, Filter input, Second-order filtering.\n', c, err.message);
    end
    phS = get_param(s, 'PortHandles');
    phC = get_param(c, 'PortHandles');
    phJ = get_param(j, 'PortHandles');
    add_line(mdl, phS.Outport(1), phC.Inport(1), 'autorouting', 'on');
    q = setdiff([phJ.LConn phJ.RConn], [phJ.LConn(1) phJ.RConn(1)]);   % the q port
    add_line(mdl, [phC.LConn phC.RConn], q(1), 'autorouting', 'on');
end

function connect(mdl, blkA, sideA, blkB, sideB)
    add_line(mdl, portOf([mdl '/' blkA], sideA), portOf([mdl '/' blkB], sideB), 'autorouting', 'on');
end

function h = portOf(blk, side)
    ph = get_param(blk, 'PortHandles');
    switch side
        case 'L', h = ph.LConn(1);
        case 'R', h = ph.RConn(1);
        otherwise
            c = [ph.LConn ph.RConn];
            h = c(1);
    end
end
