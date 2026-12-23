classdef EezyArm < handle
% EezyArm  One command moves the real arm and its 3D model together.
%
%   arm = EezyArm("/dev/ttyACM0");   real arm + 3D model
%   arm = EezyArm("");               3D model only (no Arduino)
%
%   arm.go(20, 30, -15)   base, lower arm, upper arm (deg)
%   arm.grip(1400)        gripper servo number (1000..2000)
%   arm.home              go to 0 0 0
%   arm.off               release the motors (hold the arm first)
%
% base : 0 = straight,  + = left   (seen from behind the arm)
% lower: 0 = vertical,  + = forward
% upper: 0 = level,     + = up
%
% The STL files go in the folder  stl  next to this file.

    properties (SetAccess = private)
        q = [0 0 0]          % current angles [base lower upper] in deg
    end
    properties (Access = private)
        port = []
        tf = struct()        % one hgtransform per part
        ax = []
        moved = false
    end

    methods
        function obj = EezyArm(portName)
            obj.draw();
            if nargin < 1 || strlength(string(portName)) == 0
                disp('Model only, no real arm connected.');
                return
            end
            disp('Connecting: the motors will release for a moment.');
            input('Hold the arm in the home pose (0 0 0), then press Enter: ', 's');
            obj.port = serialport(portName, 9600, 'Timeout', 15);
            configureTerminator(obj.port, 'LF');
            pause(3);
            flush(obj.port);
            obj.home();
        end

        function home(obj)
            obj.go(0, 0, 0);
        end

        function go(obj, b, s, e)
            goal = [b s e];
            n = max(1, ceil(max(abs(goal - obj.q)) / 0.3));
            for k = 0:n
                if ~EezyArm.isSafe(obj.q + (k/n) * (goal - obj.q))
                    fprintf(2, 'Refused: the arm would hit itself or the table on the way.\n');
                    return
                end
            end
            start = obj.q;
            if ~isempty(obj.port)
                writeline(obj.port, sprintf('m %.1f %.1f %.1f', goal));
                if ~obj.moved, pause(0.5); obj.moved = true; end
            end
            T = n * 0.014;                      % the Arduino needs about this long
            t0 = tic;
            while toc(t0) < T
                obj.show(start + (toc(t0)/T) * (goal - start));
            end
            obj.show(goal);
            if ~isempty(obj.port)
                reply = obj.answer();
                if ~startsWith(reply, "OK")
                    obj.show(start);
                    error('EezyArm:reply', 'The arm did not confirm the move. It said: "%s"', reply);
                end
            end
            obj.q = goal;
        end

        function grip(obj, us)
            if isempty(obj.port), disp('No real arm connected.'); return, end
            writeline(obj.port, sprintf('g %d', round(us)));
            disp(obj.answer());
        end

        function off(obj)
            if isempty(obj.port), return, end
            input('Hold the arm, then press Enter to release the motors: ', 's');
            writeline(obj.port, 'x');
            disp(obj.answer());
            obj.moved = false;
        end
    end

    methods (Access = private)
        function reply = answer(obj)
            reply = readline(obj.port);
            if isempty(reply), reply = "no answer"; else, reply = strtrim(reply); end
        end

        function draw(obj)
            folder = fullfile(fileparts(mfilename('fullpath')), 'stl');
            f = figure('Name', 'EEZYbotARM', 'Color', 'w');
            obj.ax = axes(f);
            hold(obj.ax, 'on');
            P = EezyArm.parts();
            for i = 1:size(P, 1)
                TR = stlread(fullfile(folder, P{i,2}));
                V = [TR.Points, ones(size(TR.Points,1), 1)] * P{i,3}';
                if any(strcmp(P{i,1}, {'013', '014'})), c = [0.15 0.3 0.85]; else, c = [0.6 0.62 0.65]; end
                h = hgtransform(obj.ax);
                patch('Faces', TR.ConnectivityList, 'Vertices', V(:,1:3), 'FaceColor', c, ...
                      'EdgeColor', 'none', 'Parent', h);
                obj.tf.(['p' P{i,1}]) = h;
            end
            axis(obj.ax, 'equal');
            axis(obj.ax, [-220 320 -120 330 0 260]);
            grid(obj.ax, 'on');
            view(obj.ax, -70, 20);
            camlight(obj.ax, 'headlight');
            xlabel(obj.ax, 'x (mm)'); ylabel(obj.ax, 'y (mm)'); zlabel(obj.ax, 'z (mm)');
            obj.show(obj.q);
        end

        function show(obj, q)
            M = EezyArm.poses(q);
            names = fieldnames(M);
            for i = 1:numel(names)
                obj.tf.(names{i}).Matrix = M.(names{i});
            end
            title(obj.ax, sprintf('base %.0f°   lower %.0f°   upper %.0f°', q));
            drawnow limitrate
        end
    end

    methods (Static)
        function ok = isSafe(q)
            % same limits as ARM_deg.ino
            b = q(1); s = q(2); e = q(3);
            wrist = 70 + 80*cosd(s) + 80*sind(e);
            ok = abs(b) <= 45 && s >= -10 && s <= 55 && e >= -70 && e <= 34 && ...
                 e >= -44 - s && e <= 54 - s && wrist > 40;
        end

        function M = poses(q)
            % motion of every part from its home place (4x4, mm)
            s = q(2); e = q(3);
            A = [41.511 30.4];  B0 = [5.411 47.63];          % pivots on part 001 (y z)
            ds = [sind(s) cosd(s)];                          % lower arm direction
            de = [cosd(e) sind(e)];                          % upper arm direction
            E1 = A + 80*ds;     E0 = A + [0 80];             % elbow now / at home
            C1 = A - 35*de;     C0 = A - [35 0];             % end of the crank
            W1 = E1 + 80*de;    W0 = E0 + [80 0];            % wrist
            d3 = [10.155 17.23];                             % elbow to front pin of the triangle
            base = EezyArm.shift([47.812 50.5 31]) * EezyArm.turnZ(q(1));
            on1  = base * EezyArm.shift([-26.26 -41.511 8.5]);
            M.p010 = eye(4);
            M.p011 = base * EezyArm.shift([-36.36 -36.36 0]);
            M.p001 = on1;
            M.p004 = on1 * EezyArm.swing(-s, A,  A);
            M.p002 = on1 * EezyArm.swing( e, A,  A);
            M.p005 = on1 * EezyArm.swing( e, E0, E1);
            M.pL1  = on1 * EezyArm.swing(-s, C0, C1);
            M.pL2  = on1 * EezyArm.swing(-s, B0, B0);
            M.pL3  = on1 * EezyArm.swing( e, E0 + d3, E1 + d3);
            M.p006 = on1 * EezyArm.swing( 0, E0, E1);
            M.p012 = on1 * EezyArm.swing( 0, W0, W1);
            M.p013 = M.p012;
            M.p014 = M.p012;
        end

        function T = swing(a, p0, p1)
            % turn by a (deg) about x, moving the pivot p0 to p1 (y z)
            R = [cosd(a) -sind(a); sind(a) cosd(a)];
            T = eye(4);
            T(2:3,2:3) = R;
            T(2:3,4) = p1(:) - R * p0(:);
        end

        function T = shift(v)
            T = eye(4);
            T(1:3,4) = v(:);
        end

        function T = turnZ(a)
            T = eye(4);
            T(1:2,1:2) = [cosd(a) -sind(a); sind(a) cosd(a)];
        end

        function P = parts()
            % name, STL file, place at home (4x4, mm)
            P = {
    '010', 'EBA_01.00.010_basement.STL', eye(4);
    '011', 'EBA_01.00.011_round_plate.STL', eye(4);
    '001', 'EBA_01.00.001.STL', [1.000000 0.000000 0.000000 0.000000; 0.000000 1.000000 0.000000 0.000000; 0.000000 0.000000 1.000000 0.000000; 0 0 0 1];
    '004', 'EBA_01.00.004_forward_drive_arm.STL', [0.000000 -1.000000 0.000000 46.450000; -0.031250 0.000000 -0.999512 49.319019; 0.999512 0.000000 -0.031250 23.065418; 0 0 0 1];
    '002', 'EBA_01.00.002_vertical_drive_arm.STL', [0.000000 0.000000 1.000000 9.800000; 1.000000 0.000000 0.000000 1.461000; 0.000000 1.000000 0.000000 23.835000; 0 0 0 1];
    '005', 'EBA_01.00.005_horizontal_arm.STL', [0.000000 0.000000 1.000000 24.750000; 1.000000 0.000000 0.000000 -1.064000; 0.000000 1.000000 0.000000 102.825000; 0 0 0 1];
    'L1', 'EBA_01.00.003_link.STL', [0.000000 0.000000 1.000000 17.300000; 0.000000 -1.000000 0.000000 12.571000; 1.000000 0.000000 0.000000 23.540000; 0 0 0 1];
    'L2', 'EBA_01.00.003_link.STL', [0.000000 0.000000 1.000000 42.200000; 0.000000 -1.000000 0.000000 11.471000; 1.000000 0.000000 0.000000 40.770000; 0 0 0 1];
    'L3', 'EBA_01.00.003_link.STL', [0.000000 0.000000 1.000000 38.200000; 1.000000 0.000000 0.000000 44.806000; 0.000000 1.000000 0.000000 121.570000; 0 0 0 1];
    '006', 'EBA_01.00.006_triangular_link.STL', [-1.000000 0.000000 0.000000 42.600000; 0.000000 1.000000 0.000000 -1.009000; 0.000000 0.000000 -1.000000 133.862000; 0 0 0 1];
    '012', 'EBA_01.00.012_R01_claw_support.STL', [0.000000 -1.000000 0.000000 41.375000; 1.000000 0.000000 0.000000 115.451000; 0.000000 0.000000 1.000000 95.250000; 0 0 0 1];
    '013', 'EBA_01.00.013_R01_right_finger.STL', [0.000000 1.000000 0.000000 9.168000; -1.000000 0.000000 0.000000 183.511000; 0.000000 0.000000 1.000000 99.750000; 0 0 0 1];
    '014', 'EBA_01.00.014_R01_left_finger.STL', [0.000000 1.000000 0.000000 34.175000; -1.000000 0.000000 0.000000 183.511000; 0.000000 0.000000 1.000000 99.750000; 0 0 0 1]
            };
        end
    end
end
