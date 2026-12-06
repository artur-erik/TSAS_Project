function h = run_tsas_live(port, opts)
%RUN_TSAS_LIVE  Continuous live TSAS run: EK-RA4E2 pots + button -> q_ref -> System_simulation_v4_mini.
%
%   run_tsas_live("COM7")   board on COM7 (J-Link virtual COM port, debug USB J10)
%   run_tsas_live("sim")    on-screen stand-in for the board (two sliders + button)
%   run_tsas_live("none")   no input (scripted tests through h.feedLine)
%   h = run_tsas_live(...)  returns h.feedLine(line), h.state(), h.close(), h.fig
%
%   Board line, about 20 per second, 115200 8N1:   ANG=<0..100>,DST=<0..100>,BTN=<count>
%     ANG  pot on A0, percent -> heading psi = 3.6*ANG deg (0 = local north, towards +Z;
%          clockwise towards east)
%     DST  pot on A1, percent -> arc distance delta = 1.8*DST deg (100 % = opposite point)
%     BTN  number of button presses since reset; a change commits the previewed point
%
%   The model runs non-stop (stop time inf), paced to real time by its rt_pacer block.
%   Turning the pots only moves the preview; each press sends a new q_ref to the running
%   model (also mid-slew). Close the animation window to stop.

arguments
    port (1,1) string = "COM7"
    opts.Model (1,1) string = "System_simulation_v4_mini"
    opts.Baud (1,1) double = 115200
    opts.ViewRate (1,1) double = 15   % live view target rate [Hz]; lowered if the sim falls behind
end

%% ---------------------------------------------------------------- setup
root = fileparts(fileparts(mfilename('fullpath')));
openProjectIfNeeded(root);
cd(root);                                     % model InitFcn uses a relative path
P = loadParams(root);
mdl = char(opts.Model);
qrefBlk = [mdl '/q_ref_cmd'];
quatBlk = [mdl '/Quaternion Integrator'];
load_system(mdl);
if ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    set_param(mdl, 'SimulationCommand', 'stop');
end
assert(getSimulinkBlockHandle(qrefBlk) > 0, 'Block %s not found (rename the q_ref Constant to q_ref_cmd).', qrefBlk);

% ---- shared state (nested functions read and write it)
S = struct();
S.qgoal = P.q_init(:).' / norm(P.q_init);     % last committed goal
S.p0 = boresight(S.qgoal);                      % goal direction (body +X of the goal attitude)
S.psi = 0; S.delta = 0; S.p1 = S.p0; S.tdir = [0 0 1]; S.pole = false;
S.ang = 0; S.dst = 0; S.count = []; S.commits = 0;
S.lines = 0; S.bad = 0; S.link = "waiting"; S.lastLine = -inf;
S.q = S.qgoal; S.simTime = 0; S.rtf = NaN; S.err = 0; S.rto = [];
S.hist = zeros(0, 2); S.nTick = 0; S.drawEvery = 1; S.closing = false; S.drawnPreview = [];
set_param(qrefBlk, 'Value', mat2str(S.qgoal(:), 17));
t0 = tic;

G = buildView();
sp = []; standIn = [];
switch lower(port)
    case "sim",  standIn = boardStandIn(@onLine);
    case "none"
    otherwise,   sp = openSerial(port, opts.Baud);
end
updatePreview();
viewTimer = timer('ExecutionMode', 'fixedRate', 'Period', round(1000/opts.ViewRate)/1000, ...
    'BusyMode', 'drop', 'TimerFcn', @(~,~) onTick(), 'Name', 'TSAS_live_view');
set_param(mdl, 'SimulationCommand', 'start');
start(viewTimer);

h = struct('feedLine', @onLine, 'state', @getState, 'close', @closeAll, 'fig', G.fig, 'model', mdl);

    function s = getState(), s = S; end

%% ---------------------------------------------------------------- input
    function onLine(line)
        v = parseLine(line);
        if isempty(v), S.bad = S.bad + 1; return; end
        S.lines = S.lines + 1; S.link = "ok"; S.lastLine = toc(t0);
        S.ang = v(1); S.dst = v(2);
        updatePreview();
        if isempty(S.count)                     % first line: baseline, no commit
            S.count = v(3);
        else
            n = mod(v(3) - S.count, 65536);
            S.count = v(3);
            if n > 0 && n < 1000
                for k = 1:min(n, 5), commitPreview(); end   % one commit per press
            end
        end
    end

    function updatePreview()
        S.psi = 3.6 * S.ang;
        S.delta = 1.8 * S.dst;
        [S.p1, S.tdir, S.pole] = previewPoint(S.p0, S.psi, S.delta);
    end

    function commitPreview()
        d = deg2rad(S.delta);
        if d > 0
            a = cross(S.p0, S.tdir); a = a / norm(a);
            qrot = [cos(d/2), sin(d/2) * a];
            qnew = qmul(qrot, S.qgoal);             % rotation applied in the inertial frame
            S.qgoal = qnew / norm(qnew);
        end
        set_param(qrefBlk, 'Value', mat2str(S.qgoal(:), 17));
        S.p0 = boresight(S.qgoal);
        S.commits = S.commits + 1;
        updatePreview();
    end

    function sp = openSerial(portName, baud)
        sp = serialport(portName, baud, 'Timeout', 1);
        configureTerminator(sp, "LF");              % "\r\n" lines: the "\r" is trimmed
        flush(sp);
        configureCallback(sp, "terminator", @onSerial);
        sp.ErrorOccurredFcn = @(~, evt) setLink("lost: " + string(evt.Message));
    end

    function onSerial(src, ~)
        try
            onLine(readline(src));
        catch ME
            setLink("error: " + string(ME.message));
        end
    end

    function setLink(msg), S.link = msg; end

%% ---------------------------------------------------------------- live view
    function onTick()
        if S.closing || ~isvalid(G.fig), return; end
        try
            st = get_param(mdl, 'SimulationStatus');
            running = any(strcmp(st, {'running', 'paused'}));
            if running
                if isempty(S.rto), S.rto = get_param(quatBlk, 'RuntimeObject'); end
                % Integrator state, not the output port (output buffers are reused)
                q = S.rto.ContStates.Data(:).';
                if norm(q) > 0.5, S.q = q / norm(q); end
                S.simTime = get_param(mdl, 'SimulationTime');
                S.hist(end+1, :) = [toc(t0), S.simTime];
                S.hist(S.hist(:,1) < S.hist(end,1) - 5, :) = [];
                if size(S.hist, 1) > 5
                    S.rtf = diff(S.hist([1 end], 2)) / diff(S.hist([1 end], 1));
                end
            else
                S.rto = [];
            end
            if S.link == "ok" && toc(t0) - S.lastLine > 1, S.link = "no data"; end
            b = boresight(S.q);
            S.err = atan2d(norm(cross(b, S.p0)), dot(b, S.p0));
            S.nTick = S.nTick + 1;
            if mod(S.nTick, round(opts.ViewRate)) == 0 && running && ~isnan(S.rtf)
                if S.rtf < 0.98, S.drawEvery = min(S.drawEvery + 1, 6);      % solver first
                elseif S.rtf > 0.995 && S.drawEvery > 1, S.drawEvery = S.drawEvery - 1;
                end
            end
            if mod(S.nTick, S.drawEvery) == 0 || ~running
                drawView(running, st);
            end
        catch ME
            if isvalid(G.fig), G.readout.String = "view error: " + ME.message; end
        end
    end

    function drawView(running, st)
        % Rotate the cube with the true body-to-inertial matrix. (Aero.Body/move would draw
        % the body in a frame with Y and Z swapped, so the cube would not line up with the
        % goal markers, which are drawn in the inertial frame.)
        G.bodyTf.Matrix = [quat2R(S.q), zeros(3, 1); 0 0 0 1];
        pv = [S.p0, S.p1, S.delta];
        if ~isequal(pv, S.drawnPreview)
            r = G.R;
            set(G.goal, 'XData', r*S.p0(1), 'YData', r*S.p0(2), 'ZData', r*S.p0(3));
            set(G.goalLine, 'XData', [0 r*S.p0(1)], 'YData', [0 r*S.p0(2)], 'ZData', [0 r*S.p0(3)]);
            set(G.prev, 'XData', r*S.p1(1), 'YData', r*S.p1(2), 'ZData', r*S.p1(3));
            arc = r * arcPoints(S.p0, S.tdir, deg2rad(S.delta));
            set(G.arc, 'XData', arc(:,1), 'YData', arc(:,2), 'ZData', arc(:,3));
            S.drawnPreview = pv;
        end
        if mod(S.nTick, 3 * S.drawEvery) == 0 || ~running
            if S.pole, poleTxt = "  (pole: north = +X)"; else, poleTxt = ""; end
            if running, simTxt = sprintf('%.1f s', S.simTime); else, simTxt = string(st); end
            if isempty(S.count), cnt = 0; else, cnt = S.count; end
            G.readout.String = sprintf(['%s = %5.1f%s   %s = %5.1f%s%s\n' ...
                'pointing error = %7.3f%s     presses = %d   commits = %d\n' ...
                'real-time factor = %4.2f   sim time = %s   link: %s (lines %d, bad %d)'], ...
                char(968), S.psi, char(176), char(948), S.delta, char(176), poleTxt, ...
                S.err, char(176), cnt, S.commits, S.rtf, simTxt, S.link, S.lines, S.bad);
        end
        drawnow limitrate
    end

    function G = buildView()
        % Same cube body and camera as animate_attitude_stopfcn.m, driven live
        body.name = 'Satellite';
        body.vertices = [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1] * 0.5;
        body.faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
        body.cdata = repmat([0.6 0.6 0.9], size(body.faces, 1), 1);
        A = Aero.Animation;
        idx = A.createBody(body, 'Variable');
        A.show();
        A.Camera.ViewExtent = [-2, 2];
        A.Camera.Offset = [-5, -5, -3];
        A.Camera.ViewAngle = 20;
        A.updateCamera(0);
        G.anim = A; G.body = A.Bodies{idx}; G.fig = A.Figure;
        G.fig.Name = 'TSAS live'; G.fig.CloseRequestFcn = @(~,~) closeAll();
        bodyTransform = get(G.body.PatchHandles(1), 'Parent');
        sceneAxes = get(bodyTransform, 'Parent');
        G.bodyTf = bodyTransform;
        axLen = 1.5; G.R = 1.6;
        triad(sceneAxes, axLen, '-');               % inertial axes (solid)
        triad(bodyTransform, axLen, ':');           % body axes (dotted), body +X = boresight
        G.goalLine = line(sceneAxes, nan, nan, nan, 'Color', [0.85 0.1 0.1], 'LineWidth', 1.5);
        G.goal = line(sceneAxes, nan, nan, nan, 'Marker', 'o', 'MarkerSize', 10, ...
            'MarkerFaceColor', [0.85 0.1 0.1], 'Color', 'k', 'LineStyle', 'none');
        G.arc = line(sceneAxes, nan, nan, nan, 'Color', [0.95 0.55 0], 'LineStyle', '--', 'LineWidth', 1.5);
        G.prev = line(sceneAxes, nan, nan, nan, 'Marker', 'o', 'MarkerSize', 12, 'LineWidth', 2, ...
            'Color', [0.95 0.55 0], 'LineStyle', 'none');
        G.readout = uicontrol(G.fig, 'Style', 'text', 'Units', 'normalized', ...
            'Position', [0 0 1 0.12], 'FontName', 'Consolas', 'FontSize', 10, ...
            'HorizontalAlignment', 'left', 'BackgroundColor', 'w', 'String', 'starting...');
        rotate3d(G.fig, 'on');
    end

%% ---------------------------------------------------------------- cleanup
    function closeAll()
        if S.closing, return; end
        S.closing = true;
        try, stop(viewTimer); delete(viewTimer); catch, end
        try
            if ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
                set_param(mdl, 'SimulationCommand', 'stop');
            end
        catch
        end
        try, if ~isempty(sp), configureCallback(sp, "off"); delete(sp); end, catch, end
        try, if ~isempty(standIn), standIn.close(); end, catch, end
        try, delete(G.anim); catch, end
        try, delete(G.fig); catch, end
    end
end

%% ==================================================================== helpers
function openProjectIfNeeded(root)
try
    p = currentProject;
    if strcmp(strrep(p.RootFolder, '\', '/'), strrep(root, '\', '/')), return; end
catch
end
openProject(fullfile(root, 'TSAS_prj.prj'));
end

function P = loadParams(root)
run(fullfile(root, 'Functions', 'init_project.m'));     % runs in this function's workspace
P = struct('q_init', q_init);                              %#ok<NODEF>
end

function v = parseLine(line)
% "ANG=37.5,DST=52,BTN=3" -> [37.5 52 3]; [] if malformed or out of range
v = [];
tok = regexp(strtrim(char(line)), '^ANG=([\d.]+),DST=([\d.]+),BTN=(\d+)$', 'tokens', 'once');
if isempty(tok), return; end
x = str2double(tok);
if any(isnan(x)) || any(x(1:2) < 0 | x(1:2) > 100) || x(3) > 65535, return; end
v = x;
end

function [p1, t, pole] = previewPoint(p0, psi, delta)
% Heading psi from local north (towards +Z) clockwise towards east, arc distance delta [deg]
pole = abs(p0(3)) > 0.999;
if pole, ref = [1 0 0]; else, ref = [0 0 1]; end         % near the pole, +X stands in for north
e = cross(ref, p0); e = e / norm(e);
n = cross(p0, e);
t = cosd(psi) * n + sind(psi) * e;
p1 = cosd(delta) * p0 + sind(delta) * t;
end

function pts = arcPoints(p0, t, d)
s = linspace(0, d, max(2, ceil(d / deg2rad(3))));
pts = cos(s).' * p0 + sin(s).' * t;
end

function b = boresight(q)
% Body +X in the inertial frame; q = [q0 q1 q2 q3] maps body to inertial
b = [q(1)^2 + q(2)^2 - q(3)^2 - q(4)^2, 2*(q(2)*q(3) + q(1)*q(4)), 2*(q(2)*q(4) - q(1)*q(3))];
b = b / norm(b);
end

function R = quat2R(q)
% Body-to-inertial rotation matrix, scalar-first Hamilton quaternion (columns = body axes)
q0 = q(1); q1 = q(2); q2 = q(3); q3 = q(4);
R = [q0^2+q1^2-q2^2-q3^2, 2*(q1*q2-q0*q3),     2*(q1*q3+q0*q2);
     2*(q1*q2+q0*q3),     q0^2-q1^2+q2^2-q3^2, 2*(q2*q3-q0*q1);
     2*(q1*q3-q0*q2),     2*(q2*q3+q0*q1),     q0^2-q1^2-q2^2+q3^2];
end

function r = qmul(p, q)
% Hamilton product, scalar first
r = [p(1)*q(1) - p(2:4)*q(2:4).', p(1)*q(2:4) + q(1)*p(2:4) + cross(p(2:4), q(2:4))];
end

function triad(parent, axLen, style)
c = [1 0 0; 0 1 0; 0 0 1];
for k = 1:3
    line('XData', [0 axLen*c(k,1)], 'YData', [0 axLen*c(k,2)], 'ZData', [0 axLen*c(k,3)], ...
        'Color', c(k,:), 'LineWidth', 2, 'LineStyle', style, 'Parent', parent);
end
end

function sb = boardStandIn(sink)
% On-screen stand-in for the EK-RA4E2: two sliders (percent) + user switch, 20 lines/s
fig = uifigure('Name', 'EK-RA4E2 stand-in', 'Position', [1080 420 360 230]);
uilabel(fig, 'Text', 'A0 - angle [%]', 'Position', [20 190 200 22]);
s1 = uislider(fig, 'Limits', [0 100], 'Position', [20 175 320 3]);
uilabel(fig, 'Text', 'A1 - distance [%]', 'Position', [20 120 200 22]);
s2 = uislider(fig, 'Limits', [0 100], 'Position', [20 105 320 3]);
cnt = 0;
uibutton(fig, 'Text', 'User switch', 'Position', [20 25 150 32], 'ButtonPushedFcn', @(~,~) press());
tm = timer('ExecutionMode', 'fixedRate', 'Period', 0.05, 'BusyMode', 'drop', ...
    'TimerFcn', @(~,~) tick(), 'Name', 'TSAS_board_standin');
start(tm);
fig.CloseRequestFcn = @(~,~) closeSB();
sb = struct('close', @closeSB);
    function press(), cnt = mod(cnt + 1, 65536); end
    function tick()
        if isvalid(fig), sink(sprintf('ANG=%.1f,DST=%.1f,BTN=%d\r\n', s1.Value, s2.Value, cnt)); end
    end
    function closeSB()
        try, stop(tm); delete(tm); catch, end
        try, delete(fig); catch, end
    end
end
