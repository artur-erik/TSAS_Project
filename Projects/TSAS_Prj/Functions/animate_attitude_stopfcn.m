function animate_attitude_stopfcn()
try
    run_ids = Simulink.sdi.getAllRunIDs;
    r = Simulink.sdi.getRun(run_ids(end));
    q_sig = r.getSignalsByName('q');
    q_sig = q_sig(1);

    t = q_sig.Values.Time;
    Q = q_sig.Values.Data;
    if size(Q,2) ~= 4
        Q = squeeze(Q)';
    end

    % Aero.Animation draws a body rotation R as P*R*P, with P swapping the Y and Z axes,
    % so the plain angles would show a mirrored cube. Feed it the mirrored quaternion
    % [q0 -q1 -q3 -q2] (= P*R*P); the drawn cube then shows the true attitude, in the
    % same frame as the inertial axes drawn below.
    Qd = [Q(:,1), -Q(:,2), -Q(:,4), -Q(:,3)];
    [yaw, pitch, roll] = quat2angle(Qd, 'ZYX');
    N = numel(t);
    animData = [t, zeros(N,3), roll, pitch, yaw];

    body.name = 'Satellite';
    body.vertices = [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1] * 0.5;
    body.faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    body.cdata = repmat([0.6 0.6 0.9], size(body.faces,1), 1);

    h = Aero.Animation;
    h.FramesPerSecond = 30;
    h.TimeScaling = 1;
    idx = h.createBody(body, 'Variable');
    h.Bodies{idx}.TimeSeriesSourceType = 'Array6DoF';
    h.Bodies{idx}.TimeSeriesSource = animData;
    h.show();

    % Default chase-camera is sized for aircraft-scale bodies. ViewExtent
    % (not xlim/ylim/zlim) sets the axes data range every frame -- must
    % shrink to our ~1-unit cube or the object renders as a speck
    % regardless of camera distance. Offset sets chase-camera distance;
    % ViewAngle is the field of view (was 3 deg default, tuned for long
    % range -- widened, but not so much it zooms back out).
    h.Camera.ViewExtent = [-2, 2];
    h.Camera.Offset = [-5, -5, -3];
    h.Camera.ViewAngle = 20;
    h.updateCamera(0);

    axLen = 1.5;
    patchHandle = h.Bodies{idx}.PatchHandles(1);
    bodyTransform = get(patchHandle, 'Parent');
    sceneAxes = get(bodyTransform, 'Parent');

    drawAxisTriad(sceneAxes, axLen, '-');
    drawAxisTriad(bodyTransform, axLen, ':');

    rotate3d(h.Figure, 'on');

    h.play();
catch ME
    warning('Attitude animation failed: %s', ME.message);
end
end

function drawAxisTriad(parentHandle, axLen, lineStyle)
colors = [1 0 0; 0 1 0; 0 0 1];
dirs = eye(3);
for k = 1:3
    line('XData', [0, axLen*dirs(k,1)], 'YData', [0, axLen*dirs(k,2)], ...
        'ZData', [0, axLen*dirs(k,3)], 'Color', colors(k,:), ...
        'LineWidth', 2, 'LineStyle', lineStyle, 'Parent', parentHandle);
end
end
