function lag = tsas_pacer_step(t, rate)
%TSAS_PACER_STEP  Wall-clock pacing for a live TSAS run (called by the rt_pacer block).
%   lag = tsas_pacer_step(t, rate) keeps simulation time t equal to rate * wall-clock time
%   since the start of the run.
%   - Simulation ahead of real time: pause (this also lets MATLAB timers and the serial
%     callback run).
%   - Behind after a short interruption: no pause, so the simulation catches up.
%   - More than 0.25 s behind (long stall): re-anchor instead of fast-forwarding.
%   Returns the lag in seconds (positive = simulation behind real time).
%
%   Simulink's own pacing (EnablePacing) loses the time of every MATLAB callback and stays
%   below real time while a live view is updating; this pacer catches up.
persistent wall0 sim0
if isempty(wall0) || t <= 0 || t < sim0
    wall0 = tic; sim0 = t;
end
ahead = (t - sim0) / rate - toc(wall0);
if ahead > 0.001
    pause(ahead);
elseif ahead < -0.25
    wall0 = tic; sim0 = t;
end
lag = max(0, -ahead);
end
