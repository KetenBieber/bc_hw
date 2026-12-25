function c = EncoderCase()
% Output-shaft motion, independent of the voltage model and controller.
c.capture_hz = 20000;
c.report_hz = 200;
c.counts_per_turn = 1560;
c.phase = 0.37;                 % initial fraction of one encoder cell
c.pll_rad_s = [80 80];          % integer position, interpolated position
% [time_s, rpm]. Linear between knots, constant between equal values.
c.motion = [0 0; .2 0; .3 1; 1.3 1; 1.7 120; 2.3 120; ...
            2.9 -60; 3.4 -60; 3.6 0; 4.1 0; 4.2 3; 4.8 3; 5 0; 5.3 0];
% [start_s, end_s), scored against instantaneous speed at the report time.
c.windows = [.4 1.3; 1.3 1.7; 1.8 2.3; 2.3 2.9; 3 3.4; 3.6 4.1; 4.2 4.8];
c.labels = ["1 rpm";"Ramp";"120 rpm";"Reversal";"-60 rpm";"Stop";"3 rpm"];
end
