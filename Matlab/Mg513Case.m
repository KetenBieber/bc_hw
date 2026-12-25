function c = Mg513Case()
% Edit here. All example plant values are hypothetical, in rpm/V and seconds.
c.source = 'Illustrative plant only';
c.Ts = 0.005;                      % vehicle controller period [s]
gain = 25;
tau = 0.16;
extra_delay = 0;
a = exp(-c.Ts/tau);
% G = B(q^-1)/A(q^-1), including the first strictly causal sample.
c.A = [1 -a];
c.B = [zeros(1,1+extra_delay) gain*(1-a)];
c.pi_hz = 3;                       % target unity gain frequency
c.margin_deg = 65;                 % target phase margin there
c.poles = exp(-c.Ts./[0.050 0.030]); % desired RST closed-loop poles
c.pid = [12 10 0.1 3.2 200];      % Kp Ki Kd Kv Imax in permille units
c.nominal_v = 12;
% Columns: time [s], reference [rpm], bus [V], plant input disturbance [V],
% additive measurement error [rpm]. Each row is held until the next.
c.events = [
    0    0    12    0      0
    0.2  100  12    0      0
    1.2  100  12   -1      0
    2.0  100  12    0      0
    2.6  100   9    0      0
    3.2 -100   9    0      0
    4.2    0   9    0      0
    5.0    0   9    0      0];
end
