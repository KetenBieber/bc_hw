function p = Mg513Parameters(c,d)
% Parameters embedded in the SLX workspace, or overridden for one simulation.
Mg513Plant(c.A,c.B);
e = c.events;
validateattributes(e,{'double'},{'2d','real','finite','ncols',5});
assert(size(e,1)>1 && e(1,1)==0 && all(diff(e(:,1))>0) && ...
    all(abs(e(:,1)/c.Ts-round(e(:,1)/c.Ts))<1e-8),'Use increasing 5 ms event times from zero.');
assert(all(e(:,3)>0) && all(abs(e(:,2))<=280),'Invalid supply or reference.');
p.h = c.Ts;
p.stim = e;
p.stim(:,1) = round(e(:,1)/p.h)*p.h;
p.pid_gains = c.pid;
p.pi_r = [d.pi(1)+d.pi(2)*p.h -d.pi(1)];
p.rst_r = d.R;
p.rst_t = d.T;
p.rst_history = -d.S(2:end);
% Discrete Transfer Fcn uses descending z powers. Pad the denominator
% to the common degree and strip leading zero coefficients of the numerator.
p.den = [c.A zeros(1,max(0,numel(c.B)-numel(c.A)))];
p.num = c.B(find(c.B,1):end);
p.num = [p.num zeros(1,max(0,numel(c.A)-numel(c.B)))];
end
