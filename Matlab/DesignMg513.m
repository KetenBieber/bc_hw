function d = DesignMg513(c)
% Discrete PI by frequency matching, RST by polynomial pole placement.
[A,B] = Mg513Plant(c.A,c.B);
h = c.Ts;
assert(isscalar(h) && h==0.005,'Baseline PID is configured for 5 ms.');
assert(c.pi_hz>0 && c.pi_hz<0.5/h && c.margin_deg>0 && c.margin_deg<180);
x = exp(-2i*pi*c.pi_hz*h);
g = polyval(fliplr(B),x)/polyval(fliplr(A),x);
target = exp(1i*deg2rad(c.margin_deg-180))/g;
integ = h/(1-x);
ki = imag(target)/imag(integ);
kp = real(target-ki*integ);
assert(all(isfinite([kp ki])) && kp>=0 && ki>0, ...
    'PI target infeasible. Change pi_hz or margin_deg.');
d.pi = [kp ki]; % V/rpm, V/(rpm*s)
d.pi_poles = Check(A,B,[1 -1],[kp+ki*h -kp]);

% Solve (1-x) A S0 + B R = P with S0(0)=1.
% Trailing zeros of P correspond to additional poles at z=0.
F = conv(A,[1 -1]);
m = numel(F)-1;
n = numel(B)-1;
N = m+n-1;
assert(isvector(c.poles) && ~isempty(c.poles) && numel(c.poles)<=N && ...
    all(abs(c.poles)<1) && isreal(poly(c.poles)),'Invalid RST poles.');
P = [poly(c.poles) zeros(1,N-numel(c.poles))];
M = zeros(N+1);
for k=1:n
    M(k:k+m,k) = F;
end
for k=1:m
    M(k:k+n,n+k) = B;
end
assert(rcond(M)>eps,'Non-coprime or numerically singular RST design.');
v = (M\P.').';
d.S = conv(v(1:n),[1 -1])/v(1);
d.R = v(n+1:end)/v(1);
d.T = sum(d.R); % unity DC tracking
d.rst_poles = Check(A,B,d.S,d.R);
assert(norm(M*v.'-P.',inf)<1e-9,'Pole placement residual too large.');

% PID derivative on measurement. Linear check at nominal bus voltage.
assert(numel(c.pid)==5 && all(isfinite(c.pid)) && c.pid(5)>=0);
assert(isscalar(c.nominal_v) && isfinite(c.nominal_v) && c.nominal_v>0);
kd = c.pid(3)/h;
r = [c.pid(1)+c.pid(2)*h+kd -c.pid(1)-2*kd kd];
d.pid_poles = Poles(A,B,[1 -1],r*c.nominal_v/1000);
if any(abs(d.pid_poles)>=1)
    warning('Baseline PID is not linearly stable at the nominal bus voltage.');
end
end

function p = Check(A,B,S,R)
p = Poles(A,B,S,R);
assert(all(abs(p)<1),'Unstable design. Revisit controller targets.');
end

function p = Poles(A,B,S,R)
f = conv(A,S);
g = conv(B,R);
len = max(numel(f),numel(g));
p = roots([f zeros(1,len-numel(f))]+[g zeros(1,len-numel(g))]);
end
