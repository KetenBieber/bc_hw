function volts = Mg513Pid(ref,rpm,bus,p,h)
% Vehicle linear terms and integral headroom, in signed PWM permille.
persistent last integral
if isempty(last)
    last = rpm;
    integral = 0;
end
e = ref-rpm;
base = p(1)*e - p(3)*(rpm-last)/h + p(4)*ref;
delta = p(2)*h*e;
candidate = min(p(5),max(-p(5),integral+delta));
if base+candidate>1000 && delta>0
    integral = max(integral,1000-base);
elseif base+candidate<-1000 && delta<0
    integral = min(integral,-1000-base);
else
    integral = candidate;
end
last = rpm;
volts = (base+integral)*bus/1000;
end
