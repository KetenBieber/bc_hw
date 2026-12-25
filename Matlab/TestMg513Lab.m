function TestMg513Lab()
% Independent checks on logged signals. No bench data or connected board.
c = Mg513Case();
r = RunMg513Lab(c,false);
CheckRun(r);
d = r.design;
assert(max(abs(sort(d.rst_poles)-sort(c.poles(:))))<1e-9);
x = exp(-2i*pi*c.pi_hz*c.Ts);
L = (d.pi(1)+d.pi(2)*c.Ts/(1-x))*polyval(fliplr(c.B),x)/polyval(fliplr(c.A),x);
assert(abs(L-exp(1i*deg2rad(c.margin_deg-180)))<1e-10);
assert(all(abs(r.rpm(240,2:3)-100)<1));
% Freeze controllers while changing gain, adding a full sample of delay,
% forcing saturation and injecting alternating sensor error.
plant=c;
plant.B=[0 0.8*c.B];
plant.source='Stress test';
c.events=[0 200 6 0 0;0.3 0 6 0 1;0.305 0 6 0 -1;0.31 0 6 0 0;1 0 6 0 0];
s=RunMg513Lab(c,false,plant);
CheckRun(s);
assert(isequal(s.design,d));
assert(all(s.rpm(2,:)==0) && all(s.rpm(3,:)>0));
assert(all(max(abs(s.pwm_permille))==1000));
% Redesign for the extra delay, not just a plant perturbation.
plant.events=c.events;
q=RunMg513Lab(plant,false);
CheckRun(q);
assert(numel(q.design.S)==3);
disp('MG513 closed-loop tests passed.');
end

function CheckRun(r)
t=r.time_s;
assert(max(abs(diff(t)-r.nominal.Ts))<1e-10 && abs(t(end)-r.nominal.events(end,1))<1e-10);
bus=r.scenario(:,2);
limit=min(bus,max(-bus,r.request_v));
assert(isequal(round(1000*limit./bus),r.pwm_permille));
assert(max(abs(r.volts-r.pwm_permille.*bus/1000),[],'all')<1e-10);
y=filter(r.plant.B,r.plant.A,r.volts+r.scenario(:,3));
assert(max(abs(y-r.rpm),[],'all')<1e-8);
d=r.design;
feedback=y+r.scenario(:,4);
% Independently reproduce the vehicle PID in permille before rounding.
p=r.nominal.pid;
e=r.scenario(:,1)-feedback(:,1);
base=p(1)*e-p(3)*[0;diff(feedback(:,1))]/r.nominal.Ts+p(4)*r.scenario(:,1);
integral=0;
for k=1:numel(t)
    candidate=min(p(5),max(-p(5),integral+p(2)*r.nominal.Ts*e(k)));
    if candidate>integral
        integral=min(candidate,max(integral,1000-base(k)));
    else
        integral=max(candidate,min(integral,-1000-base(k)));
    end
    assert(abs((base(k)+integral)*bus(k)/1000-r.request_v(k,1))<1e-8);
end
for j=2:3
    if j==2
        R=[d.pi(1)+d.pi(2)*r.nominal.Ts -d.pi(1)];
        T=R; S=[1 -1];
    else
        R=d.R; T=d.T; S=d.S;
    end
    cmd=filter(T,1,r.scenario(:,1))-filter(R,1,feedback(:,j))-filter([0 S(2:end)],1,limit(:,j));
    assert(max(abs(cmd-r.request_v(:,j)))<1e-8);
end
end
