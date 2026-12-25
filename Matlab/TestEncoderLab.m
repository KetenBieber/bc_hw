function TestEncoderLab()
% Independent checks against continuous motion and an exact edge train.
c=EncoderCase();
r=RunEncoderLab(c,false);
fs=c.capture_hz;
n=fs/c.report_hz;
i=n:n:numel(r.count);
truth=interp1(c.motion(:,1),c.motion(:,2),r.capture_s);
assert(max(abs(r.ideal_rpm-truth))<1e-8);
pos=c.phase+cumtrapz(r.capture_s,truth)*c.counts_per_turn/60;
assert(max(abs(pos-r.position_counts))<1e-6);
assert(isequal(floor(r.position_counts),r.count));
assert(abs(r.time_s(1)-(n-1)/fs)<1e-12);
m=diff([r.count(1);r.count(i)]).*fs./[n-1;n*ones(numel(i)-1,1)]*60/c.counts_per_turn;
assert(max(abs(m-r.rpm(:,1)))<1e-9);
assert(~any(r.lost) && all(r.valid(:,2)==r.fresh));
assert(all(isnan(r.rpm(~r.fresh,3))));
assert(all(r.rpm(r.fresh,5)==r.rpm(r.fresh,3)));
assert(all(r.rpm(r.held,5)==r.rpm(find(r.held)-1,5)));
fallback=~r.fresh & ~r.held;
assert(all(r.rpm(fallback,5)==m(fallback)));
low=r.time_s>=.4 & r.time_s<1.3;
assert(any(m(low)==0) && any(m(low)>7) && any(r.held(low)));
assert(max(abs(r.rpm(low,5)-1))<0.002);
assert(all(r.rpm(end,[1 4 5 6])==0));
assert(all(r.rpm(r.time_s>3.1 & r.time_s<3.4,5)<0));
assert(any(~r.valid(r.time_s>2.68 & r.time_s<2.73,6)));
assert(~any(r.valid(1,6:8)));

% An edge every 8 captures gives 12 or 13 steps per report.
c.counts_per_turn=1500;
c.phase=.25;
c.motion=[0 100; .5 100];
c.windows=[0 .5]; c.labels="Uniform";
u=RunEncoderLab(c,false);
assert(all(u.period_ticks==8) && all(u.fresh));
assert(max(abs(u.rpm(:,2:5)-100),[],'all')<1e-9);
assert(max(abs(u.rpm(3:end,6)-100))<1e-9);
assert(abs(u.rpm(end,8)-100)<1e-4);
assert(abs(u.rpm(2,7)-80^2*.005*(u.count(200)-u.count(100))*60/1500)<1e-9);

% Subcell motion cannot be inferred by any estimator before the first edge.
c.motion=[0 .01;.5 .01];
s=RunEncoderLab(c,false);
assert(all(s.count==0) && all(s.rpm(:,5)==0) && ~any(s.valid(:,6)));
assert(all(s.metrics.CommonSamples==0) && all(isnan(s.metrics.CommonRMSE_rpm)));
% Deliberate undersampling: invalid timing gets flagged and falls back to M.
c.capture_hz=1000;
c.report_hz=100;
c.pll_rad_s=[40 40];
c.motion=[0 -80;.5 -80];
v=RunEncoderLab(c,false);
assert(all(v.lost) && ~any(v.fresh) && all(v.rpm(:,5)==v.rpm(:,1)));
disp('EncoderLab checks passed.');
end
