function [cfg,motion] = EncoderInputs(c)
% Validate timing and all experimental inputs before running the model.
validateattributes(c.capture_hz,{'double'},{'scalar','positive','integer','finite'});
validateattributes(c.report_hz,{'double'},{'scalar','positive','integer','finite'});
n=c.capture_hz/c.report_hz;
assert(n>=2 && n==fix(n),'Need an integer number of captures per report, at least two.');
validateattributes(c.counts_per_turn,{'double'},{'scalar','positive','finite'});
validateattributes(c.phase,{'double'},{'scalar','>=',0,'<',1});
validateattributes(c.pll_rad_s,{'double'},{'row','numel',2,'positive','finite'});
z=c.pll_rad_s/c.report_hz;
assert(all(4*z+z.^2<4),'Unstable PLL step. Reduce omega or increase report rate.');
cfg=[c.capture_hz n c.counts_per_turn c.phase c.pll_rad_s];
motion=c.motion;
validateattributes(motion,{'double'},{'real','finite','2d','ncols',2});
ticks=motion(:,1)*c.capture_hz;
assert(numel(ticks)>1 && ticks(1)==0 && all(diff(ticks)>0) && ...
    all(abs(ticks-round(ticks))<1e-7) && mod(round(ticks(end)),n)==0, ...
    'Start at zero, align knots to captures and end at a report boundary.');
motion(:,1)=round(ticks)/c.capture_hz;
end
