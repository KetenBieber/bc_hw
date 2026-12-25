function r = RunEncoderLab(c,show_plot)
% Compare block-end estimates with simultaneous ideal shaft speed.
if nargin<1, c=EncoderCase(); end
if nargin<2, show_plot=true; end
[cfg,motion]=EncoderInputs(c);
names=["M";"T fresh";"M/T fresh";"T hold";"M/T vehicle";"Interpolation";"PLL";"Interp + PLL"];
win=c.windows;
labels=string(c.labels(:));
validateattributes(win,{'double'},{'finite','real','2d','ncols',2});
assert(numel(labels)==size(win,1) && all(win(:,1)>=0 & win(:,1)<win(:,2) & ...
    win(:,2)<=motion(end,1)),'Check windows and their labels.');
mdl='EncoderLab';
load_system(mdl);
in=Simulink.SimulationInput(mdl);
in=in.setVariable('cfg',cfg,'Workspace',mdl);
in=in.setVariable('motion',motion,'Workspace',mdl);
in=in.setModelParameter('FixedStep',num2str(1/cfg(1),17), ...
    'StopTime',num2str(motion(end,1)-1/cfg(1),17));
o=sim(in);
idx=cfg(2):cfg(2):numel(o.tout);
assert(numel(idx)==round(motion(end,1)*c.report_hz),'Incomplete capture.');
r.config=c;
r.names=names;
r.capture_s=o.tout;
r.position_counts=o.cells(:,1);
r.count=o.cells(:,2);
r.ideal_rpm=o.truth;
r.time_s=(idx'-1)/cfg(1);
r.true_rpm=o.truth(idx);
r.rpm=Reports(o.speeds,idx);
r.error_rpm=r.rpm-r.true_rpm;
r.valid=isfinite(r.rpm);
meta=Reports(o.status,idx);
r.fresh=logical(meta(:,1)); r.held=logical(meta(:,2)); r.lost=logical(meta(:,3));
r.fraction=meta(:,4); r.period_ticks=meta(:,5);
r.metrics=Score("All",names,r.error_rpm);
r.segments=cell(numel(labels),1);
for j=1:numel(labels)
    k=r.time_s>=win(j,1) & r.time_s<win(j,2);
    assert(any(k),'Each window must contain at least one report.');
    r.segments{j}=Score(labels(j),names,r.error_rpm(k,:));
end
r.segments=vertcat(r.segments{:});
if show_plot
    disp(r.metrics)
    PlotEncoderLab(r,win(1,:));
end
end

function y = Reports(a,idx)
% Matrix-valued MATLAB Function outputs log as [1, channels, samples].
if ndims(a)==3
    y=reshape(a(:,:,idx),[],numel(idx)).';
else
    y=a(idx,:);
end
end

function scores = Score(label,names,e)
% Raw methods may be sparse. Report coverage and a same-instant comparison.
valid=isfinite(e);
common=all(valid,2);
scores=table(repmat(label,numel(names),1),names,sum(valid)',100*mean(valid)', ...
    mean(e,1,'omitnan')',mean(abs(e),1,'omitnan')',sqrt(mean(e.^2,1,'omitnan'))', ...
    repmat(nnz(common),numel(names),1),sqrt(mean(e(common,:).^2,1))', ...
    'VariableNames',{'Window','Method','Samples','Coverage_pct','Bias_rpm', ...
    'MAE_rpm','RMSE_rpm','CommonSamples','CommonRMSE_rpm'});
end
