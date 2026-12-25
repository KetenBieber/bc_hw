function result = RunMg513Lab(c,show_plot,plant)
% Run with nominal design c and optional independent simulation plant.
if nargin<1, c=Mg513Case(); end
if nargin<2, show_plot=true; end
if nargin<3, plant=c; end
d = DesignMg513(c);
assert(plant.Ts==c.Ts,'Plant and controller rates must match.');
trial = c;
trial.A = plant.A;
trial.B = plant.B;
p = Mg513Parameters(trial,d);
mdl='Mg513Lab';
load_system(mdl);
in=Simulink.SimulationInput(mdl);
for key=fieldnames(p)'
    in=in.setVariable(key{1},p.(key{1}),'Workspace',mdl);
end
in=in.setModelParameter('StopTime',num2str(p.stim(end,1),17));
out=sim(in);
t=out.tout;
u=interp1(p.stim(:,1),p.stim(:,2:end),t,'previous','extrap');
data=cat(3,out.run1,out.run2,out.run3);
assert(all(isfinite(data(:))) && size(data,1)==numel(t));
y=reshape(data(:,1,:),[],3);
pwm=reshape(data(:,2,:),[],3);
v=reshape(data(:,3,:),[],3);
request=reshape(data(:,4,:),[],3);
err=u(:,1)-y;
k=1:numel(t)-1;
names={'PID + FF';'PI';'RST'};
metrics=table(names,c.Ts*sum(abs(err(k,:)))',max(abs(err))', ...
    sqrt(mean(diff(pwm).^2))',100*mean(abs(request(k,:))>u(k,2))', ...
    'VariableNames',{'Controller','IAE_rpm_s','PeakError_rpm','DeltaPWM_RMS_permille','Clipped_pct'});
result=struct('design',d,'metrics',metrics,'time_s',t,'scenario',u, ...
    'rpm',y,'pwm_permille',pwm,'volts',v,'request_v',request,'nominal',c,'plant',plant);
if ~show_plot, return; end
disp(d);
disp(metrics);
fig=figure('Name','MG513 | closed-loop design','Position',[60 60 1060 760]);
theme(fig,'light');
fig.Color='w';
tiles=tiledlayout(4,1,'TileSpacing','compact','Padding','compact');
title(tiles,['MG513    /    ' char(plant.source)],'Interpreter','none');
colors=[0.17 0.37 0.72;0.86 0.37 0.10;0.02 0.55 0.43];
ax=gobjects(1,4);
signals={y,err,v,pwm};
units={'Speed (rpm)','Error (rpm)','Applied (V)','PWM (permille)'};
for j=1:4
    ax(j)=nexttile;
    colororder(colors);
    stairs(t,signals{j},'LineWidth',1.3);
    grid on; hold on; ylabel(units{j});
    if j==1
        stairs(t,u(:,1),'k--');
        legend([names;{'Reference'}],'Orientation','horizontal','Location','northoutside');
    elseif j==3
        stairs(t,[u(:,2) -u(:,2)],':','Color',[0.4 0.4 0.4]);
        stairs(t,u(:,3),'k--');
        legend([names;{'+Bus';'-Bus';'Disturbance'}],'Orientation','horizontal','Location','northoutside');
    end
end
linkaxes(ax,'x'); xlim([0 t(end)]); xlabel('Time (s)');
end
