function fig = PlotEncoderLab(r,range,methods,fig)
% Replot a selected interval or subset of channels without resimulating.
if nargin<2, range=r.config.windows(1,:); end
if nargin<3, methods=[1 5 6 7 8]; end
methods=methods(:).';
assert(~isempty(methods) && all(ismember(methods,1:numel(r.names))));
assert(numel(range)==2 && range(2)>range(1));
k=r.time_s>=range(1) & r.time_s<range(2);
q=r.capture_s>=range(1) & r.capture_s<range(2);
assert(any(k),'Select a window containing a report.');
if nargin<4
    fig=figure('Name','Encoder lab | sampled shaft speed','Position',[45 45 1190 830]);
else
    figure(fig);
    clf(fig,'reset');
    fig.Name='Encoder lab | sampled shaft speed';
end
sections=uimenu(fig,'Text','Time window','Tag','EncoderWindows');
for i=1:size(r.config.windows,1)
    selected=r.config.windows(i,:);
    uimenu(sections,'Text',char(r.config.labels(i)), ...
        'MenuSelectedFcn',@(~,~) PlotEncoderLab(r,selected,methods,fig));
end
channels=uimenu(fig,'Text','Estimators','Tag','EncoderChannels');
for i=1:numel(r.names)
    item=uimenu(channels,'Text',char(r.names(i)), ...
        'MenuSelectedFcn',@(~,~) PlotEncoderLab(r,range,setxor(methods,i),fig));
    if ismember(i,methods)
        item.Checked='on';
        if isscalar(methods), item.Enable='off'; end
    end
end
theme(fig,'light'); fig.Color='w';
tiles=tiledlayout(4,1,'TileSpacing','compact','Padding','compact');
title(tiles,sprintf('Encoder lab     /     %g counts per turn     ·     %g Hz capture     ·     %g Hz reports', ...
    r.config.counts_per_turn,r.config.capture_hz,r.config.report_hz));
palette=[.24 .51 .82; .87 .36 .19; .58 .37 .72; .85 .59 .12; ...
    .04 .56 .42; .78 .31 .56; .34 .27 .70; .92 .46 .07];
ax=gobjects(4,1);
ax(1)=nexttile;
plot(r.capture_s,r.ideal_rpm,'k--','LineWidth',1.55); hold on
Draw(r.time_s,r.rpm);
xline(range,'Color',[.36 .4 .48],'HandleVisibility','off');
legend(["True speed";r.names(methods)],'Location','northoutside','Orientation','horizontal');
ylabel('Shaft (rpm)'); grid on; xlim([0 r.capture_s(end)]);
ax(2)=nexttile;
base=r.count(find(q,1));
plot(r.capture_s(q),r.position_counts(q)-base,'k--','LineWidth',1.3); hold on
stairs(r.capture_s(q),r.count(q)-base,'Color',[.06 .49 .65],'LineWidth',1.4);
legend('Ideal position','Quantized encoder','Location','northwest','Orientation','horizontal');
ylabel('Relative counts'); grid on
ax(3)=nexttile;
plot(r.capture_s(q),r.ideal_rpm(q),'k--','LineWidth',1.7); hold on
Draw(r.time_s(k),r.rpm(k,:));
ylabel('Speed (rpm)'); grid on
ax(4)=nexttile;
hold on; yline(0,'k:');
Draw(r.time_s(k),r.error_rpm(k,:));
ylabel('Estimate - true (rpm)'); xlabel('Time (s)'); grid on
linkaxes(ax(2:4),'x'); xlim(ax(4),range);
for i=1:4
    ax(i).Toolbar.Visible='off';
end
    function Draw(t,values)
        for j=methods(:)'
            if j==2 || j==3
                plot(t,values(:,j),'.','MarkerSize',11,'Color',palette(j,:));
            else
                stairs(t,values(:,j),'Color',palette(j,:),'LineWidth',1.15);
            end
        end
    end
end
