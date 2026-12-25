function BuildMg513Lab()
% Regenerate the standalone model from source. Run in the Matlab folder.
mdl = 'Mg513Lab';
assert(~bdIsLoaded(mdl),'Close Mg513Lab before rebuilding.');
c = Mg513Case();
p = Mg513Parameters(c,DesignMg513(c));
load_system('simulink');
new_system(mdl);
cleanup = onCleanup(@() close_system(mdl,0));
set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep','h','StopTime','stim(end,1)','ReturnWorkspaceOutputs','on', ...
    'Location',[80 80 1070 690]);
ws = get_param(mdl,'ModelWorkspace');
for key = fieldnames(p)'
    assignin(ws,key{1},p.(key{1}));
end
Note(mdl,40,20,'MG513    /    DISCRETE SPEED CONTROL                            200 Hz');
Note(mdl,40,60,['Plant: ' char(c.source) '   |   voltage to output rpm   |   positive = forward']);
Block(mdl,'Sources/From Workspace','Scenario',[45 238 175 292], ...
    'VariableName','stim','SampleTime','h','Interpolate','off','OutputAfterFinalValue','Holding final value');
Note(mdl,30,325,sprintf('Reference  [rpm]\nDC bus  [V]\nInput disturbance  [V]\nSensor error  [rpm]'));
Block(mdl,'Signal Routing/Selector','Reference',[300 100 415 130], ...
    'InputPortWidth','4','Indices','1');
Wire(mdl,'Scenario/1','Reference/1');
Block(mdl,'Signal Routing/Mux','Speed traces',[690 20 696 492],'Inputs','4');
Wire(mdl,'Reference/1','Speed traces/1');
Block(mdl,'Sinks/Scope','Tracking   rpm',[775 242 840 308]);
Wire(mdl,'Speed traces/1','Tracking   rpm/1');
names = {'Vehicle PID','Designed PI','Pole placement RST'};
colors = {'[0.83 0.91 1]','[1 0.91 0.76]','[0.78 0.95 0.89]'};
for j=1:3
    y = 158+118*(j-1);
    b = names{j};
    Block(mdl,'Ports & Subsystems/Subsystem',b,[295 y 470 y+72],'BackgroundColor',colors{j});
    sub = [mdl '/' b];
    Simulink.SubSystem.deleteContents(sub);
    Lane(sub,j);
    Wire(mdl,'Scenario/1',[b '/1']);
    log = sprintf('Run %d',j);
    Block(mdl,'Sinks/To Workspace',log,[532 y+47 629 y+77], ...
        'VariableName',sprintf('run%d',j),'SaveFormat','Array','MaxDataPoints','inf');
    Wire(mdl,[b '/2'],[log '/1']);
    Wire(mdl,[b '/1'],sprintf('Speed traces/%d',j+1));
end
Note(mdl,300,520,'Scope: target, PID, PI, RST      |      Logs: rpm, PWM permille, applied V, requested V');
save_system(mdl,fullfile(fileparts(mfilename('fullpath')),[mdl '.slx']));
end

function Lane(s,j)
Block(s,'Sources/In1','Scenario',[20 138 50 152]);
Block(s,'Signal Routing/Demux','Inputs',[90 65 95 225],'Outputs','4');
Wire(s,'Scenario/1','Inputs/1');
Block(s,'Math Operations/Sum','Feedback',[176 375 208 407],'Inputs','++','Orientation','left','NamePlacement','alternate');
Block(s,'User-Defined Functions/MATLAB Function','Drive',[515 80 640 175]);
Script([s '/Drive'],'Mg513Drive.m');
Block(s,'Math Operations/Sum','Disturbance',[725 136 755 166],'Inputs','|++','NamePlacement','alternate');
Block(s,'Discrete/Discrete Transfer Fcn','Motor rpm per V',[802 120 942 181], ...
    'Numerator','num','Denominator','den','SampleTime','h');
Block(s,'Sinks/Out1','Speed rpm',[1070 144 1100 158]);
Block(s,'Signal Routing/Mux','Signals',[973 236 978 324],'Inputs','4');
Block(s,'Sinks/Out1','Log',[1070 273 1100 287]);
Wire(s,'Signals/1','Log/1');
Wire(s,'Drive/3','Disturbance/1');
Wire(s,'Disturbance/1','Motor rpm per V/1');
Wire(s,'Motor rpm per V/1','Speed rpm/1');
Wire(s,'Motor rpm per V/1','Signals/1');
Wire(s,'Drive/2','Signals/2');
Wire(s,'Drive/3','Signals/3');
Wire(s,'Inputs/2','Drive/2');
Wire(s,'Inputs/3','Disturbance/2');
Wire(s,'Inputs/4','Feedback/1');
Wire(s,'Motor rpm per V/1','Feedback/2');
if j==1
    Block(s,'User-Defined Functions/MATLAB Function','PID and feedforward',[288 65 445 191]);
    Script([s '/PID and feedforward'],'Mg513Pid.m');
    Block(s,'Sources/Constant','Gains',[154 246 234 274],'Value','pid_gains');
    Block(s,'Sources/Constant','Period',[164 302 224 326],'Value','h');
    sources = {'Inputs/1','Feedback/1','Inputs/2','Gains/1','Period/1'};
    for k=1:5
        Wire(s,sources{k},sprintf('PID and feedforward/%d',k));
    end
    cmd = 'PID and feedforward/1';
    Block(s,'Sinks/Terminator','Unused',[667 85 687 105]);
    Wire(s,'Drive/1','Unused/1');
else
    % Both use S u = T ref - R y with clipped voltage history.
    if j==2
        r='pi_r'; t='pi_r'; history='1';
    else
        r='rst_r'; t='rst_t'; history='rst_history';
    end
    Filter(s,'T reference',[234 43 347 87],t);
    Filter(s,'R feedback',[234 152 347 196],r);
    Filter(s,'S history',[331 235 442 279],history);
    Block(s,'Discrete/Unit Delay','Previous V',[523 235 570 279],'SampleTime','h','Orientation','left');
    set_param([s '/S history'],'Orientation','left');
    Block(s,'Math Operations/Sum','Request V',[405 69 441 163],'Inputs','+-+','IconShape','rectangular');
    Wire(s,'Inputs/1','T reference/1');
    Wire(s,'Feedback/1','R feedback/1');
    Wire(s,'T reference/1','Request V/1');
    Wire(s,'R feedback/1','Request V/2');
    Wire(s,'Drive/1','Previous V/1');
    Wire(s,'Previous V/1','S history/1');
    Wire(s,'S history/1','Request V/3');
    cmd = 'Request V/1';
end
Wire(s,cmd,'Drive/1');
Wire(s,cmd,'Signals/4');
Simulink.BlockDiagram.routeLine(find_system(s,'FindAll','on','SearchDepth',1,'Type','line'));
end

function Filter(s,name,pos,num)
Block(s,'Discrete/Discrete Filter',name,pos,'Numerator',num,'Denominator','1','SampleTime','h');
end

function Script(path,file)
chart = find(sfroot,'-isa','Stateflow.EMChart','Path',path);
chart.Script = fileread(fullfile(fileparts(mfilename('fullpath')),file));
end

function Block(s,lib,name,pos,varargin)
add_block(['simulink/' lib],[s '/' name],'Position',pos,varargin{:});
end

function Wire(s,a,b)
add_line(s,a,b,'autorouting','smart');
end

function Note(s,x,y,label)
a = Simulink.Annotation(s,label);
a.Position = [x y];
a.FontSize = 12;
end
