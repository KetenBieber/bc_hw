function BuildEncoderLab()
% Recreate EncoderLab.slx from the three embedded MATLAB Function sources.
mdl='EncoderLab';
assert(~bdIsLoaded(mdl),'Close EncoderLab before rebuilding.');
[cfg,motion]=EncoderInputs(EncoderCase());
load_system('simulink');
new_system(mdl);
cleanup=onCleanup(@() close_system(mdl,0));
ws=get_param(mdl,'ModelWorkspace');
assignin(ws,'cfg',cfg);
assignin(ws,'motion',motion);
set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep','1/cfg(1)','StopTime','motion(end,1)-1/cfg(1)', ...
    'ReturnWorkspaceOutputs','on','Location',[60 60 1190 680]);
Note(35,24,'ENCODER LAB     /     Ideal output shaft motion and sampled speed estimates',15);
Note(35,62,'Truth is used only for scoring. All estimators share the same integer counts.',11);
Add('Sources/From Workspace','Ideal rpm',[35 162 148 212], ...
    'VariableName','motion','SampleTime','1/cfg(1)','Interpolate','on');
Add('Sources/Constant','Settings',[42 338 141 382],'Value','cfg');
Function('EncoderQuantizer',[207 150 373 252],'[0.80 0.91 1]');
Function('EncoderWindow',[442 151 620 253],'[0.77 0.94 0.90]');
Function('EncoderMethods',[681 152 851 254],'[1 0.90 0.73]');
Add('Signal Attributes/Signal Conversion','Estimates',[901 161 943 195]);
Add('Signal Routing/Mux','Position',[430 330 435 395],'Inputs','2');
Add('Sinks/Scope','Speed comparison',[1000 111 1060 181],'NumInputPorts','2');
Add('Sinks/Scope','Encoder cells',[510 333 569 393]);
Log('truth',[220 95 319 123]);
Log('cells',[507 442 608 470]);
Log('speeds',[966 250 1069 278]);
Log('status',[966 342 1069 370]);
Wire('Ideal rpm/1','EncoderQuantizer/1');
Wire('EncoderQuantizer/1','EncoderWindow/1');
Wire('EncoderWindow/1','EncoderMethods/1');
Wire('EncoderMethods/1','Estimates/1');
Wire('Estimates/1','Speed comparison/2');
Wire('Ideal rpm/1','Speed comparison/1');
Wire('Ideal rpm/1','truth/1');
Wire('EncoderQuantizer/2','Position/1');
Wire('EncoderQuantizer/1','Position/2');
Wire('Position/1','Encoder cells/1');
Wire('Position/1','cells/1');
Wire('Estimates/1','speeds/1');
Wire('EncoderMethods/2','status/1');
for name={'EncoderQuantizer','EncoderWindow','EncoderMethods'}
    Wire('Settings/1',[name{1} '/2']);
end
Note(34,510,'Speed channels     M   |   T fresh   |   M/T fresh   |   T hold   |   M/T hold (vehicle)   |   Interpolation   |   PLL   |   Interpolation + PLL',11);
Note(34,548,'Default    1,560 counts/rev      20 kHz capture      200 Hz reports      80 rad/s PLL      NaN = unavailable',10);
Simulink.BlockDiagram.routeLine(find_system(mdl,'FindAll','on','SearchDepth',1,'Type','line'));
save_system(mdl,fullfile(fileparts(mfilename('fullpath')),[mdl '.slx']));

    function Add(lib,name,pos,varargin)
        add_block(['simulink/' lib],[mdl '/' name],'Position',pos,varargin{:});
    end
    function Function(name,pos,color)
        Add('User-Defined Functions/MATLAB Function',name,pos,'BackgroundColor',color);
        chart=find(sfroot,'-isa','Stateflow.EMChart','Path',[mdl '/' name]);
        chart.Script=fileread(fullfile(fileparts(mfilename('fullpath')),[name '.m']));
    end
    function Wire(a,b)
        add_line(mdl,a,b,'autorouting','smart');
    end
    function Log(name,pos)
        Add('Sinks/To Workspace',name,pos,'VariableName',name,'SaveFormat','Array','MaxDataPoints','inf');
    end
    function Note(x,y,label,size_pt)
        a=Simulink.Annotation(mdl,label);
        a.Position=[x y]; a.FontSize=size_pt;
    end
end
