function m=buildHL20Runway()
% Local copy of the full library plant. No edits to the reference project.
m='hl20_runway';
assert(~bdIsLoaded(m),'Close hl20_runway first.');
load_system('asbhl20vehicle');
new_system(m);
set_param(m,'DataDictionary','asbhl20Data.sldd','SolverType','Fixed-step',...
    'Solver','ode3','FixedStep','lgStep','StopTime','180','ReturnWorkspaceOutputs','on',...
    'SaveOutput','off','SaveTime','off','SolverMode','SingleTasking');
ws=get_param(m,'ModelWorkspace');
[gear,state]=hl20GearParameters();
p=struct('lgWheelParameters',gear,'lgInitialState',state,'lgStep',1/1200,...
    'lgSteering',zeros(3,1),'lgSlope',[0;0],'lgRunwayHeight',zeros(3,1),...
    'lgRunwayRate',zeros(3,1),'lgGrip',[.78;.72],'scenario',1,...
    'rotationTime',170);
for k=string(fieldnames(p))',assignin(ws,char(k),p.(k));end
v=[m '/Vehicle'];
add_block('asbhl20vehicle/Vehicle',v,'CopyOption','nolink','Position',[790 140 990 440]);
set_param([v '/6DOF ECEF (Quaternion)'],'xg_0','[LongLat0(2) LongLat0(1) 1.4+18.6*(scenario==2)]',...
    'Vm_0','(scenario==2)*[130*cosd(14) 0 130*sind(14)]','eul_0','[0 deg2rad(11.5)*(scenario==2) 0]');
lg=find_system(v,'SearchDepth',1,'RegExp','on','Name','^LandingGear.GroundReaction$');
links=get_param(lg{1},'PortConnectivity');
ports=get_param(lg{1},'LineHandles');
delete_line([ports.Inport ports.Outport]);
install(lg{1});
ph=get_param(lg{1},'PortHandles');
for j=1:3
    sp=get_param(links(j).SrcBlock,'PortHandles');
    add_line(v,sp.Outport(links(j).SrcPort+1),ph.Inport(j),'autorouting','on');
end
for j=1:2
    dp=get_param(links(j+3).DstBlock,'PortHandles');
    add_line(v,ph.Outport(j),dp.Inport(links(j+3).DstPort+1),'autorouting','on');
end
out=get_param(lg{1},'LineHandles');set_param(out.Outport(2),'Name','LGData');
% Guard the original aerodynamic rate normalization at standstill.
d=find_system([v '/Aerodynamic'],'LookUnderMasks','all','Name','Body Rate Damping');
d=d{1};
delete_line(d,'V/1','Product3/2');
blk(d,'Saturate','Low speed limit',[365 375 420 398],'LowerLimit','1','UpperLimit','inf');
ln(d,'V/1','Low speed limit/1');ln(d,'Low speed limit/1','Product3/2');
blk(m,'BusSelector','Feedback',[60 130 66 370],'OutputSignals',...
    'PosLLA.alt_m,Vb,phi_theta_psi,pqr,DCMbe,LGData.WOW');
ln(m,'Vehicle/1','Feedback/1');
fn(m,'Test pilot',[180 65 335 440],fileread(which('hl20Pilot.m')));
blk(m,'DigitalClock','Time',[30 40 90 60],'SampleTime','lgStep');
ln(m,'Time/1','Test pilot/1');
blk(m,'UnitDelay','Contact',[85 375 120 399],'SampleTime','lgStep');
ln(m,'Feedback/6','Contact/1');ln(m,'Contact/1','Test pilot/7');
for j=1:5
    ln(m,sprintf('Feedback/%d',j),sprintf('Test pilot/%d',j+1));
end
constant(m,'Case','[scenario rotationTime mass]',35,430);
ln(m,'Case/1','Test pilot/8');
constant(m,'Normal','int8(4)',150,505);
constant(m,'Neutral','0',150,550);
modes={};
for surface={'Wing','Upper','Lower'}
    for side={'L1','L2','R1','R2'}
        modes{end+1}=[surface{1} '_' side{1}];
    end
end
bus(m,'Hydraulics',modes,repmat({'Normal/1'},1,12),370,495);
bus(m,'Flight controls',{'W_Left_demand','W_Right_demand','U_Left_demand','U_Right_demand',...
    'L_Left_demand','L_Right_demand','Rudder_demand','Modes'},...
    {'Test pilot/1','Test pilot/2','Neutral/1','Neutral/1','Neutral/1','Neutral/1','Test pilot/3','Hydraulics/1'},620,35);
bus(m,'Gear command',{'GearDownCmd','brake'},{'Test pilot/4','Test pilot/5'},620,245);
constant(m,'Runway','single(0)',380,795);
constant(m,'Sound','340.29',380,835);
constant(m,'Density','1.225',380,875);
constant(m,'Still air','[0 0 0]',380,915);
bus(m,'Atmosphere',{'hground','a','AirDensity','WindVelocity','WindAngularRates','Fg'},...
    {'Runway/1','Sound/1','Density/1','Still air/1','Still air/1','Test pilot/7'},620,570);
ln(m,'Flight controls/1','Vehicle/1');ln(m,'Gear command/1','Vehicle/2');
ln(m,'Test pilot/6','Vehicle/3');ln(m,'Atmosphere/1','Vehicle/4');
record(m,'Test pilot/8','flight',470,390);
end

function install(g)
Simulink.SubSystem.deleteContents(g);
for j=1:3
    names={'Environment','Command','Plant'};
    y=65+115*j;
    blk(g,'Inport',names{j},[25 y 55 y+14]);
end
for j=1:2
    names={'FM','LGData'};
    y=45+150*j;
    blk(g,'Outport',names{j},[850 y 880 y+14]);
end
fields={'hground','GearDownCmd,brake','PosLLA.alt_m,DCMbe,Vb,pqr'};
sources={'Environment','Command','Plant'};
n=1;
for j=1:3
    sel=['Read ' sources{j}];y=25+120*j;
    blk(g,'BusSelector',sel,[120 y 126 y+90],'OutputSignals',fields{j});
    ln(g,[sources{j} '/1'],[sel '/1']);
    for k=1:1+count(fields{j},',')
        n=n+1;inputs{n}=sprintf('%s/%d',sel,k);
    end
end
fn(g,'Three-wheel dynamics',[375 80 600 680],...
    [fileread(which('hl20Reaction.m')) newline fileread(which('landingGearStep.m')) newline fileread(which('hl20OleoForce.m')) newline fileread(which('hl20AntiSkid.m'))]);
blk(g,'UnitDelay','State',[270 30 325 56],'InitialCondition','lgInitialState','SampleTime','lgStep');
ln(g,'Three-wheel dynamics/1','State/1');ln(g,'State/1','Three-wheel dynamics/1');
for j=2:8
    sample=sprintf('Sample %d',j);y=55+j*40;
    blk(g,'ZeroOrderHold',sample,[225 y 260 y+20],'SampleTime','lgStep');
    ln(g,inputs{j},[sample '/1']);ln(g,[sample '/1'],sprintf('Three-wheel dynamics/%d',j));
end
params={'lgWheelParameters','lgStep','lgSteering','lgSlope','lgRunwayHeight','lgRunwayRate','lgGrip'};
for j=1:7
    constant(g,params{j},params{j},165,420+38*j);
    ln(g,[params{j} '/1'],sprintf('Three-wheel dynamics/%d',j+8));
end
ln(g,'Three-wheel dynamics/2','FM/1');
bus(g,'Telemetry',{'WOW','GearCmprs','WheelSpeed','GearPos'},...
    {'Three-wheel dynamics/3','Three-wheel dynamics/4','Three-wheel dynamics/5','Three-wheel dynamics/6'},750,285);
ln(g,'Telemetry/1','LGData/1');
record(g,'Three-wheel dynamics/7','wheels',765,645);
record(g,'Three-wheel dynamics/2','reaction',765,100);
record(g,'Three-wheel dynamics/6','extension',765,555);
end

function fn(m,name,pos,src)
path=[m '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function',path,'Position',pos);
obj=find(sfroot,'-isa','Stateflow.EMChart','Path',path);
obj.ChartUpdate='DISCRETE';obj.SampleTime='lgStep';obj.Script=src;
if strcmp(name,'Test pilot')
    sizes={'1','1','1','1','1','1','[3 1]','[16 1]'};
    flag=4;
else
    sizes={'[11 3]','[6 1]','[3 1]','[3 1]','[3 1]','[3 1]','[13 3]'};
    flag=3;
end
for x=find(obj,'-isa','Stateflow.Data','Scope','Output')'
    x.Props.Array.Size=sizes{x.Port};
    x.DataType='double';
    if x.Port==flag,x.DataType='boolean';end
end
end
function bus(m,name,fields,inputs,x,y)
blk(m,'BusCreator',name,[x y x+6 y+20*numel(fields)],'Inputs',num2str(numel(fields)));
for j=1:numel(fields)
    % Separate branches need distinct signal names.
    src=inputs{j};
    if sum(strcmp(inputs,src))>1
        tag=fields{j};yy=y+(j-1)*23;
        blk(m,'SignalConversion',tag,[x-90 yy x-65 yy+13]);
        ln(m,src,[tag '/1']);src=[tag '/1'];
    end
    line=ln(m,src,sprintf('%s/%d',name,j));set_param(line,'Name',fields{j});
end
end
function constant(m,name,value,x,y)
blk(m,'Constant',name,[x y x+105 y+20],'Value',value);
end
function record(m,source,name,x,y)
blk(m,'ToWorkspace',name,[x y x+80 y+24],'VariableName',name,'SaveFormat','Timeseries','MaxDataPoints','inf');
ln(m,source,[name '/1']);
end
function blk(m,type,name,pos,varargin)
add_block(['built-in/' type],[m '/' name],'Position',pos,varargin{:});
end
function l=ln(m,s,d)
l=add_line(m,s,d,'autorouting','on');
end
