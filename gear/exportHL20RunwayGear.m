function exportHL20RunwayGear(destination)
% Rebuild the embedded dynamics of the standalone R2025a runway model.
% Export to a staging directory. Run the regression before publishing.
arguments
    destination (1,1) string
end
folder=fileparts(mfilename('fullpath'));
root=fileparts(folder);
model='hl20_runway_2025a';
source=fullfile(root,'HL20_R2025a',[model '.slx']);
assert(~bdIsLoaded(model),'Close the runway model before exporting.');
assert(isfolder(destination),'Create the destination directory first.');
destinationFile=fullfile(destination,[model '.slx']);
assert(~isfile(destinationFile),'Export to a directory without a runway model.');
load_system(source);
cleanup=onCleanup(@() close_system(model,0));
chart=find(sfroot,'-isa','Stateflow.EMChart','Name','Three-wheel dynamics');
paths=string({chart.Path});
chart=chart(startsWith(paths,[model '/']));
assert(isscalar(chart));
workspace=get_param(model,'ModelWorkspace');
initial=evalin(workspace,'lgInitialState');
initial(8:12,:)=0;
assignin(workspace,'lgInitialState',initial);
next=find(chart,'-isa','Stateflow.Data','Name','next');
next.Props.Array.Size='[12 3]';
wheels=find(chart,'-isa','Stateflow.Data','Name','wheels');
wheels.Props.Array.Size='[13 3]';
sources=["hl20Reaction.m","landingGearStep.m","hl20OleoForce.m","hl20AntiSkid.m"];
parts=strings(size(sources));
for k=1:numel(sources)
    parts(k)=string(fileread(fullfile(folder,sources(k))));
end
chart.Script=char(join(parts,newline));
Simulink.exportToVersion(model,destinationFile,'R2025a');
end
