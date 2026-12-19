function summary=verifyHL20Directional()
% Paired six-degree-of-freedom landings. Engineering regression gates only.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'HL20_R2025a'));
summary=table;
for surface=["leftLow","rightLow","dry","low"]
    [independent,x]=run_hl20_directional(surface,false);
    checkHL20ContactTrace(x);
    [active,x]=run_hl20_directional(surface,true);
    checkHL20ContactTrace(x);
    summary=[summary;independent;active]; %#ok<AGROW>
    if surface~="dry"
        [fine,x]=run_hl20_directional(surface,true,true);
        checkHL20ContactTrace(x);
        summary=[summary;fine]; %#ok<AGROW>
    end
end
reference=fullfile(root,'HL20_R2025a','verification','directional_previous.csv');
checkHL20Prediction(summary,readtable(reference,'TextType','string'));
end
