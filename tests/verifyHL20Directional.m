function summary=verifyHL20Directional()
% Paired six-degree-of-freedom landings. Engineering regression gates only.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'HL20_R2025a'));
summary=table;
for surface=["leftLow","rightLow","dry","low"]
    independent=run_hl20_directional(surface,false);
    active=run_hl20_directional(surface,true);
    summary=[summary;independent;active]; %#ok<AGROW>
    if surface~="dry"
        fine=run_hl20_directional(surface,true,true);
        summary=[summary;fine]; %#ok<AGROW>
    end
end
reference=fullfile(root,'HL20_R2025a','verification','directional_previous.csv');
checkHL20Prediction(summary,readtable(reference,'TextType','string'));
end
