function [gear,state] = hl20GearParameters()
% Same row definitions as landingGearStep. Unloaded positions from the
% original Vehicle/LandingGear GroundReaction/Pos_full_extend_m (m).
% Remaining rows are simulation assumptions for an 11.74 tonne vehicle.
gear = [-1 -1 3.1; -1.9 1.9 0; 1.4 1.4 1.4;
        zeros(2,3); -1.15 -1.15 -1.15; % retraction offset
        .40 .40 .32; 95 95 65; 4 4 2; % radius, unsprung mass, inertia
        340e3 340e3 240e3; 700e3 700e3 500e3;
        36e3 36e3 24e3; 25e3 25e3 17e3;
        90e6 90e6 70e6; .32 .32 .32;  % stop, travel
        2e6 2e6 1.5e6; 3000 3000 2200;
        1.5e6 1.5e6 1e6; 1e6 1e6 .8e6; .40 .40 .34;
        .012 .012 .014; 13000 13000 0;
        .68 .68 .68; .18 .18 .18; .5 .5 .5;
        0 0 deg2rad(25); 150 150 100];
state=zeros(11,3);
state(7,:)=1;
end
