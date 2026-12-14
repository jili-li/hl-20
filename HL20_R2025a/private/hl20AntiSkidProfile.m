function gear = hl20AntiSkidProfile(gear)
% Engineering assumptions. Times represent valve plus pressure response.
% The first 32 rows are reserved for geometry, tire and optional oleo data.
gear(33:39,:)=[1 1 0; .05 .05 .05; .16 .16 .16; ...
    3 3 3; 6 6 6; .10 .10 .10; .018 .018 .018];
end
