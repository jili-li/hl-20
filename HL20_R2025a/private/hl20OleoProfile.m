function profile = hl20OleoProfile(gear)
% Parameters for the preliminary oleo-pneumatic struts.
% Evaluate at 0.10 m and match the baseline elastic force and local slope.
% Pressure-force scale and gas length are equivalent parameters, pending rig data.
x = 0.10;
exponent = 1.3;
tangent = gear(10,:) + 2*x*gear(11,:);
gasLength = [.48 .48 .48];
gasScale = tangent .* gasLength/exponent .* (1-x./gasLength).^(exponent+1);
preload = gear(10,:)*x + gear(11,:)*x^2 ...
    - gasScale.*((1-x./gasLength).^(-exponent)-1);
% Damping at 1 m/s remains comparable to the baseline. Orifice area
% decreases with compression, with a finite minimum area.
profile = [gear; preload; gasScale; gasLength; exponent*ones(1,3); ...
    .45 .45 .45];
end
