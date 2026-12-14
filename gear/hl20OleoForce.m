function [gasForce, hydraulicForce] = hl20OleoForce(x, velocity, p)
%#codegen
% A gas spring and direction-dependent turbulent orifice pressure loss.
% The gas law stops at nominal travel. The parallel bump stop handles overtravel.
gasStroke = min(max(x,0),p(15));
gasForce = p(28) + p(29)*((1-gasStroke/p(30))^(-p(31))-1);
if velocity >= 0
    damping = p(12);
else
    damping = p(13);
end
areaFraction = 1-p(32)*gasStroke/p(15);
hydraulicForce = damping * (.3*velocity + .7*velocity*abs(velocity)/areaFraction^2);
end
