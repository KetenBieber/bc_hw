function [count,position] = EncoderQuantizer(rpm,cfg)
% Integrate a piecewise-linear speed exactly between successive captures.
persistent pos last
if isempty(pos)
    pos = cfg(4);
    last = rpm;
end
pos = pos + (last+rpm)*cfg(3)/(120*cfg(1));
last = rpm;
position = pos;
count = floor(pos);
end
