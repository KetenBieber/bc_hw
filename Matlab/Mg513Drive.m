function [limited,duty,applied] = Mg513Drive(request,bus)
% Feedback to the controller is saturated but unrounded to avoid PWM deadband.
limited = max(-bus,min(bus,request));
duty = round(1000*limited/bus);
applied = duty*bus/1000;
end
