function [speed,info] = EncoderMethods(frame,cfg)
% Zero-order hold for display. Missing estimates are NaN, never scored as zero.
persistent y meta last_run prev_fraction primed residual velocity
if isempty(y)
    y=nan(1,8);
    meta=zeros(1,5);
    last_run=0; prev_fraction=0; primed=false;
    residual=zeros(1,2); velocity=zeros(1,2);
end
if frame(1)~=0
    fs=cfg(1);
    dt=frame(5)/fs;
    continuous=frame(2)>cfg(2);
    delta=frame(4);
    sign_dir=frame(6);
    run=frame(7);
    age=frame(8);
    period=frame(9);
    span=frame(10);
    cycles=frame(11);
    lost=frame(12)~=0;
    scale=60/cfg(3);
    m=delta*scale/dt;
    valid=period>0 && ~lost;
    fresh=valid && span>0;
    held=valid && ~fresh && age<period;
    t=NaN; mt=NaN;
    if fresh
        t=sign_dir*scale*fs/period;
        mt=sign_dir*scale*fs*cycles/span;
        t_feedback=t;
        feedback=mt;
    elseif held
        t_feedback=y(4);
        feedback=y(5);
    else
        t_feedback=m;
        feedback=m;
    end

    % Only advance within a cell after one full same-direction edge interval.
    fraction=NaN; interp=NaN; dx=0;
    ready=continuous && valid;
    interp_ok=ready && primed && run==last_run;
    if ready
        fraction=min(1,age/period);
        if interp_ok
            dx=delta+sign_dir*(fraction-prev_fraction);
            interp=dx*scale/dt;
        end
        last_run=run;
        prev_fraction=fraction;
    end
    primed=ready;

    % Both loops use identical correction equations, independent histories.
    steps=[delta dx];
    enable=[continuous interp_ok];
    pll=nan(1,2);
    for i=1:2
        if enable(i)
            w=cfg(i+4);
            err=residual(i)+steps(i)-velocity(i)*dt;
            residual(i)=(1-2*w*dt)*err;
            velocity(i)=velocity(i)+w*w*dt*err;
            pll(i)=velocity(i)*scale;
        else
            residual(i)=0;
            velocity(i)=0;
        end
    end
    y=[m t mt t_feedback feedback interp pll];
    meta=[double(fresh) double(held) double(lost) fraction period];
end
speed=y;
info=meta;
end
