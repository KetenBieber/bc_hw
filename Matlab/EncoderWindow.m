function frame = EncoderWindow(count,cfg)
% Reconstruct same-direction runs using ONLY sampled integer counts.
% Frame = [publish tick count delta ticks sign runStart age period span cycles lost].
persistent tick previous origin dir first last period periods old_last old_periods lost
if isempty(tick)
    tick=0; previous=count; origin=count; dir=0;
    first=0; last=0; period=0; periods=0; old_last=0; old_periods=0; lost=false;
end
tick=tick+1;
step=count-previous;
previous=count;
if abs(step)>1
    lost=true;
    dir=0;
    period=0;
elseif step~=0
    if step~=dir
        first=tick;
        periods=0;
        period=0;
    else
        periods=periods+1;
        period=tick-last;
    end
    dir=step;
    last=tick;
end
frame=zeros(1,12);
n=cfg(2);
if mod(tick,n)==0
    if first>old_last
        span=last-first;
        cycles=periods;
    else
        span=last-old_last;
        cycles=periods-old_periods;
    end
    frame=[1 tick count count-origin n-double(tick==n) dir first ...
        tick-last period span cycles double(lost)];
    old_last=last;
    old_periods=periods;
    origin=count;
    lost=false;
end
end
