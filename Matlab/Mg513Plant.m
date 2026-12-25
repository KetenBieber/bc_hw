function [A,B] = Mg513Plant(A,B)
% Validate both design and off-nominal discrete speed models.
validateattributes(A,{'double'},{'row','real','finite','nonempty'});
validateattributes(B,{'double'},{'row','real','finite','nonempty'});
assert(A(1)==1 && B(1)==0 && B(end)~=0 && sum(B)~=0, ...
    'Use A(1)=1, B(1)=0 with delay included, nonzero DC gain and no trailing zeros.');
assert(all(abs(roots(A))<1) && sum(B)/sum(A)>0,'Expected stable positive-gain speed plant.');
end
