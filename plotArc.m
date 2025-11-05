function P = plotArc(a,b,h,k,r)
t = linspace(a,b);
x = r*cos(t) + h;
y = r*sin(t) + k;
x = [x h x(1)];
y = [y k y(1)];
P = fill(x,y,'m');
if ~nargout
    clear P
end
