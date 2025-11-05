function gn = Rayleigh_gen(N)
L = 15;
Fd_Ts = 0.001;
%E = 0.001;
%N = 40000
for k = 1:N
gl = 0;
Phi0 = 2*pi*rand;
for l=0:L-1
teta = 2*pi*rand;
if l==0
Phi = Phi0;
else
Phi = Phi0 + 2*pi*l/L;
while (Phi == pi/2) & (Phi == -pi/2)
Phi0 = 2*pi*rand;
Phi = Phi0 + 2*pi*l/L;
end
end
gl = gl + exp((teta + 2*pi*cos(Phi)*Fd_Ts*k)*i);
end
gn(k) = gl/sqrt(L);
end 