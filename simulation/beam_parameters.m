function p = beam_parameters(hardware)
% SI units. Retain Deliverable 1 rod dimensions and nominal bearing damping.
p.g = 9.81492;
p.L = 0.2;
p.b = 0.001;
p.K = 121.7556 * (3/2) / sqrt(3) * 60/(2*pi) / 4000;
rod = [0.430 0.005 0.030];
if hardware
    density = 837.8935;
    p.mm = 0.011; p.mi = 0.0017;
    p.hm = 0.011296; p.hi = 0.0005;
else
    density = 600;
    p.mm = 0.0145; p.mi = 0.002;
    p.hm = 0.010; p.hi = 0.005;
end
p.I = density*prod(rod)*(rod(1)^2+rod(2)^2)/12 ...
    + p.mm*(p.L^2+p.hm^2) + p.mi*(p.L^2+p.hi^2);
p.c0 = p.g*p.L*(p.mi-p.mm);
p.kg = p.g*(p.mm*p.hm+p.mi*p.hi);
p.KL = p.K*p.L;
p.ieq = -p.c0/p.KL;
end
