syms s z

controller = -7*(s+0.35)/(s+2.5);
samplingPeriod = 1/2000;
billinear = (2/samplingPeriod)*((z-1)/(z+1));

controller = subs(controller, s, billinear);

[num, den] = numden(controller);
dCoeffs = coeffs(den, z, "All");

pretty(vpa(expand(num/dCoeffs(1)), 7))
pretty(vpa(expand(den/dCoeffs(1)), 7))