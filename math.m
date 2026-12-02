%% Outer-loop controller design by partial pole placement
%  Outer controller: (Ca s + Cb) / (s^2 + Cc s + Cd)
clear; clc

%% ---- settings ----
plantVals = [-2.452 -135.4 24.95 -1.8906 0.018107 0.0609 -4.25];  % C1 C2 C3 P1 P2 K2 K3
fastMult  = 10;                       % 2 fast poles at -fastMult*zeta*Wn
inRegion  = @(r) all(real(r) < 0);    % allowed region for ALL closed-loop poles

zetaRange = [0.28 3];
WnRange   = [0.1 2];
wRange    = [-1 10];                   % log10 of frequency range, rad/s

Wn0   = 3.4;                      % fixed Wn for the zeta sweep
zeta0 = 0.994343;                     % fixed zeta for the Wn sweep

% designWn = 0.94;                     % design point to check at the end
% designTau = 0;
% designZeta   = 0.994343;
designWn = 8.60704;                     % design point to check at the end
designZeta   = 1;
designTau = 1.38894;

stepSize     = 0.15;                     % reference step size
Vmax         = 6;                     % motor voltage limit
minSigma     = 4/7;                   % only keep designs with zeta*Wn > this
                                      % (4/7 ~ 7 s settling, from Ts ~ 4/(zeta*Wn))

%% ---- numeric inner plant (monic denominator) ----
syms s C1 C2 C3 P1 P2 K2 K3 tau
innerController = (C1*s + C2) / (s + C3);
motorPlant      = P1 / (P2*s^2 + s);
Lin             = innerController * motorPlant;
innerPlant      = Lin/(1 + Lin) * K2 * K3/s^2;
innerPlant      = subs(innerPlant, [C1 C2 C3 P1 P2 K2 K3], plantVals);

[Np, Dp] = numden(simplifyFraction(innerPlant));
lead = coeffs(Dp, s, 'All');
Np = expand(Np / lead(1));
Dp = expand(Dp / lead(1));

%% ---- outer controller and pole placement ----
% 4 controller unknowns -> choose 4 poles (2 dominant + 2 fast), 3 left over
syms Ca Cb Cc Cd zeta Wn a2 a1 a0

lowPass = 1 / (tau*s + 1);

Nc = Ca*s + Cb;
Dc = s^2 + Cc*s + Cd;
charActual = collect(expand(Dc*Dp + Nc*Np), s);          % 7th order

p = fastMult*zeta*Wn;
charDesired = (s^2 + 2*zeta*Wn*s + Wn^2) * (s + p)^2 * (s^3 + a2*s^2 + a1*s + a0);
charDesired = collect(expand(charDesired), s);

c1 = coeffs(charActual,  s, 'All');
c2 = coeffs(charDesired, s, 'All');
vars = [Ca Cb Cc Cd a2 a1 a0];
sol  = solve(c1(2:end) == c2(2:end), vars);              % 7 equations, 7 unknowns

% closed loop: T = Nc*Np / (Dc*Dp + Nc*Np), and that denominator is charDesired
NcSol   = subs(Nc, [Ca Cb], [sol.Ca sol.Cb]);
charSol = subs(charDesired, [a2 a1 a0], [sol.a2 sol.a1 sol.a0]);
T = lowPass*(NcSol * Np / charSol);

cf     = matlabFunction(coeffs(charSol, s, 'All'), 'Vars', {zeta, Wn});  % char. poly coeffs
isGood = @(z, wn) checkPoles(cf(z, wn), inRegion) && z*wn > minSigma;

    
%% solve for voltage output

voltageTF = T / (motorPlant * K2 * K3/s^2);

voltageTFZeta = subs(voltageTF, [P1 P2 K2 K3 tau], [-1.8906 0.018107 0.0609 -4.25 0]);
voltageResponse = matlabFunction(voltageTFZeta, 'Vars', {s, zeta, Wn});
% plotVoltageResponse(isGood, voltageResponse, stepSize, zetaRange, WnRange, Vmax, 1000, 200, '\zeta');

voltageTFTau = subs(voltageTF, [P1 P2 K2 K3 zeta], [-1.8906 0.018107 0.0609 -4.25 1]); % lock zeta to 1 for critical damping
voltageResponse = matlabFunction(voltageTFTau, 'Vars', {s, tau, Wn});
isGoodTau = @(t, wn) isGood(1, wn);    % first input is tau here, so check poles with zeta = 1
% plotVoltageResponse(isGoodTau, voltageResponse, stepSize, [0.1 2], [0.1 10], Vmax, 1000, 200, '\tau');


%% ---- check the chosen design point ----
gains   = double(subs([sol.Ca sol.Cb sol.Cc sol.Cd], ...
                      [zeta Wn tau], [designZeta designWn designTau]));
ctrlNum = gains(1:2);
ctrlDen = [1 gains(3:4)];
clPoles = roots(cf(designZeta, designWn));

fprintf('\nDesign point: zeta = %g, Wn = %g\n', designZeta, designWn)
fprintf('Controller numerator:   [%s]\n', num2str(ctrlNum, '%.5g  '))
fprintf('Controller denominator: [%s]\n', num2str(ctrlDen, '%.5g  '))
disp('Closed-loop poles:'),  disp(clPoles)
disp('Controller poles:'),   disp(roots(ctrlDen))
if ~isGood(designZeta, designWn)
    warning('Design point fails isGood (pole region or zeta*Wn > minSigma).')
end

%% ---- local functions ----

function plotVoltageResponse(isGood, voltageResponse, stepSize, zetaRange, WnRange, Vmax, numHarmonics, numVals, yName)
    %% ---- peak voltage over a grid of zeta and Wn (square-wave harmonics) ----
    period       = 80;     % square-wave period in seconds (half of it must exceed settling time)
    
    % 1) odd harmonic numbers and their coefficients
    harmonicNumbers = 1:2:(2*numHarmonics - 1);              % 1, 3, 5, ...
    coefficients    = 2*stepSize ./ (pi*harmonicNumbers);    % 2*stepSize/(pi*k)
    
    % 2) the frequency of each harmonic
    frequencies = harmonicNumbers * 2*pi/period;             % rad/s
    
    % grid of designs: rows = zeta, columns = Wn
    zetaValues = linspace(zetaRange(1), zetaRange(2), numVals);
    wnValues   = linspace(WnRange(1),   WnRange(2),   numVals);
    [zetaGrid, wnGrid] = ndgrid(zetaValues, wnValues);
    
    % time runs along the 3rd dimension, so voltage is (zeta x Wn x time)
    time    = reshape(linspace(0, period/2, 2000), 1, 1, []);
    voltage = zeros(numel(zetaValues), numel(wnValues), numel(time));
    
    % 3) and 4) for each harmonic: response at every (zeta, Wn), then add its sine wave
    
    for n = 1:numHarmonics
        response = voltageResponse(1j*frequencies(n), zetaGrid, wnGrid);   % complex, one per (zeta, Wn)
        voltage  = voltage + coefficients(n) * abs(response) .* sin(frequencies(n)*time + angle(response));
    end
    
    % peak over time for each design; blank out unstable ones
    peakVoltage = max(abs(voltage), [], 3);
    good = arrayfun(isGood, zetaGrid, wnGrid);
    peakVoltage(~good) = NaN;
    
    figure
    surf(wnValues, zetaValues, peakVoltage, 'EdgeColor', 'none'), hold on
    contour3(wnValues, zetaValues, peakVoltage, [Vmax Vmax], 'r', 'LineWidth', 2)
    xlabel('\omega_n'), ylabel(yName), zlabel('Peak voltage (V)')
    title(sprintf('Peak voltage for a %g step (red = %g V limit)', stepSize, Vmax))
    cb = colorbar;  cb.Label.String = 'Peak voltage (V)';
    view(-35, 30)
end

%% ---- full transfer functions & steady-state error check ----
sysP = tf(double(coeffs(Np, s, 'All')), double(coeffs(Dp, s, 'All')));
sysC = tf(ctrlNum, ctrlDen);
sysL = sysC * sysP;          % open-loop L(s) = C(s)*P(s)
sysT = feedback(sysL, 1);    % closed-loop T(s) = L(s)/(1 + L(s))
disp('--- Plant P(s) (factored) ---'),       zpk(sysP)
disp('--- Open-loop L(s) (factored) ---'),   zpk(sysL)
disp('--- Closed-loop T(s) ---'),            sysT
fprintf('Closed-loop DC gain T(0) = %.6f  (step e_ss = %.6f)\n', ...
        dcgain(sysT), 1 - dcgain(sysT))

function ok = checkPoles(c, inRegion)
    ok = all(isfinite(c)) && inRegion(roots(c));
end