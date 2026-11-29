
% Sample time (s)
Ts = 0.0005;


sys_c = tf([-197.42, -74.793], [1, 10.915, 45.124]);
sys_d = c2d(sys_c, Ts, 'tustin');

[num_d, den_d] = tfdata(sys_d, 'v');
fprintf('num_d = [%.15g, %.15g, %.15g]\n', num_d)
fprintf('den_d = [%.15g, %.15g, %.15g]\n', den_d)

[b, a] = tfdata(sys_d, 'v');
b = b / a(1);
a = a / a(1);
fprintf('u[k] = ');
for i = 2:length(a)
    fprintf('%+.15g*u[k-%d] ', -a(i), i-1);
end
for i = 1:length(b)
    if i == 1
        fprintf('%+.15g*e[k] ', b(i));
    else
        fprintf('%+.15g*e[k-%d] ', b(i), i-1);
    end
end
fprintf('\n');
