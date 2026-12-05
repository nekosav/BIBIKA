model = 'vehicle_model';

K_vel = 1;

K0 = [1, 1];

lb = [0.01, 0.01];
ub = [50, 50];

J0 = objective(K0, model);

options = optimoptions('patternsearch', ...
    'Display', 'iter', ...
    'InitialMeshSize', 1, ...
    'MeshTolerance', 1e-3, ...
    'MaxIterations', 100, ...
    'MaxFunctionEvaluations', 300, ...
    'UseCompletePoll', true, ...
    'PlotFcn', @psplotbestf);

[K_opt, J_opt] = patternsearch( ...
    @(K) objective(K, model), ...
    K0, [], [], [], [], lb, ub, [], options);

if ~isfinite(J_opt) || J_opt > J0
    K_opt = K0;
    J_opt = J0;
end

K_route = K_opt(1);
K_phi = K_opt(2);

fprintf('\nK_route = %.6f\n', K_route);
fprintf('K_phi   = %.6f\n', K_phi);
fprintf('J before = %.6f\n', J0);
fprintf('J after  = %.6f\n', J_opt);

[J, out] = objective(K_opt, model);

graphics


function [J, out] = objective(K, model)

out = [];

in = Simulink.SimulationInput(model);

in = in.setVariable('K_route', K(1));
in = in.setVariable('K_phi', K(2));
in = in.setVariable('K_vel', 1);

try
    out = sim(in);

    x = out.x_log.Data(:);
    y = out.y_log.Data(:);

    s = out.dist_to_AB.Data(:);
    ts = out.dist_to_AB.Time(:);

    v = out.vel_log.Data(:);
    tv = out.vel_log.Time(:);

    [tv, idx] = unique(tv);
    v = v(idx);

    v = interp1(tv, v, ts, 'linear', 'extrap');

    L = trapz(ts, abs(v));

    J_route = trapz(ts, s.^2 .* abs(v)) / max(L, eps);

    J_end = hypot(x(end)-50, y(end));

    J = J_route + 100*max(0, J_end-0.5)^2;

    if ~isfinite(J) || L < 1
        J = 1e8;
    end

    fprintf(['K = [%.5f %.5f] | ' ...
             'J_route = %.6f | ' ...
             'End error = %.4f | ' ...
             'J = %.6f\n'], ...
             K(1), K(2), J_route, J_end, J);

catch ME
    fprintf('%s\n', ME.message);
    J = 1e8;
end

end