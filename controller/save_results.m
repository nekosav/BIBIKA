%% Save simulation results

folder = 'results';

if ~isfolder(folder)
    mkdir(folder);
end

timestamp = char(datetime('now', ...
    'Format', 'yyyyMMdd_HHmmss_SSS'));

filename = fullfile(folder, ...
    ['simulation_02_straight_lateral_offset.mat']);

% Simulation parameters
params = struct();

params.dt = dt;
params.v_target = v_target;

% Route control
params.K_route = K_route;

% Heading controller
params.K_P_phi = K_P_phi;
params.K_I_phi = K_I_phi;

% Velocity controller
params.K_P_vel = K_P_vel;
params.K_I_vel = K_I_vel;

% Yaw rate controller
params.K_P_yaw_rate = K_P_yaw_rate;
params.K_I_yaw_rate = K_I_yaw_rate;

% Limitations
params.yaw_rate_max = yaw_rate_max;
params.yaw_rate_min = yaw_rate_min;

params.pointCount = double(out.route_manager.pointCount.Data(end));
params.points = out.route_manager.points.Data(:,:,end);

params.route = params.points(1:params.pointCount, :);

% Save results and parameters
save(filename, 'out', 'params', '-v7.3');


fprintf('Results saved to %s\n', filename);