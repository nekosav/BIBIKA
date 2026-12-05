figure('Name', 'State');
tiledlayout(2, 2);

nexttile;
plot(out.state.x.Time, squeeze(out.state.x.Data));
xlabel('Time, s');
ylabel('x, m');
grid on;

nexttile;
plot(out.state.y.Time, squeeze(out.state.y.Data));
xlabel('Time, s');
ylabel('y, m');
grid on;

nexttile;
plot(out.state.yaw.Time, squeeze(out.state.yaw.Data));
hold on;
plot(out.control.phi_desired.Time, squeeze(out.control.phi_desired.Data))
hold off;
xlabel('Time, s');
ylabel('Yaw, rad');
grid on;

nexttile;
plot(out.state.vel.Time, squeeze(out.state.vel.Data));
xlabel('Time, s');
ylabel('Velocity, m/s');
grid on;

figure('Name', 'Control');
tiledlayout(3, 1);

nexttile;
plot(out.control.throttle.Time, squeeze(out.control.throttle.Data));
ylabel('Throttle');
grid on;

nexttile;
plot(out.control.brake.Time, squeeze(out.control.brake.Data));
ylabel('Brake');
grid on;

nexttile;
plot(out.control.steer.Time, squeeze(out.control.steer.Data));
xlabel('Time, s');
ylabel('Steering, rad');
grid on;

figure('Name', 'Trajectory');
plot(squeeze(out.state.x.Data), squeeze(out.state.y.Data), ...
    'LineWidth', 1.5);
xlabel('x, m');
ylabel('y, m');
axis equal;
grid on;