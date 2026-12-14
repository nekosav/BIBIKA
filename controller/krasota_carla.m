%% State

figure('Name', 'State');
tiledlayout(2, 2);

nexttile;
plot(out.state.x.Time, out.state.x.Data);
xlabel('Time, s');
ylabel('x, m');
grid on;

nexttile;
plot(out.state.y.Time, out.state.y.Data);
xlabel('Time, s');
ylabel('y, m');
grid on;

nexttile;
plot(out.state.yaw.Time, out.state.yaw.Data);
hold on;
plot(out.control.phi_desired.Time, ...
     out.control.phi_desired.Data, '--');
hold off;
xlabel('Time, s');
ylabel('Yaw, rad');
legend('Actual', 'Desired', 'Location', 'best');
grid on;

nexttile;
plot(out.state.vel.Time, out.state.vel.Data);
xlabel('Time, s');
ylabel('Velocity, m/s');
grid on;


%% Control

figure('Name', 'Control');
tiledlayout(3, 1);

nexttile;
plot(out.control.throttle.Time, ...
     out.control.throttle.Data);
ylabel('Throttle');
ylim([-0.05, 1.05]);
grid on;

nexttile;
plot(out.control.brake.Time, ...
     out.control.brake.Data);
ylabel('Brake');
ylim([-0.05, 1.05]);
grid on;

nexttile;
plot(out.control.steer.Time, ...
     out.control.steer.Data);
xlabel('Time, s');
ylabel('Steer');
ylim([-1.05, 1.05]);
grid on;


%% Trajectory

figure('Name', 'Trajectory');

plot(out.state.x.Data, out.state.y.Data, ...
    'LineWidth', 1.5);

xlabel('x, m');
ylabel('y, m');
axis equal;
grid on;


%% Export state and control to CSV

t = out.state.x.Time;

data = table(t, 'VariableNames', {'time'});

buses = {'state', 'control'};

for i = 1:numel(buses)

    bus_name = buses{i};
    bus = out.(bus_name);
    fields = fieldnames(bus);

    for j = 1:numel(fields)

        signal_name = fields{j};
        signal = bus.(signal_name);

        if ~isa(signal, 'timeseries')
            continue;
        end

        % Check time synchronization
        assert(isequal(signal.Time(:), t(:)), ...
            'Time mismatch: %s.%s', ...
            bus_name, signal_name);

        % Generate column name
        column_name = [bus_name '_' signal_name];

        % Add signal to the table
        data.(column_name) = signal.Data(:);

    end
end

folder = 'results';

if ~isfolder(folder)
    mkdir(folder);
end

timestamp = char(datetime('now', ...
    'Format', 'yyyyMMdd_HHmmss_SSS'));

filename = fullfile(folder, ...
    ['simulation_' timestamp '.csv']);

writetable(data, filename);

fprintf('Data saved to %s\n', filename);