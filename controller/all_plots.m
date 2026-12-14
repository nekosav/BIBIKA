plot_experiment({
    'results/simulation_01_straight_nominal.mat'
    'results/simulation_02_straight_lateral_offset.mat'
    'results/simulation_03_straight_heading_offset.mat'
    }, ...
    'Labels', {
        'Без начального отклонения'
        'Начальное смещение'
        'Угловое отклонение 30°'
    }, ...
    'OutputDir', fullfile('report_figures', '01_straight'), ...
    'Visible', 'off');

plot_experiment( ...
    'results/simulation_04_route_nominal.mat', ...
    'OutputDir', fullfile('report_figures', '02_route_nominal'), ...
    'Visible', 'off');

plot_experiment({
    'results/simulation_05_route_low_speed.mat'
    'results/simulation_04_route_nominal.mat'
    'results/simulation_06_route_high_speed.mat'
    }, ...
    'Labels', {
        '2,5 м/с'
        '5 м/с'
        '7,5 м/с'
    }, ...
    'OutputDir', fullfile('report_figures', '03_speed_comparison'), ...
    'Visible', 'off');

plot_experiment({
    'results/simulation_08_route_dense_points.mat'
    'results/simulation_04_route_nominal.mat'
    'results/simulation_07_route_sparse_points.mat'
    }, ...
    'Labels', {
        'Шаг 1 м'
        'Шаг 2,5 м'
        'Шаг 5 м'
    }, ...
    'OutputDir', fullfile('report_figures', '04_resolution_comparison'), ...
    'Visible', 'off');