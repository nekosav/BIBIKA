figure;
hold on;
grid on;
axis equal;

x_log = out.x_log.Data(:);
y_log = out.y_log.Data(:);
vel_lof = out.vel_log.Data(:);
% s = out.dist_to_AB.Data(:);
% route = out.points.Data(:, :);
% pointCount = out.pointCount.Data(1);
% route = route(1:pointCount, :);

route = pointsDebug(1:pointCountDebug, :);



% for i = 1:length(s)
%     fprintf("%f %f %f\n", x_log(i), y_log(i), s(i))
% end

plot(route(:,1), route(:,2), 'ro--', ...
    'LineWidth', 1.5, 'MarkerSize', 7);

plot(x_log(:), y_log(:), 'b-', ...
    'LineWidth', 1.5);

xlabel('X, м');
ylabel('Y, м');
title('Движение автомобиля по маршруту');

legend('Заданный маршрут', 'Траектория автомобиля');


s = out.dist_to_AB.Data(:);
t = out.dist_to_AB.Time(:);

MAE = trapz(t, abs(s)) / (t(end)-t(1));

RMSE = sqrt(trapz(t, s.^2) / (t(end)-t(1)));

MaxError = max(abs(s));

IAE = trapz(t, abs(s));
ISE = trapz(t, s.^2);

fprintf('MAE       = %.4f m\n', MAE);
fprintf('RMSE      = %.4f m\n', RMSE);
fprintf('Max error = %.4f m\n', MaxError);
fprintf('IAE       = %.4f m*s\n', IAE);
fprintf('ISE       = %.4f m^2*s\n', ISE);