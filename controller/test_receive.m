receiver = RouteReceiver();

for k = 1:400
    [routeId, count, points, updated] = receiver();

    if updated
        fprintf('Received route %d with %d points\n', ...
            routeId, count);

        disp(points(1:double(count), :));
    end

    pause(0.05);
end

release(receiver);