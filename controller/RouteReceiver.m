classdef RouteReceiver < matlab.System
    % RTE1 TCP route receiver for a Simulink MATLAB System block.
    % CARLA adapter: TCP server 127.0.0.1:25002.
    % Outputs: routeId (uint32), pointCount (uint32),
    %          points (double[1000,2]), updated (logical).
    % Simulation mode: Interpreted execution; assumes little-endian host.

    properties
        Host = '127.0.0.1'
        Port = 25002
        SampleTime = 0.05
        ReconnectSeconds = 1.0
        IncompleteTimeoutSeconds = 4.0
    end

    properties (Access = private)
        Client
        Buffer
        ActiveRouteId
        ActiveCount
        ActivePoints
        HasTried
        RetryTimer
        PartialTimer
        ReceivingPartial
    end

    methods (Access = protected)
        function setupImpl(obj)
            obj.Client = [];
            obj.Buffer = zeros(0, 1, 'uint8');
            obj.ActiveRouteId = uint32(0);
            obj.ActiveCount = uint32(0);
            obj.ActivePoints = zeros(1000, 2);
            obj.HasTried = false;
            obj.RetryTimer = tic;
            obj.PartialTimer = tic;
            obj.ReceivingPartial = false;
        end

        function [routeId, pointCount, points, updated] = stepImpl(obj)
            updated = false;

            if isempty(obj.Client)
                if ~obj.HasTried || toc(obj.RetryTimer) >= obj.ReconnectSeconds
                    obj.HasTried = true;
                    obj.RetryTimer = tic;
                    try
                        obj.Client = tcpclient(obj.Host, obj.Port, ...
                            'Timeout', 1.0, 'ConnectTimeout', 1.0, ...
                            'ByteOrder', 'little-endian');
                        obj.Buffer = zeros(0, 1, 'uint8');
                        obj.ReceivingPartial = false;
                        fprintf('[RTE1] TCP connected to %s:%d\n', obj.Host, obj.Port);
                    catch ME
                        fprintf('[RTE1] Connect failed: %s\n', ME.message);
                        obj.dropConnection();
                    end
                end
            end

            if ~isempty(obj.Client)
                try
                    n = min(double(obj.Client.NumBytesAvailable), 16396);
                    if n > 0
                        bytes = read(obj.Client, n, 'uint8');
                        obj.Buffer = [obj.Buffer; bytes(:)];
                        if ~obj.ReceivingPartial
                            obj.PartialTimer = tic;
                            obj.ReceivingPartial = true;
                        end
                    end

                    while numel(obj.Buffer) >= 12
                        % Reject wrong magic; do not attempt to resynchronize.
                        if ~isequal(obj.Buffer(1:4), uint8('RTE1').')
                            error('RTE1:BadMagic', 'Invalid route magic');
                        end
                        id = typecast(obj.Buffer(5:8).', 'uint32');
                        count = typecast(obj.Buffer(9:12).', 'uint32');

                        if count == 0 || count > 1000
                            obj.sendAck(id, false);
                            error('RTE1:BadCount', 'Unsupported point_count: %u', count);
                        end
                        total = 12 + 16 * double(count);
                        if numel(obj.Buffer) < total
                            break;
                        end

                        payload = obj.Buffer(13:total);
                        xyFlat = typecast(payload.', 'double');
                        xy = reshape(xyFlat, 2, []).';
                        accepted = all(isfinite(xy(:)));

                        if accepted
                            nextPoints = zeros(1000, 2);
                            nextPoints(1:double(count), :) = xy;
                            obj.ActivePoints = nextPoints;
                            obj.ActiveRouteId = id;
                            obj.ActiveCount = count;
                        end

                        obj.sendAck(id, accepted);
                        updated = updated || accepted;
                        obj.Buffer(1:total) = [];
                        obj.ReceivingPartial = ~isempty(obj.Buffer);
                        if obj.ReceivingPartial
                            obj.PartialTimer = tic;
                        end
                    end

                    if obj.ReceivingPartial && ...
                            toc(obj.PartialTimer) > obj.IncompleteTimeoutSeconds
                        error('RTE1:Incomplete', 'Incomplete route timed out');
                    end
                catch ME
                    fprintf('[RTE1] TCP error: %s\n', ME.message);
                    obj.dropConnection();
                end
            end

            routeId = obj.ActiveRouteId;
            pointCount = obj.ActiveCount;
            points = obj.ActivePoints;
        end

        function [s1, s2, s3, s4] = getOutputSizeImpl(~)
            s1 = [1 1];
            s2 = [1 1];
            s3 = [1000 2];
            s4 = [1 1];
        end

        function [t1, t2, t3, t4] = getOutputDataTypeImpl(~)
            t1 = 'uint32';
            t2 = 'uint32';
            t3 = 'double';
            t4 = 'logical';
        end

        function [c1, c2, c3, c4] = isOutputComplexImpl(~)
            c1 = false;
            c2 = false;
            c3 = false;
            c4 = false;
        end

        function [f1, f2, f3, f4] = isOutputFixedSizeImpl(~)
            f1 = true;
            f2 = true;
            f3 = true;
            f4 = true;
        end

        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', ...
                'SampleTime', obj.SampleTime);
        end

        function releaseImpl(obj)
            obj.dropConnection();
        end
    end

    methods (Access = private)
        function sendAck(obj, id, accepted)
            % ACK1 + uint32 route_id + uint8 accepted = 9 bytes.
            ack = [uint8('ACK1'), typecast(uint32(id), 'uint8'), uint8(accepted)];
            write(obj.Client, ack, 'uint8');
            fprintf('[RTE1] route=%u accepted=%d\n', id, accepted);
        end

        function dropConnection(obj)
            if ~isempty(obj.Client)
                try
                    delete(obj.Client);
                catch
                end
            end
            obj.Client = [];
            obj.Buffer = zeros(0, 1, 'uint8');
            obj.ReceivingPartial = false;
            obj.RetryTimer = tic;
        end
    end
end
