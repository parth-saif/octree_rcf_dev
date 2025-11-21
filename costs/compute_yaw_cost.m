function cost = compute_yaw_cost(point, drone_pos, yaw, weight)
% Compute yaw alignment cost
%
% Penalizes points that require large heading changes from current yaw.
% Prefers points in front of the drone (in the direction it's facing).
%
% Inputs:
%   point         - 3D candidate recovery point [x, y, z] (ENU)
%   drone_pos     - Current drone position [x, y, z] (ENU)
%   yaw           - Current drone heading in radians (ENU frame)
%                   0 = East, π/2 = North, π = West, -π/2 = South
%   weight        - Weight for this cost component (w_yaw)
%
% Output:
%   cost          - Yaw cost in range [0, weight]
%                   0 = point directly ahead (no heading change needed)
%                   weight = point directly behind (requires 180° turn)

    % Direction from drone to candidate point (2D, ignore z)
    direction_2d = point(1:2) - drone_pos(1:2);
    direction_magnitude = norm(direction_2d);

    % Handle case where point is at drone position
    if direction_magnitude < 1e-6
        % Point at drone position - no direction, return zero cost
        cost = 0;
        return;
    end

    % Angle of direction vector in ENU frame
    % atan2(y, x) returns angle in range [-π, π]
    direction_angle = atan2(direction_2d(2), direction_2d(1));

    % Compute angle difference between drone yaw and direction to point
    % Wrap to [-π, π] range
    angle_diff = wrapToPi(direction_angle - yaw);

    % Normalize angle difference to [0, 1]
    % angle_diff = 0   → normalized = 0 (directly ahead)
    % angle_diff = ±π  → normalized = 1 (directly behind)
    normalized = abs(angle_diff) / pi;

    % Apply weight
    cost = weight * normalized;

    % Ensure cost is in valid range [0, weight]
    cost = max(0, min(cost, weight));
end


function angle_wrapped = wrapToPi(angle)
% Wrap angle to range [-π, π]
%
% Input:
%   angle - Angle in radians (any range)
%
% Output:
%   angle_wrapped - Angle wrapped to [-π, π]

    angle_wrapped = mod(angle + pi, 2*pi) - pi;
end
