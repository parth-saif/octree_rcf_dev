function cost = compute_momentum_cost(point, drone_pos, velocity_enu, weight)
% Compute momentum alignment cost
%
% Penalizes points that require changing direction from current velocity.
% Prefers points aligned with current flight direction.
%
% Inputs:
%   point         - 3D candidate recovery point [x, y, z] (ENU)
%   drone_pos     - Current drone position [x, y, z] (ENU)
%   velocity_enu  - Current 3D velocity vector [vx, vy, vz] (ENU frame, m/s)
%   weight        - Weight for this cost component (w_momentum)
%
% Output:
%   cost          - Momentum cost in range [0, weight]
%                   0 = point aligned with velocity (no direction change needed)
%                   weight = point opposite to velocity (requires reversing direction)

    % Check if drone is stationary or nearly stationary
    velocity_magnitude = norm(velocity_enu);
    if velocity_magnitude < 0.1  % Less than 0.1 m/s considered stationary
        % No momentum preference when stationary
        cost = 0;
        return;
    end

    % Direction from drone to candidate point
    direction = point - drone_pos;
    direction_magnitude = norm(direction);

    % Handle case where point is at drone position
    if direction_magnitude < 1e-6
        % Point at drone position - no direction, return zero cost
        cost = 0;
        return;
    end

    % Normalize vectors
    velocity_norm = velocity_enu / velocity_magnitude;
    direction_norm = direction / direction_magnitude;

    % Compute alignment using dot product
    % alignment = 1.0:  point in same direction as velocity (best)
    % alignment = 0.0:  point perpendicular to velocity
    % alignment = -1.0: point opposite to velocity (worst)
    alignment = dot(velocity_norm, direction_norm);

    % Convert alignment to cost
    % alignment =  1 → cost = 0 (aligned, no penalty)
    % alignment =  0 → cost = weight/2 (perpendicular, moderate penalty)
    % alignment = -1 → cost = weight (opposite, maximum penalty)
    cost = weight * (1 - alignment) / 2;

    % Ensure cost is in valid range [0, weight]
    cost = max(0, min(cost, weight));
end
