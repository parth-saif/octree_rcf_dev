function cost = cost_function(point, target, drone_pos, velocity_enu, yaw, circular_zones, polygon_zones, safety_buffer, cost_weights, max_cost, max_dist)
% Compute actual cost for a point (leaf node evaluation)
%
% This function computes the TRUE cost at a specific point in space.
% It is only called at leaf nodes of the octree (maximum depth).
%
% Cost components:
%   1. Geo zone exponential decay cost (soft constraint from zones)
%   2. Line of sight check (hard constraint: max_cost if blocked by Restricted zones)
%   3. Weighted distance to target (x, y, z components weighted separately)
%   4. Momentum cost (prefer points aligned with current velocity direction)
%
% COORDINATE FRAMES:
%   All inputs in ENU (East-North-Up) world frame coordinates
%
% Inputs:
%   point           - 3D coordinates [x, y, z] of candidate recovery point (ENU)
%   target          - Target/goal position [x, y, z] (ENU)
%   drone_pos       - Current drone position [x, y, z] (ENU)
%   velocity_enu    - Current 3D velocity vector [vx, vy, vz] in ENU frame (m/s)
%   yaw             - Current drone heading in radians (ENU frame, 0=East, π/2=North)
%   circular_zones  - 16×7 array [cx, cy, cz, radius, min_z, max_z, type]
%                     type = 0 (Restricted), 1 (Geofence)
%   polygon_zones   - 16×36 array [v1x,v1y,...,v16x,v16y, min_z, max_z, type, num_verts]
%   safety_buffer   - Safety buffer distance around geo zones (meters)
%   cost_weights    - 1x6 array [w_x, w_y, w_z, w_momentum, w_yaw, decay_length]
%   max_cost        - Maximum cost for violations
%   max_dist        - Maximum expected distance for normalization (meters)
%
% Output:
%   cost           - Scalar cost value at this point (lower is better)
%                    Returns max_cost if any constraint is violated

    % Initialize output with same type as input for codegen compatibility
    cost = double(0);

    % Extract weights from array
    % cost_weights = [w_x, w_y, w_z, w_momentum, w_yaw, decay_length]
    w_x = cost_weights(1);
    w_y = cost_weights(2);
    w_z = cost_weights(3);
    w_momentum = cost_weights(4);
    w_yaw = cost_weights(5);
    decay_length = cost_weights(6);

    % Maximum soft costs (distance, momentum, yaw)
    % This is subtracted from max_cost to determine buffer_ceil
    % Ensures boundary points + soft costs don't exceed max_cost
    % Set this based on worst-case sum of all soft costs
    max_soft_cost = 10.0;  % Conservative estimate for sum of all soft costs 

    buffer_ceil = max_cost - max_soft_cost - 0.1; % take away 0.1 for floating point error

    % 1. Geo zone exponential decay cost
    geo_cost = geozone_cost(point, circular_zones, polygon_zones, safety_buffer, decay_length, max_cost, buffer_ceil);

    % If inside zone (geo_cost = max_cost), return max_cost (hard constraint)
    if geo_cost >= max_cost
        cost = max_cost;
        return;
    end
    
    % combine geo cost
    cost = cost + geo_cost;

    % 2. Line of sight check (hard constraint with safety buffer)
    los = los_cost(drone_pos, point, circular_zones, polygon_zones, max_cost);
    if los >= max_cost
        cost = max_cost;
        return;
    end

    % 3. Weighted Euclidean distance cost
    distance_cost = compute_distance_cost(point, target, w_x, w_y, w_z);

    % 4. Momentum cost - penalizes direction changes
    momentum_cost = compute_momentum_cost(point, drone_pos, velocity_enu, w_momentum);

    % 5. Yaw cost - penalizes heading changes
    yaw_cost = compute_yaw_cost(point, drone_pos, yaw, w_yaw);

    % Combine all soft costs
    soft_cost = distance_cost + momentum_cost + yaw_cost;

    % Cap soft costs to ensure total never exceeds max_cost
    % This is critical: boundary points have geo_cost ≈ buffer_ceil
    % If soft_cost exceeds max_soft_cost, total could exceed max_cost
    soft_cost = min(soft_cost, max_soft_cost);

    % Total cost (combine geo cost + capped soft costs)
    % geo_cost is in [0, buffer_ceil] ≈ [0, max_cost-max_soft_cost]
    % soft_cost is in [0, max_soft_cost]
    % Total is guaranteed to be in [0, max_cost]
    cost = cost + soft_cost;

    % Final cap to ensure we never exceed max_cost due to floating point errors
    cost = min(cost, max_cost);
end
