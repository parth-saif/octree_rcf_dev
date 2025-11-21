function lb = lower_bound(point, node_size, target, circular_zones, polygon_zones, max_cost, max_dist, cost_weights)
% Compute Lower Bound cost (best-case) estimate for an octree node
%
% This function returns the MINIMUM possible cost that could be achieved
% by any point within this octree node. Used for branch pruning.
%
% LB function must be ADMISSIBLE (never overestimate the true minimum cost)
%
% Lower Bound Strategy:
%   - Base: Distance from closest point in node to target
%   - Restricted zones (type=0): Prune if ENTIRE node inside buffer
%   - Geofence zones (type=1): Not used for pruning (handled at leaf level)
%
% Inputs:
%   point           - 3D coordinates [x, y, z] of node center (ENU)
%   node_size       - 3D vector [sx, sy, sz] or scalar defining node half-size
%   target          - Target/recovery point [x, y, z] (ENU)
%   circular_zones  - 16×7 array [cx, cy, cz, radius, min_z, max_z, type]
%   polygon_zones   - 16×36 array [v1x,v1y,...,v16x,v16y, min_z, max_z, type, num_verts]
%   max_cost        - Maximum cost assigned to inside geozone
%   max_dist        - Maximum expected distance for normalization (meters)
%   cost_weights    - 1x6 array [w_x, w_y, w_z, w_momentum, w_yaw, decay_length]
%
% Output:
%   lb              - Lower bound cost estimate
%                     Returns inf if entire node provably violates constraints

    % Initialize output with same type as input for codegen compatibility
    lb = double(0);

    % Ensure node_size is a 3D vector
    if isscalar(node_size)
        node_size = [node_size, node_size, node_size];
    end

    % Compute node bounding box (AABB)
    min_bound = point - node_size;
    max_bound = point + node_size;

    % Maximum distance from node center to any corner (diagonal)
    node_diagonal = norm(node_size);

    % GEO ZONE PRUNING: Only if ENTIRE node violates constraints
    % Only check Restricted zones (type=0) for pruning
    % Geofence zones are not suitable for conservative lower bound pruning

    % Check circular zones (cylinders)
    for i = 1:size(circular_zones, 1)
        % Skip NaN rows
        if isnan(circular_zones(i, 1))
            continue;
        end

        center_zone = circular_zones(i, 1:3);
        radius_zone = circular_zones(i, 4);
        min_z = circular_zones(i, 5);
        max_z = circular_zones(i, 6);
        zone_type = circular_zones(i, 7);

        % Only prune based on Restricted zones (type=0)
        if zone_type == 0
            % Distance from node center to zone surface
            dist_center = distance_point_to_circular_zone(point, center_zone, radius_zone, min_z, max_z);

            % Conservative pruning: only prune if ALL points in node violate constraint
            % Check if even the FARTHEST corner (using bounding sphere) is still within buffer
            % This works for both inside (dist<0) and outside (dist>0) cases:
            %   - If center inside and farthest corner also inside: dist+diagonal < 0 < buffer → prune
            %   - If center outside and farthest corner within buffer: dist+diagonal < buffer → prune
            if dist_center + node_diagonal < 0
                lb = max_cost;  % Entire node violates constraint
                return;
            end
        end
    end

    % Check polygon zones
    for i = 1:size(polygon_zones, 1)
        % Skip NaN rows
        if isnan(polygon_zones(i, 33))
            continue;
        end

        % Extract metadata
        min_z = polygon_zones(i, 33);
        max_z = polygon_zones(i, 34);
        zone_type = polygon_zones(i, 35);
        num_verts = polygon_zones(i, 36);

        % Only prune based on Restricted zones (type=0)
        if zone_type == 0
            % Extract vertices - fixed size for codegen
            vertices = zeros(16, 2);  % Fixed max size
            for v = 1:num_verts
                vertices(v, 1) = polygon_zones(i, (v-1)*2 + 1);
                vertices(v, 2) = polygon_zones(i, (v-1)*2 + 2);
            end

            dist_center = distance_point_to_polygon_zone(point, vertices, num_verts, min_z, max_z);

            % Conservative pruning: only prune if ALL points in node violate constraint
            % Check if even the FARTHEST corner (using bounding sphere) is still within buffer
            if dist_center + node_diagonal < 0
                lb = max_cost;  % Entire node violates buffer constraint
                return;
            end
        end
    end

    % DISTANCE LOWER BOUND (always valid/admissible)
    % Find closest point in the AABB to the target
    closest_point = max(min_bound, min(target, max_bound));

    % Extract distance weights
    w_x = cost_weights(1);
    w_y = cost_weights(2);
    w_z = cost_weights(3);

    % Lower bound is weighted distance from closest point to target
    % Uses same weighting as cost_function for consistency
    lb = compute_distance_cost(closest_point, target, w_x, w_y, w_z);
end
