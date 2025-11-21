function [best_point, best_cost] = SPOT(center, spatial_bounds, max_depth, ...
                                                 target, drone_pos, velocity_enu, yaw, ...
                                                 circular_zones, polygon_zones, safety_buffer, ...
                                                 rotation_matrix, cost_weights, max_cost, max_dist)
%  Spatial Pruning via Octree Traversal (SPOT) -  Deterministic global
%  optimisation that uses a branch-and-bound approach on a bounded
%  spatial-tree representation of search region.
%
% Uses explicit stack instead of recursion and stores lower bounds
% to avoid redundant computation.
%
% Uses depth-first search strategy for determinism and fixed-length arrays
% for codegen
%
% COORDINATE FRAMES:
%   World frame: ENU (East-North-Up) - fixed to ground
%   Body frame: FLU (Forward-Left-Up) - rotates with drone
%
%   The octree search box is aligned with the drone's body frame and then
%   transformed to world (ENU) coordinates using the rotation matrix.
%
% Inputs:
%   center          - 3D point [x, y, z] where octree is centered (ENU world frame)
%                     Typically the drone's current position in ENU coordinates
%   spatial_bounds  - Scalar or 3D vector [sx, sy, sz] defining half-size of
%                     root octree in BODY frame (meters)
%                     If scalar, same size used in all three body-frame directions
%   max_depth       - Maximum depth of octree (leaf level)
%   target          - Target/goal position [x, y, z] (ENU world frame)
%   drone_pos       - Current drone position [x, y, z] (ENU world frame)
%                     -> could be same as centre, but mainly used for LoS
%   velocity_enu    - Current 3D velocity vector [vx, vy, vz] in ENU frame (m/s)
%   yaw             - Current drone heading in radians (ENU frame, 0=East, π/2=North)
%   circular_zones  - 16×7 array [cx, cy, cz, radius, min_z, max_z, type] (ENU)
%                     type = 0 (Restricted), 1 (Geofence)
%                     Cylinders with altitude bounds
%   polygon_zones   - 16×36 array [v1x,v1y,...,v16x,v16y, min_z, max_z, type, num_verts]
%                     Fixed-size array with up to 16 vertices per polygon
%   safety_buffer   - Safety buffer distance around geo zones (meters)
%   rotation_matrix - 3x3 rotation matrix (default: eye(3))
%                     Use rpy_to_rotation_matrix(roll, pitch, yaw_angle)
%                     Transforms body frame → ENU world frame (v_world = R * v_body)
%   cost_weights    - 1x6 array [w_x, w_y, w_z, w_momentum, w_yaw, decay_length]
%   max_cost        - Maximum cost for violations (replaces inf for codegen)
%   max_dist        - Maximum expected distance for normalization (meters)
%
% Outputs:
%   best_point      - 3D coordinates [x, y, z] of best solution (ENU world frame)
%   best_cost       - Cost value at the best solution
%   node_history    - (Optional) Struct with fields:
%                     .centers - Nx3 array of node centers
%                     .sizes - Nx3 array of node half-sizes
%                     .depths - Nx1 array of node depths
%                     .costs - Nx1 array of node costs/lower bounds
%                     .states - Nx1 cell array {'pruned', 'evaluated', 'expanded', 'best'}
%                     .num_nodes - Total number of nodes tracked

    % Default rotation matrix (no rotation)
    if nargin < 9 || isempty(rotation_matrix)
        rotation_matrix = eye(3);
    end


    % Ensure spatial_bounds is a 3D vector (codegen compatible)
    if isscalar(spatial_bounds)
        sb = spatial_bounds;
        spatial_bounds = [sb, sb, sb];
    else
        spatial_bounds = spatial_bounds(1:3);
    end

    % Pre-allocate fixed-size explicit stacks for Last-In-First-Out use instead of
    % recursion
    % Issues with recursion:
    %   - MATLAB CODER limits of recursion depth
    %   - system call stack frame size: a recursive call stores all variables
    %   - unpredictable memory allocation
    %   - adds a little overhead
    %
    % Explicit stack method:
    %   - Direct control over memory allocation for any depth size
    %   - uses heap memory which is typically larger
    %   - faster direct array access operation
    %   - more predictable

    % We use fixed-size arrays for compliance to MISRA C
    % Can use a lot of memory if d is large. Better to use d > 6.
    % e.g. with depth d= 4 -> N = 8^4 = 4096 potential points -> 2MB
    % allocation
    max_nodes = 8^(max_depth + 1); % max possible nodes without pruning

    % allocate the following node data in the stack: centres, sizes, depth-level,
    % lower-bound
    stack_centers = zeros(max_nodes, 3);
    stack_sizes = zeros(max_nodes, 3);
    stack_depths = zeros(max_nodes, 1);
    stack_lower_bounds = zeros(max_nodes, 1);
    stack_top = 0;  % Stack pointer

    % Initialize best solution
    % also save best point and best cost
    best_cost = max_cost;  % Initialize to max_cost (no feasible solution found yet)
    best_point = zeros(1, 3);

    % Compute root lower bound
    root_lb = lower_bound(center, spatial_bounds, target, circular_zones, polygon_zones, max_cost, max_dist, cost_weights);

    % Push root node onto stack
    stack_top = stack_top + 1;
    stack_centers(stack_top, :) = center;
    stack_sizes(stack_top, :) = spatial_bounds;
    stack_depths(stack_top) = 0;
    stack_lower_bounds(stack_top) = root_lb;

    % Depth-First search using explicit stack -> push-pop approach
    while stack_top > 0 % loop over nodes
        % Pop node out from stack
        current_center = stack_centers(stack_top, :);
        current_size = stack_sizes(stack_top, :);
        current_depth = stack_depths(stack_top);
        current_lb = stack_lower_bounds(stack_top);
        stack_top = stack_top - 1;

        % Prune if lower bound exceeds best cost
        if current_lb >= best_cost
            continue; % skip to next loop
        end

        % If leaf node -> evaluate actual cost
        if current_depth >= max_depth
            actual_cost = cost_function(current_center, target, drone_pos, velocity_enu, yaw, ...
                                       circular_zones, polygon_zones, safety_buffer, ...
                                        cost_weights, max_cost, max_dist);

            if actual_cost < best_cost
                best_cost = actual_cost;
                best_point = current_center;
            end
            continue;
        end

        child_size = current_size / 2;
        offset = child_size / 2;

        % 8 octant offsets in BODY frame (Forward/Left/Up directions)
        % Each row: [±X_body, ±Y_body, ±Z_body]
        octant_signs_local = [
            -1, -1, -1;  % Back-Right-Down
            +1, -1, -1;  % Forward-Right-Down
            -1, +1, -1;  % Back-Left-Down
            +1, +1, -1;  % Forward-Left-Down
            -1, -1, +1;  % Back-Right-Up
            +1, -1, +1;  % Forward-Right-Up
            -1, +1, +1;  % Back-Left-Up
            +1, +1, +1;  % Forward-Left-Up
        ];

        % Scale by offset distance (meters in body frame)
        child_offsets_local = octant_signs_local .* offset;

        % Transform offsets from body frame to ENU world frame using
        % rotation matrix from roll,pitch,yaw
        child_offsets_world = (rotation_matrix * child_offsets_local')';

        % Compute child centers in ENU world frame
        % Add transformed offsets to current center position
        child_centers = current_center + child_offsets_world;

        % Compute lower bounds for all children
        child_lbs = zeros(8, 1);
        for i = 1:8
            child_lbs(i) = lower_bound(child_centers(i, :), child_size, ...
                                      target, circular_zones, polygon_zones, max_cost, max_dist, cost_weights);
        end

        % Sort children by lower bound (best last, so it's popped first in DFS)
        [~, sort_idx] = sort(child_lbs, 'descend');

        % Push children onto stack in reverse order (best will be on top)
        for i = 1:8 % loop over childer
            idx = sort_idx(i);
            if child_lbs(idx) < best_cost % if lowerbound cost is < best_cost so far
                stack_top = stack_top + 1; % keep looking
                if stack_top > max_nodes % this shouldnt be activated but here for completeness
                    error('Stack overflow. Increase max_nodes.');
                end
                stack_centers(stack_top, :) = child_centers(idx, :); % push child to stack
                stack_sizes(stack_top, :) = child_size;
                stack_depths(stack_top) = current_depth + 1;
                stack_lower_bounds(stack_top) = child_lbs(idx);
            end
        end
    end

    if best_cost >= max_cost % if no points valid, return current drone position
        warning('No valid solution found. Returning center point.');
        best_point = center;
    end
end
