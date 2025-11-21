% Test Lower Bound Admissibility
% Verify that lower_bound(node) <= min(actual_cost(points in node))
% This is CRITICAL for SPOT correctness

clear; clc;

addpath('geometry');
addpath('costs');

fprintf('==== LOWER BOUND ADMISSIBILITY TEST ====\n\n');

%% Setup
% Place drone to the side of the zone to avoid LOS intersection
drone_pos = [20, 0, 0];  % Far to the East
zone_center = [0, 15, 0];
zone_radius = 5.0;
zone_min_z = -10;
zone_max_z = 10;
target = [0, 30, 0];

safety_buffer = 2.5;
cost_weights = [1.0, 1.0, 0.5, 2.0, 1.0, 2.0];  % [w_x, w_y, w_z, w_momentum, w_yaw, decay_length]
max_cost = 500.0;
max_dist = 500.0;

% Velocity and yaw for testing (stationary, facing East)
velocity_enu = [0, 0, 0];
yaw = 0;  % Facing East

fprintf('Setup:\n');
fprintf('  Drone: [%.1f, %.1f, %.1f]\n', drone_pos);
fprintf('  Zone: center [%.1f, %.1f, %.1f], radius %.1f\n', zone_center, zone_radius);
fprintf('  Target: [%.1f, %.1f, %.1f]\n', target);
fprintf('  safety_buffer: %.2f m\n', safety_buffer);
fprintf('  max_cost: %.1f\n\n', max_cost);

circular_zones = nan(16, 7);
% Use type=0 (Restricted) - drone is placed to the side to avoid LOS blocking
circular_zones(1, :) = [zone_center, zone_radius, zone_min_z, zone_max_z, 0];
polygon_zones = nan(16, 36);

%% Test nodes at various positions and depths
fprintf('=== TESTING NODES AT VARIOUS DEPTHS ===\n\n');

% Define test nodes: [center_x, center_y, center_z, size, depth, description]
test_nodes = {
    % Depth 0 (root node)
    {[0, 0, 0], 10, 0, 'Root node at drone'},

    % Depth 1
    {[5, 5, 0], 5, 1, 'Node partially overlapping zone'},
    {[-5, 5, 0], 5, 1, 'Node far from zone'},

    % Depth 2
    {[0, 15, 0], 2.5, 2, 'Node centered on zone center'},
    {[0, 20, 0], 2.5, 2, 'Node on zone boundary'},
    {[0, 22, 0], 2.5, 2, 'Node in safety buffer'},
    {[0, 25, 0], 2.5, 2, 'Node between zone and target'},
    {[0, 30, 0], 2.5, 2, 'Node at target'},
    {[10, 20, 0], 2.5, 2, 'Node to side of zone'},

    % Depth 3 (smaller nodes)
    {[0, 10, 0], 1.25, 3, 'Small node on near edge of zone'},
    {[0, 21, 0], 1.25, 3, 'Small node just outside zone'},
    {[5, 15, 0], 1.25, 3, 'Small node adjacent to zone'},

    % Depth 4 (very small nodes)
    {[0, 19.5, 0], 0.625, 4, 'Tiny node near boundary'},
    {[0, 27, 0], 0.625, 4, 'Tiny node close to target'},

    % Depth 5 (leaf nodes)
    {[0, 20.1, 0], 0.3125, 5, 'Leaf just outside boundary'},
    {[0, 29.9, 0], 0.3125, 5, 'Leaf near target'},
};

num_violations = 0;
max_violation = 0;
all_results = cell(length(test_nodes), 1);

fprintf('%-40s | %8s | %8s | %8s | %8s | %10s | %s\n', ...
        'Node Description', 'LB', 'Min Cost', 'Max Cost', 'Violation', 'Status', '');
fprintf('%s\n', repmat('-', 1, 120));

for i = 1:length(test_nodes)
    node_center = test_nodes{i}{1};
    node_size = test_nodes{i}{2};
    node_depth = test_nodes{i}{3};
    description = test_nodes{i}{4};

    % Compute lower bound
    lb = lower_bound(node_center, node_size, target, circular_zones, polygon_zones, max_cost, max_dist, cost_weights);

    % Sample points within node: 8 corners + center
    offsets = [
        -1, -1, -1;
        +1, -1, -1;
        -1, +1, -1;
        +1, +1, -1;
        -1, -1, +1;
        +1, -1, +1;
        -1, +1, +1;
        +1, +1, +1;
         0,  0,  0;
    ];

    sample_points = node_center + offsets * node_size;
    sample_costs = zeros(size(sample_points, 1), 1);

    for j = 1:size(sample_points, 1)
        sample_costs(j) = cost_function(sample_points(j, :), target, drone_pos, velocity_enu, yaw, ...
                                       circular_zones, polygon_zones, safety_buffer, ...
                                       cost_weights, max_cost, max_dist);
    end

    min_cost = min(sample_costs);
    max_cost_in_node = max(sample_costs);

    % Check admissibility: LB must be <= min(actual costs)
    violation = lb - min_cost;
    is_admissible = (violation <= 1e-6);  % Allow small numerical tolerance

    status_str = '✓ PASS';
    if ~is_admissible
        status_str = '✗ FAIL';
        num_violations = num_violations + 1;
        max_violation = max(max_violation, violation);
    end

    fprintf('%-40s | %8.2f | %8.2f | %8.2f | %8.2f | %10s |\n', ...
            description, lb, min_cost, max_cost_in_node, violation, status_str);

    % Store result
    all_results{i} = struct('center', node_center, 'size', node_size, 'depth', node_depth, ...
                            'lb', lb, 'min_cost', min_cost, 'max_cost', max_cost_in_node, ...
                            'violation', violation, 'admissible', is_admissible);
end

fprintf('%s\n\n', repmat('-', 1, 120));

%% Detailed analysis of violations
if num_violations > 0
    fprintf('=== INADMISSIBLE NODES DETECTED ===\n\n');
    fprintf('Number of violations: %d / %d\n', num_violations, length(test_nodes));
    fprintf('Maximum violation: %.4f\n\n', max_violation);

    fprintf('Details of inadmissible nodes:\n');
    for i = 1:length(all_results)
        if ~all_results{i}.admissible
            fprintf('\nNode %d: %s\n', i, test_nodes{i}{4});
            fprintf('  Center: [%.2f, %.2f, %.2f]\n', all_results{i}.center);
            fprintf('  Size: %.4f\n', all_results{i}.size);
            fprintf('  Lower bound: %.4f\n', all_results{i}.lb);
            fprintf('  Min actual cost: %.4f\n', all_results{i}.min_cost);
            fprintf('  Violation: %.4f\n', all_results{i}.violation);
            fprintf('  ✗ Lower bound EXCEEDS minimum actual cost!\n');
            fprintf('  This can cause SPOT to incorrectly prune this node.\n');
        end
    end
    fprintf('\n');
end

%% Grid-based admissibility test
fprintf('=== GRID-BASED COMPREHENSIVE TEST ===\n\n');
fprintf('Testing nodes on a grid to find spatial patterns of inadmissibility...\n\n');

grid_violations = 0;
grid_tests = 0;

% Test grid of nodes at a fixed depth
test_depth = 3;
test_size = 1.25;
x_centers = linspace(-5, 15, 15);
y_centers = linspace(5, 35, 25);

violation_map = zeros(length(y_centers), length(x_centers));

for i = 1:length(x_centers)
    for j = 1:length(y_centers)
        node_center = [x_centers(i), y_centers(j), 0];

        % Compute lower bound
        lb = lower_bound(node_center, test_size, target, circular_zones, polygon_zones, max_cost, max_dist, cost_weights);

        % Sample center and 8 corners
        offsets = [
            -1, -1, 0;
            +1, -1, 0;
            -1, +1, 0;
            +1, +1, 0;
             0,  0, 0;
        ];

        sample_points = node_center + offsets * test_size;
        sample_costs = zeros(size(sample_points, 1), 1);

        for k = 1:size(sample_points, 1)
            sample_costs(k) = cost_function(sample_points(k, :), target, drone_pos, velocity_enu, yaw, ...
                                           circular_zones, polygon_zones, safety_buffer, ...
                                           cost_weights, max_cost, max_dist);
        end

        min_cost = min(sample_costs);
        violation = lb - min_cost;

        violation_map(j, i) = violation;
        grid_tests = grid_tests + 1;

        if violation > 1e-6
            grid_violations = grid_violations + 1;
        end
    end
end

fprintf('Grid test results:\n');
fprintf('  Nodes tested: %d\n', grid_tests);
fprintf('  Inadmissible nodes: %d (%.1f%%)\n', grid_violations, 100 * grid_violations / grid_tests);
fprintf('  Maximum violation: %.4f\n\n', max(violation_map(:)));

% Plot violation heatmap
figure('Position', [100, 100, 1200, 500]);

subplot(1, 2, 1);
imagesc(x_centers, y_centers, violation_map);
set(gca, 'YDir', 'normal');
colorbar;
colormap(jet);
hold on;

% Draw zone
theta = linspace(0, 2*pi, 100);
zone_x = zone_center(1) + zone_radius * cos(theta);
zone_y = zone_center(2) + zone_radius * sin(theta);
plot(zone_x, zone_y, 'w-', 'LineWidth', 2);

% Draw buffer
buffer_x = zone_center(1) + (zone_radius + safety_buffer) * cos(theta);
buffer_y = zone_center(2) + (zone_radius + safety_buffer) * sin(theta);
plot(buffer_x, buffer_y, 'w--', 'LineWidth', 2);

% Mark points
plot(drone_pos(1), drone_pos(2), 'wo', 'MarkerSize', 10, 'MarkerFaceColor', 'w');
plot(target(1), target(2), 'w*', 'MarkerSize', 15, 'LineWidth', 2);

xlabel('X (East) [m]');
ylabel('Y (North) [m]');
title('Lower Bound Violation Map (LB - min\_cost)');
axis equal;
xlim([x_centers(1), x_centers(end)]);
ylim([y_centers(1), y_centers(end)]);

% Plot histogram of violations
subplot(1, 2, 2);
histogram(violation_map(:), 50);
hold on;
xline(0, 'r--', 'LineWidth', 2, 'Label', 'Admissible Threshold');
xlabel('Violation (LB - min\_cost)');
ylabel('Count');
title('Distribution of Violations');
grid on;

%% Summary
fprintf('========================================\n');
fprintf('SUMMARY\n');
fprintf('========================================\n\n');

total_tests = length(test_nodes) + grid_tests;
total_violations = num_violations + grid_violations;

if total_violations == 0
    fprintf('✓✓✓ ALL TESTS PASSED ✓✓✓\n\n');
    fprintf('Lower bound is ADMISSIBLE everywhere:\n');
    fprintf('  - Total nodes tested: %d\n', total_tests);
    fprintf('  - All lower bounds <= actual costs\n');
    fprintf('  - SPOT pruning is CORRECT\n');
else
    fprintf('✗✗✗ INADMISSIBILITY DETECTED ✗✗✗\n\n');
    fprintf('Lower bound is NOT ALWAYS admissible:\n');
    fprintf('  - Total nodes tested: %d\n', total_tests);
    fprintf('  - Inadmissible nodes: %d (%.1f%%)\n', total_violations, 100 * total_violations / total_tests);
    fprintf('  - Maximum violation: %.4f\n', max(max_violation, max(violation_map(:))));
    fprintf('\n');
    fprintf('⚠ WARNING: SPOT may incorrectly prune nodes with good solutions!\n');
    fprintf('This explains why SPOT picks suboptimal points.\n');
end

fprintf('\n==== TEST COMPLETE ====\n');
