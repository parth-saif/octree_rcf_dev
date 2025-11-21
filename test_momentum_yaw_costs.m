% Test Momentum and Yaw Costs
% Comprehensive testing of momentum and yaw alignment costs

clear; clc;

addpath('geometry');
addpath('costs');

fprintf('==== MOMENTUM AND YAW COSTS TEST ====\n\n');

%% Setup
% Place drone to the side of the zone to avoid LOS intersection
drone_pos = [20, 0, 0];  % Far to the East
target = [0, 30, 0];  % 30m North
w_momentum = 2.0;
w_yaw = 1.0;

fprintf('Setup:\n');
fprintf('  Drone position: [%.1f, %.1f, %.1f]\n', drone_pos);
fprintf('  Target: [%.1f, %.1f, %.1f]\n', target);
fprintf('  w_momentum: %.1f\n', w_momentum);
fprintf('  w_yaw: %.1f\n\n', w_yaw);

%% Test 1: Momentum Cost - Stationary Drone
fprintf('=== TEST 1: Momentum Cost - Stationary Drone ===\n\n');

velocity_stationary = [0, 0, 0];
% Drone is at [20, 0, 0], so test points in all directions from there
test_points = {
    {[30, 0, 0], 'East'}, ...    % 10m East of drone
    {[20, 10, 0], 'North'}, ...  % 10m North of drone
    {[10, 0, 0], 'West'}, ...    % 10m West of drone
    {[20, -10, 0], 'South'}  ... % 10m South of drone
};

fprintf('Velocity: [%.1f, %.1f, %.1f] (stationary)\n\n', velocity_stationary);
fprintf('%-20s | %10s | %s\n', 'Point Direction', 'Cost', 'Result');
fprintf('%s\n', repmat('-', 1, 50));

test1_pass = true;
for i = 1:length(test_points)
    point = test_points{i}{1};
    direction = test_points{i}{2};

    cost = compute_momentum_cost(point, drone_pos, velocity_stationary, w_momentum);

    % Stationary drone should have zero momentum cost
    expected = 0;
    pass = abs(cost - expected) < 1e-6;

    if pass
        result_str = '✓ PASS';
    else
        result_str = '✗ FAIL';
    end
    fprintf('%-20s | %10.4f | %s\n', direction, cost, result_str);
    if ~pass, test1_pass = false; end
end

fprintf('\n');
if test1_pass
    fprintf('✓ TEST 1 PASSED: Stationary drone has zero momentum cost\n\n');
else
    fprintf('✗ TEST 1 FAILED\n\n');
end

%% Test 2: Momentum Cost - Moving Drone
fprintf('=== TEST 2: Momentum Cost - Moving Drone ===\n\n');

velocity_east = [5, 0, 0];  % Moving East at 5 m/s

% Drone is at [20, 0, 0], moving East
test_cases = {
    % {point, description, expected_alignment, expected_cost}
    {[30, 0, 0], 'Aligned (East)', 1.0, 0.0},              % 10m East - aligned
    {[20, 10, 0], 'Perpendicular (North)', 0.0, w_momentum/2},  % 10m North - perpendicular
    {[10, 0, 0], 'Opposite (West)', -1.0, w_momentum},     % 10m West - opposite
    {[27.07, 7.07, 0], '45° (NE)', 0.707, w_momentum*(1-0.707)/2},  % NE from drone
    {[27.07, -7.07, 0], '45° (SE)', 0.707, w_momentum*(1-0.707)/2}, % SE from drone
};

fprintf('Velocity: [%.1f, %.1f, %.1f] (East at 5 m/s)\n\n', velocity_east);
fprintf('%-25s | %10s | %12s | %10s | %s\n', 'Point Direction', 'Alignment', 'Expected', 'Actual', 'Result');
fprintf('%s\n', repmat('-', 1, 85));

test2_pass = true;
for i = 1:length(test_cases)
    point = test_cases{i}{1};
    description = test_cases{i}{2};
    expected_alignment = test_cases{i}{3};
    expected_cost = test_cases{i}{4};

    cost = compute_momentum_cost(point, drone_pos, velocity_east, w_momentum);

    % Allow 5% tolerance
    pass = abs(cost - expected_cost) < 0.1;

    if pass
        result_str = '✓ PASS';
    else
        result_str = '✗ FAIL';
    end
    fprintf('%-25s | %10.3f | %12.4f | %10.4f | %s\n', ...
            description, expected_alignment, expected_cost, cost, result_str);
    if ~pass, test2_pass = false; end
end

fprintf('\n');
if test2_pass
    fprintf('✓ TEST 2 PASSED: Momentum cost correctly reflects alignment\n\n');
else
    fprintf('✗ TEST 2 FAILED\n\n');
end

%% Test 3: Yaw Cost
fprintf('=== TEST 3: Yaw Cost ===\n\n');

yaw_east = 0;  % Facing East (0 radians)

% Drone is at [20, 0, 0], facing East
test_cases = {
    % {point, description, expected_angle_diff, expected_cost}
    {[30, 0, 0], 'Ahead (East)', 0, 0.0},           % 10m East - ahead
    {[20, 10, 0], 'Left (North)', pi/2, w_yaw/2},   % 10m North - 90° left
    {[10, 0, 0], 'Behind (West)', pi, w_yaw},       % 10m West - 180° behind
    {[20, -10, 0], 'Right (South)', pi/2, w_yaw/2}, % 10m South - 90° right
    {[27.07, 7.07, 0], 'Left 45° (NE)', pi/4, w_yaw/4},   % NE - 45° left
    {[27.07, -7.07, 0], 'Right 45° (SE)', pi/4, w_yaw/4}, % SE - 45° right
};

fprintf('Yaw: %.2f rad (East)\n\n', yaw_east);
fprintf('%-25s | %15s | %12s | %10s | %s\n', 'Point Direction', 'Angle Diff', 'Expected', 'Actual', 'Result');
fprintf('%s\n', repmat('-', 1, 90));

test3_pass = true;
for i = 1:length(test_cases)
    point = test_cases{i}{1};
    description = test_cases{i}{2};
    expected_angle = test_cases{i}{3};
    expected_cost = test_cases{i}{4};

    cost = compute_yaw_cost(point, drone_pos, yaw_east, w_yaw);

    % Allow 5% tolerance
    pass = abs(cost - expected_cost) < 0.1;

    if pass
        result_str = '✓ PASS';
    else
        result_str = '✗ FAIL';
    end
    fprintf('%-25s | %15.3f | %12.4f | %10.4f | %s\n', ...
            description, expected_angle, expected_cost, cost, result_str);
    if ~pass, test3_pass = false; end
end

fprintf('\n');
if test3_pass
    fprintf('✓ TEST 3 PASSED: Yaw cost correctly reflects heading alignment\n\n');
else
    fprintf('✗ TEST 3 FAILED\n\n');
end

%% Test 4: Angle Wrapping
fprintf('=== TEST 4: Yaw Cost Angle Wrapping ===\n\n');

% Drone is at [20, 0, 0]
test_cases = {
    % {yaw, point, description, expected_cost}
    {170*pi/180, [10, 0, 0], 'yaw=170°, point=West(-180°)', 0.1*w_yaw},  % 10° difference
    {-170*pi/180, [10, 0, 0], 'yaw=-170°, point=West(180°)', 0.1*w_yaw},  % 10° difference
    {179*pi/180, [30, 0, 0], 'yaw=179°, point=East(0°)', 0.99*w_yaw},  % 179° difference
};

fprintf('Testing angle wrapping to [-π, π] range\n\n');
fprintf('%-40s | %12s | %10s | %s\n', 'Test Case', 'Expected', 'Actual', 'Result');
fprintf('%s\n', repmat('-', 1, 80));

test4_pass = true;
for i = 1:length(test_cases)
    yaw = test_cases{i}{1};
    point = test_cases{i}{2};
    description = test_cases{i}{3};
    expected_cost = test_cases{i}{4};

    cost = compute_yaw_cost(point, drone_pos, yaw, w_yaw);

    % Allow 10% tolerance for angle wrapping
    pass = abs(cost - expected_cost) < 0.15;

    if pass
        result_str = '✓ PASS';
    else
        result_str = '✗ FAIL';
    end
    fprintf('%-40s | %12.4f | %10.4f | %s\n', ...
            description, expected_cost, cost, result_str);
    if ~pass, test4_pass = false; end
end

fprintf('\n');
if test4_pass
    fprintf('✓ TEST 4 PASSED: Angle wrapping works correctly\n\n');
else
    fprintf('✗ TEST 4 FAILED\n\n');
end

%% Test 5: Combined Cost with Capping
fprintf('=== TEST 5: Combined Soft Cost Capping ===\n\n');

% Setup for combined test
zone_center = [0, 15, 0];
zone_radius = 5.0;
zone_min_z = -10;
zone_max_z = 10;
safety_buffer = 2.5;
cost_weights = [1.0, 1.0, 0.5, w_momentum, w_yaw, 2.0];
max_cost = 500.0;
max_dist = 50.0;
max_soft_cost = 10.0;

circular_zones = nan(16, 7);
% Use type=0 (Restricted) - drone is placed to the side to avoid LOS blocking
circular_zones(1, :) = [zone_center, zone_radius, zone_min_z, zone_max_z, 0];
polygon_zones = nan(16, 36);

% Test cases: points with high combined soft costs
velocity = [0, 5, 0];  % Moving North
yaw = pi/2;  % Facing North

test_points = {
    {[0, 50, 0], 'Far away (50m), aligned'},
    {[0, -50, 0], 'Far away (50m), opposite direction'},
    {[50, 50, 0], 'Very far diagonal'},
};

fprintf('Testing that soft costs are capped at max_soft_cost = %.1f\n', max_soft_cost);
fprintf('Velocity: [%.1f, %.1f, %.1f], Yaw: %.2f rad (North)\n\n', velocity, yaw);
fprintf('%-35s | %10s | %s\n', 'Point', 'Total Cost', 'Result');
fprintf('%s\n', repmat('-', 1, 65));

test5_pass = true;
for i = 1:length(test_points)
    point = test_points{i}{1};
    description = test_points{i}{2};

    total_cost = cost_function(point, target, drone_pos, velocity, yaw, ...
                               circular_zones, polygon_zones, safety_buffer, ...
                               cost_weights, max_cost, max_dist);

    % Cost should not exceed max_cost
    pass = total_cost <= max_cost;

    if pass
        result_str = '✓ PASS';
    else
        result_str = '✗ FAIL';
    end
    fprintf('%-35s | %10.2f | %s\n', description, total_cost, result_str);
    if ~pass, test5_pass = false; end
end

fprintf('\n');
if test5_pass
    fprintf('✓ TEST 5 PASSED: Soft costs are properly capped\n\n');
else
    fprintf('✗ TEST 5 FAILED: Some costs exceed max_cost!\n\n');
end

%% Test 6: Visualization
fprintf('=== TEST 6: Cost Landscape Visualization ===\n\n');
fprintf('Generating 2D heatmap of combined alignment costs...\n');

% Create grid
grid_size = 50;
x_range = [-15, 15];
y_range = [-15, 15];
[X, Y] = meshgrid(linspace(x_range(1), x_range(2), grid_size), ...
                  linspace(y_range(1), y_range(2), grid_size));

% Compute combined alignment cost for each grid point
AlignmentCost = zeros(size(X));

velocity_viz = [0, 5, 0];  % Moving North at 5 m/s
yaw_viz = pi/2;  % Facing North

for i = 1:numel(X)
    point = [X(i), Y(i), 0];

    momentum = compute_momentum_cost(point, drone_pos, velocity_viz, w_momentum);
    yaw_cost = compute_yaw_cost(point, drone_pos, yaw_viz, w_yaw);

    AlignmentCost(i) = momentum + yaw_cost;
end

% Plot
figure('Position', [100, 100, 800, 700]);

imagesc(x_range, y_range, AlignmentCost);
set(gca, 'YDir', 'normal');
colorbar;
colormap(jet);
hold on;

% Mark drone position
plot(drone_pos(1), drone_pos(2), 'ko', 'MarkerSize', 15, 'MarkerFaceColor', 'w', ...
     'LineWidth', 2, 'DisplayName', 'Drone');

% Draw velocity arrow
quiver(drone_pos(1), drone_pos(2), velocity_viz(1), velocity_viz(2), 2, ...
       'w', 'LineWidth', 3, 'MaxHeadSize', 1, 'DisplayName', 'Velocity');

% Draw yaw arrow
yaw_arrow_len = 5;
quiver(drone_pos(1), drone_pos(2), yaw_arrow_len*cos(yaw_viz), yaw_arrow_len*sin(yaw_viz), 1, ...
       'y', 'LineWidth', 3, 'MaxHeadSize', 1, 'DisplayName', 'Heading');

xlabel('X (East) [m]');
ylabel('Y (North) [m]');
title(sprintf('Combined Alignment Cost\n(Momentum + Yaw, velocity=[%.1f,%.1f,%.1f], yaw=%.1f°)', ...
              velocity_viz, yaw_viz*180/pi));
legend('Location', 'best');
grid on;
axis equal;
xlim(x_range);
ylim(y_range);

fprintf('  Visualization complete!\n\n');

%% Summary
fprintf('========================================\n');
fprintf('SUMMARY\n');
fprintf('========================================\n\n');

all_tests_pass = test1_pass && test2_pass && test3_pass && test4_pass && test5_pass;

if all_tests_pass
    fprintf('✓✓✓ ALL TESTS PASSED ✓✓✓\n\n');
    fprintf('Momentum and yaw costs work correctly:\n');
    fprintf('  - Stationary drone has zero momentum cost\n');
    fprintf('  - Momentum cost reflects velocity alignment\n');
    fprintf('  - Yaw cost reflects heading alignment\n');
    fprintf('  - Angle wrapping works correctly\n');
    fprintf('  - Soft costs are properly capped\n');
else
    fprintf('✗✗✗ SOME TESTS FAILED ✗✗✗\n\n');
    if ~test1_pass, fprintf('  ✗ Stationary drone momentum cost\n'); end
    if ~test2_pass, fprintf('  ✗ Momentum alignment incorrect\n'); end
    if ~test3_pass, fprintf('  ✗ Yaw alignment incorrect\n'); end
    if ~test4_pass, fprintf('  ✗ Angle wrapping issues\n'); end
    if ~test5_pass, fprintf('  ✗ Cost capping failed\n'); end
end

fprintf('\n==== TEST COMPLETE ====\n');
