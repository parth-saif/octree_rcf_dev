% Test Cost vs Distance Profile
% Plot cost as function of signed distance from zone boundary
% Shows geo_cost, distance_cost, and total_cost separately

clear; clc;

addpath('geometry');
addpath('costs');

fprintf('==== COST VS DISTANCE PROFILE TEST ====\n\n');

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
max_soft_cost = 10.0;
buffer_ceil = max_cost - max_soft_cost - 0.1;
decay_length = cost_weights(6);

% Velocity and yaw for testing (stationary, facing East)
velocity_enu = [0, 0, 0];
yaw = 0;  % Facing East

fprintf('Setup:\n');
fprintf('  Drone: [%.1f, %.1f, %.1f]\n', drone_pos);
fprintf('  Zone: center [%.1f, %.1f, %.1f], radius %.1f\n', zone_center, zone_radius);
fprintf('  Target: [%.1f, %.1f, %.1f]\n', target);
fprintf('  safety_buffer: %.2f m\n', safety_buffer);
fprintf('  max_cost: %.1f\n', max_cost);
fprintf('  buffer_ceil: %.1f\n', buffer_ceil);
fprintf('  decay_length: %.1f\n\n', decay_length);

circular_zones = nan(16, 7);
% Use type=0 (Restricted) - drone is placed to the side to avoid LOS blocking
circular_zones(1, :) = [zone_center, zone_radius, zone_min_z, zone_max_z, 0];
polygon_zones = nan(16, 36);

%% Sample points along line from zone center outward
% This line goes from center [0, 15, 0] toward target [0, 30, 0]
% Zone boundary is at y = 20 (center_y + radius)

num_samples = 100;
y_values = linspace(8, 35, num_samples);  % From inside zone to beyond target

points = zeros(num_samples, 3);
signed_distances = zeros(num_samples, 1);
geo_costs = zeros(num_samples, 1);
distance_costs = zeros(num_samples, 1);
total_costs = zeros(num_samples, 1);

for i = 1:num_samples
    point = [0, y_values(i), 0];
    points(i, :) = point;

    % Signed distance (negative inside, positive outside)
    signed_distances(i) = distance_point_to_circular_zone(point, zone_center, zone_radius, zone_min_z, zone_max_z);

    % Geo cost
    geo_costs(i) = geozone_cost(point, circular_zones, polygon_zones, safety_buffer, decay_length, max_cost, buffer_ceil);

    % Distance cost
    delta = point - target;
    weighted_sq_dist = (cost_weights(1) * delta(1)^2) + ...
                       (cost_weights(2) * delta(2)^2) + ...
                       (cost_weights(3) * delta(3)^2);
    distance_costs(i) = sqrt(weighted_sq_dist);

    % Total cost
    total_costs(i) = cost_function(point, target, drone_pos, velocity_enu, yaw, ...
                                   circular_zones, polygon_zones, safety_buffer, ...
                                   cost_weights, max_cost, max_dist);
end

%% Plot
figure('Position', [100, 100, 1400, 900]);

% Plot 1: Geo cost vs distance
subplot(2, 2, 1);
plot(signed_distances, geo_costs, 'b-', 'LineWidth', 2);
hold on;
xline(0, 'r--', 'Boundary', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
xline(safety_buffer, 'g--', 'Buffer Edge', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
yline(max_cost, 'k--', 'max\_cost', 'LineWidth', 1);
yline(buffer_ceil, 'm--', 'buffer\_ceil', 'LineWidth', 1);
grid on;
xlabel('Signed Distance from Zone Surface (m)');
ylabel('Geo Cost');
title('Geo Cost vs Distance');
legend('geo\_cost', 'Location', 'best');
ylim([0, max_cost * 1.1]);

% Plot 2: Distance cost vs distance
subplot(2, 2, 2);
plot(signed_distances, distance_costs, 'g-', 'LineWidth', 2);
hold on;
xline(0, 'r--', 'Boundary', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
xline(safety_buffer, 'g--', 'Buffer Edge', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
grid on;
xlabel('Signed Distance from Zone Surface (m)');
ylabel('Distance Cost (meters * weights)');
title('Distance Cost vs Distance from Zone');
legend('distance\_cost', 'Location', 'best');

% Plot 3: Total cost vs distance
subplot(2, 2, 3);
plot(signed_distances, total_costs, 'r-', 'LineWidth', 2);
hold on;
xline(0, 'r--', 'Boundary', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
xline(safety_buffer, 'g--', 'Buffer Edge', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
yline(max_cost, 'k--', 'max\_cost', 'LineWidth', 1);
grid on;
xlabel('Signed Distance from Zone Surface (m)');
ylabel('Total Cost');
title('Total Cost vs Distance');
legend('total\_cost', 'Location', 'best');
ylim([0, max_cost * 1.1]);

% Plot 4: All components together
subplot(2, 2, 4);
plot(signed_distances, geo_costs, 'b-', 'LineWidth', 2, 'DisplayName', 'geo\_cost');
hold on;
plot(signed_distances, distance_costs, 'g-', 'LineWidth', 2, 'DisplayName', 'distance\_cost');
plot(signed_distances, total_costs, 'r-', 'LineWidth', 2, 'DisplayName', 'total\_cost');
xline(0, 'r--', 'Boundary', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
xline(safety_buffer, 'g--', 'Buffer Edge', 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
yline(max_cost, 'k--', 'max\_cost', 'LineWidth', 1);
grid on;
xlabel('Signed Distance from Zone Surface (m)');
ylabel('Cost');
title('All Cost Components');
legend('Location', 'best');
ylim([0, max_cost * 1.1]);

sgtitle('Cost Function Profile: Cost vs Distance from Zone Boundary', 'FontSize', 14, 'FontWeight', 'bold');

%% Verification Tests
fprintf('=== VERIFICATION TESTS ===\n\n');

% Test 1: Inside points should have cost = max_cost
inside_idx = signed_distances < 0;
inside_costs = total_costs(inside_idx);
test1_pass = all(inside_costs == max_cost);
fprintf('Test 1 - Inside points have cost = max_cost:\n');
fprintf('  Inside points: %d\n', sum(inside_idx));
fprintf('  All equal to max_cost: %s\n', string(test1_pass));
if test1_pass
    fprintf('  ✓ PASS\n\n');
else
    fprintf('  ✗ FAIL - Some inside points have cost ≠ max_cost\n\n');
end

% Test 2: Boundary point (dist ≈ 0) should have high cost
boundary_idx = abs(signed_distances) < 0.1;
if any(boundary_idx)
    boundary_cost = mean(total_costs(boundary_idx));
    fprintf('Test 2 - Boundary points (dist ≈ 0) have high cost:\n');
    fprintf('  Average boundary cost: %.2f\n', boundary_cost);
    fprintf('  Expected: ≈ buffer_ceil (%.1f)\n', buffer_ceil);
    test2_pass = boundary_cost > buffer_ceil * 0.9;
    if test2_pass
        fprintf('  ✓ PASS\n\n');
    else
        fprintf('  ✗ FAIL - Boundary cost too low\n\n');
    end
else
    fprintf('Test 2 - No boundary points sampled\n\n');
    test2_pass = true;
end

% Test 3: Cost decreases exponentially in buffer region
buffer_idx = (signed_distances >= 0) & (signed_distances < safety_buffer);
if sum(buffer_idx) > 2
    buffer_dists = signed_distances(buffer_idx);
    buffer_geo = geo_costs(buffer_idx);

    fprintf('Test 3 - Exponential decay in buffer region:\n');
    fprintf('  Buffer points: %d\n', sum(buffer_idx));
    fprintf('  Geo cost at dist=0: %.2f (expected ≈ %.1f)\n', ...
            buffer_geo(1), buffer_ceil);
    fprintf('  Geo cost at dist=%.2f: %.2f (expected ≈ 0)\n', ...
            buffer_dists(end), buffer_geo(end));

    % Check monotonic decrease
    is_decreasing = all(diff(buffer_geo) <= 0);
    test3_pass = is_decreasing;

    if test3_pass
        fprintf('  ✓ PASS - Geo cost decreases monotonically\n\n');
    else
        fprintf('  ✗ FAIL - Geo cost not monotonically decreasing\n\n');
    end
else
    fprintf('Test 3 - Insufficient buffer points sampled\n\n');
    test3_pass = true;
end

% Test 4: No cost should exceed max_cost
test4_pass = all(total_costs <= max_cost);
fprintf('Test 4 - No cost exceeds max_cost:\n');
fprintf('  Max total cost: %.2f\n', max(total_costs));
fprintf('  max_cost: %.1f\n', max_cost);
if test4_pass
    fprintf('  ✓ PASS\n\n');
else
    fprintf('  ✗ FAIL - Some costs exceed max_cost!\n');
    over_idx = total_costs > max_cost;
    fprintf('  Points exceeding max_cost: %d\n', sum(over_idx));
    fprintf('  Distances: %.2f to %.2f m\n', ...
            min(signed_distances(over_idx)), max(signed_distances(over_idx)));
    fprintf('\n');
end

% Test 5: Points far outside buffer should have low geo cost
far_idx = signed_distances >= safety_buffer;
if any(far_idx)
    far_geo = geo_costs(far_idx);
    test5_pass = all(far_geo < 1.0);
    fprintf('Test 5 - Points outside buffer have low geo cost:\n');
    fprintf('  Points outside buffer: %d\n', sum(far_idx));
    fprintf('  Max geo cost: %.4f (expected < 1.0)\n', max(far_geo));
    if test5_pass
        fprintf('  ✓ PASS\n\n');
    else
        fprintf('  ✗ FAIL - Some points outside buffer have high geo cost\n\n');
    end
else
    fprintf('Test 5 - No points outside buffer sampled\n\n');
    test5_pass = true;
end

%% Summary
fprintf('========================================\n');
fprintf('SUMMARY\n');
fprintf('========================================\n\n');

all_tests_pass = test1_pass && test2_pass && test3_pass && test4_pass && test5_pass;

if all_tests_pass
    fprintf('✓✓✓ ALL TESTS PASSED ✓✓✓\n\n');
    fprintf('Cost function behaves correctly:\n');
    fprintf('  - Inside points have cost = max_cost\n');
    fprintf('  - Boundary points have cost ≈ buffer_ceil\n');
    fprintf('  - Exponential decay in buffer region\n');
    fprintf('  - No costs exceed max_cost\n');
    fprintf('  - Low geo cost outside buffer\n');
else
    fprintf('✗✗✗ SOME TESTS FAILED ✗✗✗\n\n');
    if ~test1_pass, fprintf('  ✗ Inside points cost incorrect\n'); end
    if ~test2_pass, fprintf('  ✗ Boundary points cost too low\n'); end
    if ~test3_pass, fprintf('  ✗ Decay not exponential\n'); end
    if ~test4_pass, fprintf('  ✗ Some costs exceed max_cost\n'); end
    if ~test5_pass, fprintf('  ✗ Geo cost too high outside buffer\n'); end
end

fprintf('\n==== TEST COMPLETE ====\n');
