% Test Cost Components Breakdown
% Detailed table showing cost breakdown for specific test points
% Tests points at various distances and angles from zone

clear; clc;

addpath('geometry');
addpath('costs');

fprintf('==== COST COMPONENTS BREAKDOWN TEST ====\n\n');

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
fprintf('  buffer_ceil: %.1f\n\n', buffer_ceil);

circular_zones = nan(16, 7);
% Use type=0 (Restricted) - drone is placed to the side to avoid LOS blocking
circular_zones(1, :) = [zone_center, zone_radius, zone_min_z, zone_max_z, 0];
polygon_zones = nan(16, 36);

%% Test Cases
% Format: {[x, y, z], 'description', expected_behavior}
test_cases = {
    % Deep inside zone
    {[0, 15, 0], 'Center of zone', 'cost = max_cost'},
    {[0, 12, 0], 'Inside, 3m from center', 'cost = max_cost'},
    {[3, 15, 0], 'Inside, 3m from center', 'cost = max_cost'},

    % On boundary
    {[0, 20, 0], 'On boundary (y = center_y + radius)', 'cost ≈ buffer_ceil'},
    {[0, 10, 0], 'On boundary (y = center_y - radius)', 'cost ≈ buffer_ceil'},

    % Within safety buffer
    {[0, 20.5, 0], '0.5m outside boundary', 'buffer_ceil > cost > 0'},
    {[0, 21, 0], '1.0m outside boundary', 'buffer_ceil > cost > 0'},
    {[0, 22, 0], '2.0m outside boundary', 'buffer_ceil > cost > 0'},
    {[0, 22.4, 0], '2.4m outside (near buffer edge)', 'buffer_ceil > cost > 0'},

    % Outside safety buffer
    {[0, 22.6, 0], 'Just outside buffer', 'low cost'},
    {[0, 25, 0], 'Outside buffer, close to target', 'low cost'},
    {[0, 30, 0], 'At target', 'distance_cost = 0'},

    % Various angles (to test non-collinear cases)
    {[10, 15, 0], 'To the side, outside', 'moderate cost'},
    {[10, 25, 0], 'To the side, between zone and target', 'moderate cost'},
    {[-10, 30, 0], 'To the side, at target height', 'moderate cost'},

    % Different altitudes (testing z-weighting)
    {[0, 25, 5], '5m above, outside buffer', 'low cost'},
    {[0, 25, -5], '5m below, outside buffer', 'low cost'},
};

%% Compute costs for all test cases
fprintf('=== COST BREAKDOWN TABLE ===\n\n');
fprintf('%-35s | %8s | %10s | %10s | %10s | %10s | %s\n', ...
        'Point [x, y, z]', 'dist(m)', 'geo_cost', 'dist_cost', 'total', 'expected', 'Result');
fprintf('%s\n', repmat('-', 1, 135));

all_pass = true;

for i = 1:length(test_cases)
    point = test_cases{i}{1};
    description = test_cases{i}{2};
    expected_behavior = test_cases{i}{3};

    % Compute distance to zone
    dist_to_zone = distance_point_to_circular_zone(point, zone_center, zone_radius, zone_min_z, zone_max_z);

    % Compute geo cost
    geo_cost = geozone_cost(point, circular_zones, polygon_zones, safety_buffer, decay_length, max_cost, buffer_ceil);

    % Compute distance cost
    delta = point - target;
    weighted_sq_dist = (cost_weights(1) * delta(1)^2) + ...
                       (cost_weights(2) * delta(2)^2) + ...
                       (cost_weights(3) * delta(3)^2);
    distance_cost = sqrt(weighted_sq_dist);

    % Compute total cost
    total_cost = cost_function(point, target, drone_pos, velocity_enu, yaw, ...
                               circular_zones, polygon_zones, safety_buffer, ...
                               cost_weights, max_cost, max_dist);

    % Verify expected behavior
    pass = true;
    if contains(expected_behavior, 'max_cost')
        if abs(total_cost - max_cost) > 0.1
            pass = false;
        end
    elseif contains(expected_behavior, 'buffer_ceil')
        if abs(geo_cost - buffer_ceil) > 50 || total_cost > max_cost
            pass = false;
        end
    elseif contains(expected_behavior, 'low cost')
        if total_cost > 100
            pass = false;
        end
    elseif contains(expected_behavior, 'distance_cost = 0')
        if distance_cost > 0.1
            pass = false;
        end
    elseif contains(expected_behavior, 'moderate cost')
        if total_cost < 5 || total_cost > 200
            pass = false;
        end
    elseif contains(expected_behavior, 'buffer_ceil > cost > 0')
        if geo_cost <= 0 || geo_cost >= buffer_ceil || total_cost > max_cost
            pass = false;
        end
    end

    result_str = '✓ PASS';
    if ~pass
        result_str = '✗ FAIL';
        all_pass = false;
    end

    fprintf('[%5.1f,%5.1f,%5.1f] %-15s | %8.2f | %10.2f | %10.2f | %10.2f | %10s | %s\n', ...
            point(1), point(2), point(3), description, dist_to_zone, geo_cost, distance_cost, total_cost, ...
            expected_behavior, result_str);
end

fprintf('%s\n\n', repmat('-', 1, 135));

%% Additional Verification Tests
fprintf('=== ADDITIONAL VERIFICATION ===\n\n');

% Test 1: No cost should exceed max_cost
all_total_costs = zeros(length(test_cases), 1);
for i = 1:length(test_cases)
    point = test_cases{i}{1};
    all_total_costs(i) = cost_function(point, target, drone_pos, velocity_enu, yaw, ...
                                       circular_zones, polygon_zones, safety_buffer, ...
                                       cost_weights, max_cost, max_dist);
end

test1_pass = all(all_total_costs <= max_cost);
fprintf('Test 1 - No cost exceeds max_cost:\n');
fprintf('  Max cost observed: %.2f\n', max(all_total_costs));
fprintf('  max_cost: %.1f\n', max_cost);
if test1_pass
    fprintf('  ✓ PASS\n\n');
else
    fprintf('  ✗ FAIL\n');
    fprintf('  Costs exceeding max_cost:\n');
    for i = 1:length(test_cases)
        if all_total_costs(i) > max_cost
            fprintf('    Point %d: %.2f\n', i, all_total_costs(i));
        end
    end
    fprintf('\n');
end

% Test 2: Geo cost + distance cost should equal total (approximately)
test2_pass = true;
fprintf('Test 2 - Cost components sum correctly:\n');
max_error = 0;
for i = 1:length(test_cases)
    point = test_cases{i}{1};

    geo = geozone_cost(point, circular_zones, polygon_zones, safety_buffer, decay_length, max_cost, buffer_ceil);
    dist_to_zone = distance_point_to_circular_zone(point, zone_center, zone_radius, zone_min_z, zone_max_z);

    % Skip inside points (they return early with max_cost)
    if dist_to_zone < 0
        continue;
    end

    delta = point - target;
    weighted_sq_dist = (cost_weights(1) * delta(1)^2) + ...
                       (cost_weights(2) * delta(2)^2) + ...
                       (cost_weights(3) * delta(3)^2);
    dist_cost = sqrt(weighted_sq_dist);

    total = cost_function(point, target, drone_pos, velocity_enu, yaw, ...
                         circular_zones, polygon_zones, safety_buffer, ...
                         cost_weights, max_cost, max_dist);

    expected_total = geo + dist_cost;
    error = abs(total - expected_total);
    max_error = max(max_error, error);

    if error > 0.1
        fprintf('  Point %d: total=%.2f, geo+dist=%.2f, error=%.2f ✗\n', ...
                i, total, expected_total, error);
        test2_pass = false;
    end
end

if test2_pass
    fprintf('  Max error: %.6f\n', max_error);
    fprintf('  ✓ PASS\n\n');
else
    fprintf('  ✗ FAIL - Some costs don''t sum correctly\n\n');
end

%% Summary
fprintf('========================================\n');
fprintf('SUMMARY\n');
fprintf('========================================\n\n');

overall_pass = all_pass && test1_pass && test2_pass;

if overall_pass
    fprintf('✓✓✓ ALL TESTS PASSED ✓✓✓\n\n');
    fprintf('Cost components computed correctly:\n');
    fprintf('  - All test cases behave as expected\n');
    fprintf('  - No costs exceed max_cost\n');
    fprintf('  - Components sum correctly\n');
else
    fprintf('✗✗✗ SOME TESTS FAILED ✗✗✗\n\n');
    if ~all_pass
        fprintf('  ✗ Some test cases failed expectations\n');
    end
    if ~test1_pass
        fprintf('  ✗ Some costs exceed max_cost\n');
    end
    if ~test2_pass
        fprintf('  ✗ Cost components don''t sum correctly\n');
    end
end

fprintf('\n==== TEST COMPLETE ====\n');
