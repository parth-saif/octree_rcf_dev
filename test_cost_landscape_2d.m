% Test Cost Landscape 2D
% Visualize cost function as 2D heatmap across XY plane
% High-resolution visualization of cost landscape

clear; clc;

addpath('geometry');
addpath('costs');

fprintf('==== COST LANDSCAPE 2D VISUALIZATION ====\n\n');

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

%% Generate cost landscape
fprintf('Generating cost landscape...\n');

% High-resolution grid
grid_size = 200;
x_range = [-10, 20];
y_range = [0, 40];

[X, Y] = meshgrid(linspace(x_range(1), x_range(2), grid_size), ...
                  linspace(y_range(1), y_range(2), grid_size));

Cost = zeros(size(X));

% Compute cost for each grid point
total_points = numel(X);
update_interval = floor(total_points / 20);  % Update every 5%

for i = 1:numel(X)
    point = [X(i), Y(i), 0];
    Cost(i) = cost_function(point, target, drone_pos, velocity_enu, yaw, ...
                           circular_zones, polygon_zones, safety_buffer, ...
                           cost_weights, max_cost, max_dist);

    if mod(i, update_interval) == 0
        fprintf('  Progress: %d%%\n', round(100 * i / total_points));
    end
end

fprintf('  Complete!\n\n');

%% Find best point using SPOT (for comparison)
fprintf('Running SPOT to find best point...\n');
center = drone_pos;
spatial_bounds = 20;
max_depth = 5;
rotation_matrix = eye(3);

[best_point, best_cost] = SPOT(center, spatial_bounds, max_depth, target, drone_pos, velocity_enu, yaw, ...
                                circular_zones, polygon_zones, safety_buffer, ...
                                rotation_matrix, cost_weights, max_cost, max_dist);

fprintf('  Best point: [%.2f, %.2f, %.2f]\n', best_point);
fprintf('  Best cost: %.2f\n\n', best_cost);

%% Plot cost landscape
figure('Position', [50, 50, 1600, 800]);

% Plot 1: Full cost landscape
subplot(1, 2, 1);
imagesc(x_range, y_range, Cost);
set(gca, 'YDir', 'normal');
colorbar;
colormap(jet);
caxis([0, max_cost]);
hold on;

% Draw zone boundary (circle)
theta = linspace(0, 2*pi, 100);
zone_x = zone_center(1) + zone_radius * cos(theta);
zone_y = zone_center(2) + zone_radius * sin(theta);
plot(zone_x, zone_y, 'b-', 'LineWidth', 2, 'DisplayName', 'Zone Boundary');

% Draw safety buffer (circle)
buffer_x = zone_center(1) + (zone_radius + safety_buffer) * cos(theta);
buffer_y = zone_center(2) + (zone_radius + safety_buffer) * sin(theta);
plot(buffer_x, buffer_y, 'g--', 'LineWidth', 2, 'DisplayName', 'Safety Buffer');

% Mark key points
plot(drone_pos(1), drone_pos(2), 'ko', 'MarkerSize', 12, 'MarkerFaceColor', 'k', ...
     'DisplayName', 'Drone');
plot(target(1), target(2), 'r*', 'MarkerSize', 15, 'LineWidth', 2, ...
     'DisplayName', 'Target');
plot(best_point(1), best_point(2), 'ms', 'MarkerSize', 12, 'MarkerFaceColor', 'm', ...
     'DisplayName', sprintf('SPOT Best (cost=%.1f)', best_cost));

% Add contour lines
contour(X, Y, Cost, [1, 10, 50, 100, 200, 400, max_cost], 'k-', 'LineWidth', 0.5);

xlabel('X (East) [m]');
ylabel('Y (North) [m]');
title('Cost Landscape - Full Range');
legend('Location', 'best');
grid on;
axis equal;
xlim(x_range);
ylim(y_range);

% Plot 2: Zoomed cost landscape with log scale for better visualization
subplot(1, 2, 2);

% Cap costs at max_cost and use log scale for visualization
Cost_capped = min(Cost, max_cost);
Cost_log = log10(Cost_capped + 1);  % +1 to handle zero costs

imagesc(x_range, y_range, Cost_log);
set(gca, 'YDir', 'normal');
cb = colorbar;
ylabel(cb, 'log10(cost + 1)');
colormap(jet);
hold on;

% Draw zone boundary (circle)
plot(zone_x, zone_y, 'b-', 'LineWidth', 2, 'DisplayName', 'Zone Boundary');

% Draw safety buffer (circle)
plot(buffer_x, buffer_y, 'g--', 'LineWidth', 2, 'DisplayName', 'Safety Buffer');

% Mark key points
plot(drone_pos(1), drone_pos(2), 'ko', 'MarkerSize', 12, 'MarkerFaceColor', 'k', ...
     'DisplayName', 'Drone');
plot(target(1), target(2), 'r*', 'MarkerSize', 15, 'LineWidth', 2, ...
     'DisplayName', 'Target');
plot(best_point(1), best_point(2), 'ms', 'MarkerSize', 12, 'MarkerFaceColor', 'm', ...
     'DisplayName', sprintf('SPOT Best (cost=%.1f)', best_cost));

xlabel('X (East) [m]');
ylabel('Y (North) [m]');
title('Cost Landscape - Log Scale (Better Contrast)');
legend('Location', 'best');
grid on;
axis equal;
xlim(x_range);
ylim(y_range);

sgtitle('Cost Function Landscape Visualization', 'FontSize', 14, 'FontWeight', 'bold');

%% Additional analysis plot
figure('Position', [100, 100, 1400, 500]);

% Plot 1: Cost distribution histogram
subplot(1, 3, 1);
histogram(Cost(Cost < max_cost), 50, 'Normalization', 'probability');
hold on;
xline(best_cost, 'r--', 'LineWidth', 2, 'Label', sprintf('SPOT Best: %.1f', best_cost));
xlabel('Cost');
ylabel('Probability');
title('Cost Distribution (excluding max\_cost points)');
grid on;

% Plot 2: Cross-section through zone center (Y-axis)
subplot(1, 3, 2);
x_center_idx = find(abs(X(1,:) - 0) < 0.5, 1);
if ~isempty(x_center_idx)
    y_slice = Y(:, x_center_idx);
    cost_slice = Cost(:, x_center_idx);

    plot(y_slice, cost_slice, 'b-', 'LineWidth', 2);
    hold on;
    yline(max_cost, 'k--', 'max\_cost');
    yline(buffer_ceil, 'm--', 'buffer\_ceil');
    xline(zone_center(2) - zone_radius, 'r--', 'Zone Start');
    xline(zone_center(2) + zone_radius, 'r--', 'Zone End');
    xline(zone_center(2) + zone_radius + safety_buffer, 'g--', 'Buffer End');
    xline(target(2), 'r*', 'Target');

    xlabel('Y Position (North) [m]');
    ylabel('Cost');
    title('Cost Cross-Section (X=0, through zone center)');
    grid on;
    ylim([0, max_cost * 1.1]);
end

% Plot 3: Find lowest cost region
subplot(1, 3, 3);
valid_costs = Cost(Cost < max_cost * 0.9);  % Exclude points near/inside zone
if ~isempty(valid_costs)
    min_cost = min(valid_costs);
    max_valid_cost = max(valid_costs);
    mean_cost = mean(valid_costs);

    bar([min_cost, mean_cost, best_cost, max_valid_cost]);
    set(gca, 'XTickLabel', {'Min Valid', 'Mean Valid', 'SPOT Best', 'Max Valid'});
    ylabel('Cost');
    title('Cost Statistics (Valid Points Only)');
    grid on;

    fprintf('=== COST STATISTICS ===\n');
    fprintf('  Minimum valid cost: %.2f\n', min_cost);
    fprintf('  Mean valid cost: %.2f\n', mean_cost);
    fprintf('  SPOT best cost: %.2f\n', best_cost);
    fprintf('  Maximum valid cost: %.2f\n', max_valid_cost);
    fprintf('  Points with cost = max_cost: %d (%.1f%%)\n', ...
            sum(Cost(:) >= max_cost), 100 * sum(Cost(:) >= max_cost) / numel(Cost));
    fprintf('\n');
end

%% Verification
fprintf('=== VERIFICATION ===\n\n');

% Check if SPOT best is inside zone
dist_best_to_zone = distance_point_to_circular_zone(best_point, zone_center, zone_radius, zone_min_z, zone_max_z);
fprintf('SPOT Best Point Analysis:\n');
fprintf('  Distance to zone: %.2f m\n', dist_best_to_zone);
if dist_best_to_zone < 0
    fprintf('  ✗✗✗ CRITICAL: SPOT picked point INSIDE zone!\n');
elseif dist_best_to_zone < safety_buffer
    fprintf('  ⚠ Warning: SPOT picked point within safety buffer\n');
else
    fprintf('  ✓ SPOT picked point outside buffer (safe)\n');
end

% Find global minimum in grid
[min_grid_cost, min_idx] = min(Cost(:));
[min_i, min_j] = ind2sub(size(Cost), min_idx);
min_grid_point = [X(min_i, min_j), Y(min_i, min_j), 0];

fprintf('\nGrid Search Global Minimum:\n');
fprintf('  Point: [%.2f, %.2f, %.2f]\n', min_grid_point);
fprintf('  Cost: %.2f\n', min_grid_cost);

dist_min_to_zone = distance_point_to_circular_zone(min_grid_point, zone_center, zone_radius, zone_min_z, zone_max_z);
fprintf('  Distance to zone: %.2f m\n', dist_min_to_zone);

fprintf('\nComparison:\n');
fprintf('  SPOT cost: %.2f\n', best_cost);
fprintf('  Grid minimum cost: %.2f\n', min_grid_cost);
fprintf('  Difference: %.2f\n', abs(best_cost - min_grid_cost));

if abs(best_cost - min_grid_cost) < 1.0
    fprintf('  ✓ SPOT found near-optimal solution\n');
elseif best_cost < min_grid_cost + 1.0
    fprintf('  ✓ SPOT found better solution than grid (expected due to higher resolution)\n');
else
    fprintf('  ⚠ Warning: SPOT cost is %.2f higher than grid minimum\n', best_cost - min_grid_cost);
end

fprintf('\n==== TEST COMPLETE ====\n');
