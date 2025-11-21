function cost = geozone_cost(point, circular_zones, polygon_zones, safety_buffer, decay_length, max_cost)
% Compute geozone cost with Restricted and Geofence support
%
% Logic:
%   - Inside Restricted zone (type=0) → max_cost (violation)
%   - Within safety_buffer of zone → exponential decay from 1.0 to 0 (normalized)
%   - Outside ALL Geofences (type=1, if any exist) → max_cost (violation)
%   - Otherwise → 0 (safe)
%
% Circular zones are treated as CYLINDERS:
%   - Circular cross-section in x-y plane
%   - Vertical extrusion between min_z and max_z
%
% Inputs:
%   point           - 3D point [x, y, z] in ENU to evaluate
%   circular_zones  - 16×7 array [cx, cy, cz, radius, min_z, max_z, type]
%                     type = 0 (Restricted), 1 (Geofence)
%   polygon_zones   - 16×36 array [v1x,v1y,...,v16x,v16y, min_z, max_z, type, num_verts]
%   safety_buffer   - Distance from zone boundary where cost becomes ~0 (meters)
%   decay_length    - Exponential decay rate (smaller = steeper gradient)
%   max_cost        - Maximum cost at zone boundary
%
% Output:
%   cost            - Soft cost value (0 to max_cost)

    % Initialize output with same type as input for codegen compatibility
    cost = double(0);

    hasGeofence = false;
    isInAnyGeofence = false;

    % Check circular zones (cylinders)
    for i = 1:size(circular_zones, 1)
        % Skip NaN rows (unused slots)
        if isnan(circular_zones(i, 1))
            continue;
        end

        center = circular_zones(i, 1:3);
        radius = circular_zones(i, 4);
        min_z = circular_zones(i, 5);
        max_z = circular_zones(i, 6);
        zone_type = circular_zones(i, 7);

        dist = distance_point_to_circular_zone(point, center, radius, min_z, max_z);

        if zone_type == 0  % Restricted zone - avoid
            if dist < 0
                % Inside restricted zone - maximum cost
                cost = max_cost;
                return;
            elseif dist < safety_buffer
                % Within safety buffer - exponential decay scaled to [0, max_cost)
                % At dist=0 (on boundary): cost = max_cost * 1.0 = max_cost
                % At dist=safety_buffer: cost = max_cost * exp(-safety_buffer/decay_length) ≈ 0
                % Returns scaled exponential decay
                cost = max_cost * exp(-dist / decay_length);
            end
            % Beyond safety_buffer: no additional cost
        else  % zone_type == 1 - Geofence - must stay inside
            hasGeofence = true;
            if dist < 0  % Negative distance means inside
                isInAnyGeofence = true;
            end
        end
    end

    % Check polygon zones
    for i = 1:size(polygon_zones, 1)
        % Skip NaN rows (unused slots)
        if isnan(polygon_zones(i, 33))  % Check min_z column
            continue;
        end

        % Extract metadata from last 4 columns
        min_z = polygon_zones(i, 33);
        max_z = polygon_zones(i, 34);
        zone_type = polygon_zones(i, 35);
        num_verts = polygon_zones(i, 36);

        % Extract vertices (first 32 columns) - fixed size for codegen
        vertices = zeros(16, 2);  % Fixed max size
        for v = 1:num_verts
            vertices(v, 1) = polygon_zones(i, (v-1)*2 + 1);  % x
            vertices(v, 2) = polygon_zones(i, (v-1)*2 + 2);  % y
        end

        dist = distance_point_to_polygon_zone(point, vertices, num_verts, min_z, max_z);

        if zone_type == 0  % Restricted zone - avoid
            if dist < 0
                % Inside restricted zone - maximum cost
                cost = max_cost;
                return;
            elseif dist < safety_buffer
                % Within safety buffer - exponential decay scaled to [0, max_cost)
                % At dist=0 (on boundary): cost = max_cost * 1.0 = max_cost
                % At dist=safety_buffer: cost = max_cost * exp(-safety_buffer/decay_length) ≈ 0
                % Returns scaled exponential decay
                cost = max_cost * exp(-dist / decay_length);
            end
            % Beyond safety_buffer: no additional cost
        else  % zone_type == 1 - Geofence - must stay inside
            hasGeofence = true;
            if dist < 0  % Inside
                isInAnyGeofence = true;
            end
        end
    end

    % Final check: if geofences exist but point is outside all of them
    if hasGeofence && ~isInAnyGeofence
        cost = max_cost;
    end
end
