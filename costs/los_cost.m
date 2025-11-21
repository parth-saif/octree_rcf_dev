function cost = los_cost(start_point, end_point, circular_zones, polygon_zones, max_cost)
% Compute Line of Sight (LoS) cost with hard constraints
%
% Returns max_cost if line from start to end intersects any RESTRICTED zone, 0 otherwise.
% Note: Geofence zones do NOT block LOS (they only require position containment)
%
% Circular zones are treated as CYLINDERS (not spheres):
%   - Circular cross-section in x-y plane
%   - Vertical extrusion between min_z and max_z
%
% Inputs:
%   start_point     - 3D point [x, y, z] (typically drone position)
%   end_point       - 3D point [x, y, z] (typically recovery point candidate)
%   circular_zones  - 16×7 array [cx, cy, cz, radius, min_z, max_z, type]
%                     type = 0 (Restricted), 1 (Geofence)
%   polygon_zones   - 16×36 array [v1x,v1y,...,v16x,v16y, min_z, max_z, type, num_verts]
%   max_cost        - Maximum cost assigned to inside geozone
%
% Output:
%   cost            - max_cost if LoS blocked, 0 if clear

    % Initialize output with same type as input for codegen compatibility
    cost = double(0);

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

        % Only check LOS for Restricted zones (type=0)
        % Geofence zones (type=1) do not block line of sight
        if zone_type == 0
            if line_intersects_circular_zone(start_point, end_point, center, radius, min_z, max_z)
                cost = max_cost;
                return;
            end
        end
    end

    % Check polygon zones
    for i = 1:size(polygon_zones, 1)
        % Skip NaN rows (unused slots)
        if isnan(polygon_zones(i, 33))  % Check min_z column
            continue;
        end

        % Extract metadata
        min_z = polygon_zones(i, 33);
        max_z = polygon_zones(i, 34);
        zone_type = polygon_zones(i, 35);
        num_verts = polygon_zones(i, 36);

        % Only check LOS for Restricted zones (type=0)
        if zone_type == 0
            % Extract vertices - fixed size for codegen
            vertices = zeros(16, 2);  % Fixed max size
            for v = 1:num_verts
                vertices(v, 1) = polygon_zones(i, (v-1)*2 + 1);  % x
                vertices(v, 2) = polygon_zones(i, (v-1)*2 + 2);  % y
            end

            if line_intersects_polygon_zone(start_point, end_point, vertices, num_verts, min_z, max_z)
                cost = max_cost;
                return;
            end
        end
    end
end
