function intersects = line_intersects_polygon_zone(p1, p2, vertices, num_verts, min_z, max_z)
% Check if line segment intersects extruded polygon zone
%
% The polygon is defined in 2D (x-y plane) and extruded vertically between
% min_z and max_z to form a 3D zone.
%
% Inputs:
%   p1        - 3D start point [x, y, z] in ENU
%   p2        - 3D end point [x, y, z] in ENU
%   vertices  - 16x2 fixed-size array of polygon vertices [x, y] in EN
%   num_verts - Number of actual vertices to use (1-16)
%   min_z     - Minimum z-coordinate of zone
%   max_z     - Maximum z-coordinate of zone
%
% Output:
%   intersects - True if line segment intersects zone

    % Strategy: Sample points along the line segment and check if any are inside
    % This is simple and robust for the LoS check use case
    % For more accuracy, increase num_samples

    num_samples = 20;  % Adjust based on accuracy vs speed

    for i = 0:num_samples % loop between samples
        t = i / num_samples; % parameter for point on line
        point = p1 + t * (p2 - p1); % find point on line

        % Check if point is in zone
        px = point(1);
        py = point(2);
        pz = point(3);

        % Check vertical bounds
        if pz >= min_z && pz <= max_z
            % Check horizontal containment
            if point_in_polygon([px, py], vertices, num_verts)
                intersects = true;
                return;
            end
        end
    end

    intersects = false;
end
