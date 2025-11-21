function dist = distance_point_to_circular_zone(point, center, radius, min_z, max_z)
% Signed distance from point to cylindrical zone
%
% Treats circular zone as a CYLINDER with circular cross-section in x-y plane
% and vertical extrusion between min_z and max_z.
%
% Inputs:
%   point   - 3D point [x, y, z] in ENU
%   center  - 3D center of cylindrical zone [x, y, z] in ENU
%   radius  - Radius of cylinder in m
%   min_z   - Minimum altitude bound in ENU (m)
%   max_z   - Maximum altitude bound in ENU (m)
%
% Output:
%   dist    - Signed distance to zone boundary
%             > 0: outside zone (distance to surface)
%             < 0: inside zone (negative penetration depth)
%             = 0: on boundary

    px = point(1);
    py = point(2);
    pz = point(3);

    cx = center(1);
    cy = center(2);

    % Horizontal distance from point to cylinder axis (in x-y plane)
    horizontal_dist = sqrt((px - cx)^2 + (py - cy)^2);

    % Horizontal distance to cylinder surface (positive = outside, negative = inside)
    radial_dist = horizontal_dist - radius;

    % Vertical distance to altitude bounds
    if pz < min_z
        vertical_dist = min_z - pz;  % Below cylinder
    elseif pz > max_z
        vertical_dist = pz - max_z;  % Above cylinder
    else
        vertical_dist = 0;  % Within altitude bounds
    end

    % Compute signed distance based on position relative to cylinder
    if vertical_dist == 0
        % Point is within altitude bounds - distance is radial
        dist = radial_dist;
    elseif radial_dist <= 0
        % Point is horizontally inside cylinder but outside altitude bounds
        dist = vertical_dist;
    else
        % Point is outside both radially and vertically
        % Distance is Euclidean to nearest corner
        dist = sqrt(radial_dist^2 + vertical_dist^2);
    end
end
