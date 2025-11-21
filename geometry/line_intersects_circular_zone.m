function intersects = line_intersects_circular_zone(p1, p2, center, radius, min_z, max_z, safety_buffer)
% Check if line segment intersects a cylindrical zone
%
% Treats circular zone as a CYLINDER with circular cross-section in x-y plane
% and vertical extrusion between min_z and max_z.
%
% Inputs:
%   p1             - 3D start point [x, y, z] in ENU
%   p2             - 3D end point [x, y, z] in ENU
%   center         - 3D center of cylindrical zone [x, y, z] in ENU
%   radius         - Radius of cylinder in m
%   min_z          - Minimum altitude bound in ENU (m)
%   max_z          - Maximum altitude bound in ENU (m)
%   safety_buffer  - (Optional) Safety margin to add to radius (default: 0)
%
% Output:
%   intersects - Boolean: True if line segment intersects or passes through cylinder

    % Handle optional safety_buffer parameter
    if nargin < 7 || isempty(safety_buffer)
        safety_buffer = 0;
    end

    % Inflate radius by safety buffer for LoS check
    effective_radius = radius + safety_buffer;

    % Also extend altitude bounds by safety buffer
    effective_min_z = min_z - safety_buffer;
    effective_max_z = max_z + safety_buffer;

    % Extract 2D projections for horizontal circle intersection
    p1_xy = p1(1:2);
    p2_xy = p2(1:2);
    center_xy = center(1:2);

    % Vector from p1 to p2 (2D in x-y plane)
    d_xy = p2_xy - p1_xy;

    % Vector from p1 to center of circle (2D)
    f_xy = p1_xy - center_xy;

    % Solve for intersection with infinite cylinder in x-y plane
    % Line: p1_xy + t * d_xy
    % Circle: |point - center_xy|^2 = effective_radius^2
    % Expand to quadratic: a*t^2 + b*t + c = 0
    a = dot(d_xy, d_xy);
    b = 2 * dot(f_xy, d_xy);
    c = dot(f_xy, f_xy) - effective_radius^2;

    discriminant = b^2 - 4*a*c;

    % No horizontal intersection if discriminant is negative
    if discriminant < 0
        intersects = false;
        return;
    end

    % Compute intersection parameters for the 2D circle
    discriminant = sqrt(discriminant);
    t1 = (-b - discriminant) / (2*a);
    t2 = (-b + discriminant) / (2*a);

    % Check if either intersection point is within the line segment [0, 1]
    % and within altitude bounds
    for t = [t1, t2]
        if t >= 0 && t <= 1
            % Compute 3D point at parameter t
            point_3d = p1 + t * (p2 - p1);
            z = point_3d(3);

            % Check if z-coordinate is within effective altitude bounds
            if z >= effective_min_z && z <= effective_max_z
                intersects = true;
                return;
            end
        end
    end

    % Check if entire segment is inside the cylinder (horizontally and vertically)
    if t1 < 0 && t2 > 1
        % Line segment is entirely inside the circle in x-y plane
        % Check if any part of the segment is within effective altitude bounds
        z1 = p1(3);
        z2 = p2(3);

        % Segment overlaps with altitude bounds if:
        % (z1 or z2 is within bounds) OR (segment spans across bounds)
        if (z1 >= effective_min_z && z1 <= effective_max_z) || ...
           (z2 >= effective_min_z && z2 <= effective_max_z) || ...
           (z1 < effective_min_z && z2 > effective_max_z) || ...
           (z2 < effective_min_z && z1 > effective_max_z)
            intersects = true;
            return;
        end
    end

    intersects = false;
end
