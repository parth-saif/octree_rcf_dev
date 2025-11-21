function dist = distance_point_to_polygon_zone(point, vertices, num_verts, min_z, max_z)
% Signed distance from point to extruded polygon zone boundary
%
% The polygon is defined in 2D (x-y plane) and extruded vertically between
% min_z and max_z to form a 3D zone. -> ENU global frame
%
% Inputs:
%   point      - 3D point [x, y, z] in ENU
%   vertices   - 16x2 fixed-size array of polygon vertices [x, y] in EN
%   num_verts  - Number of actual vertices to use (1-16)
%   min_z      - Minimum z-coordinate of zone
%   max_z      - Maximum z-coordinate of zone
%
% Output:
%   dist     - Signed distance to zone boundary
%              > 0: outside zone
%              < 0: inside zone
%              = 0: on boundary

% unpack 3D point
    px = point(1);
    py = point(2);
    pz = point(3);

% Compute signed distance (perpendicular) to nearest 3D zone surface.
% -> need to do this in steps for signed distance as we are computing the
% distance between the closest point on nearest surface (aka face) and query point.
    % Check if point is within vertical range
    if pz < min_z || pz > max_z
        % Point is outside vertical range - compute 3D distance from
        % point to polygon zone
        z_dist = min(abs(pz - min_z), abs(pz - max_z));

        % Check 2D containment
        if point_in_polygon([px, py], vertices, num_verts)
            % Inside horizontally, outside vertically
            dist = z_dist;
        else
            % Outside both - compute 2D distance to polygon
            dist_2d = distance_point_to_polygon_2d([px, py], vertices, num_verts);
            dist = sqrt(dist_2d^2 + z_dist^2);
        end
    else
        % Point is inside vertical range - check 2D
        if point_in_polygon([px, py], vertices, num_verts) % if true
            % Inside zone - compute negative distance to boundary
            dist_2d = distance_point_to_polygon_2d([px, py], vertices, num_verts);
            dist = -dist_2d;  % Negative inside the zone
        else
            % Outside zone
            dist = distance_point_to_polygon_2d([px, py], vertices, num_verts);
        end
    end
end


function dist = distance_point_to_polygon_2d(point, vertices, num_verts)
% Compute minimum distance from 2D point to polygon edges
% Inputs:
%   point     - [px,py] 2D array of points
%   vertices  - 16x2 fixed-size array of polygon vertices
%   num_verts - Number of actual vertices to use (1-16)
% Output:
%   dist - Positive magnitude distance between point and polygon in 2D
    min_dist = inf; % intitialise distance

    for i = 1:num_verts % for each line segment
        % Edge from vertex i to vertex i+1 (wrap around)
        v1 = vertices(i, :);
        v2 = vertices(mod(i, num_verts) + 1, :); % modulo number of vertices

        % Distance to line segment
        d = distance_point_to_segment_2d(point, v1, v2);
        min_dist = min(min_dist, d); % update current minimum distance
    end

    dist = min_dist; % return minimum distance
end


function dist = distance_point_to_segment_2d(p, a, b)
% Compute distance from point p to a line segment ab in 2D
% p - point in 2D
% a - start point of line segment
% b - end point of line segment
    ab = b - a; % vector a->b
    ap = p - a; % vector a->p

    % Project point onto line (clamped to segment)
    t = dot(ap, ab) / dot(ab, ab); % dot product to project p onto ab vector -> point t
    t = max(0, min(1, t)); % clamp to fit t on the segment -> gets closest point on line segment

    % Closest point on segment
    closest = a + t * ab;
    
    % Distance
    dist = norm(p - closest);
end
