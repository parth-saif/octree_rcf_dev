function inside = point_in_polygon(point, vertices, num_verts)
% Check if 2D point is inside polygon using ray casting method
%
% Uses the ray casting algorithm: cast a ray from point to infinity and
% count edge crossings. Odd count = inside, even count = outside.
%
% Inputs:
%   point     - 2D point [x, y] in EN
%   vertices  - 16x2 fixed-size array of polygon vertices [x, y] in EN
%   num_verts - Number of actual vertices to use (1-16)
%
% Output:
%   inside   - Boolean: True if point is inside polygon

% intialise variables
    px = point(1);
    py = point(2);

    inside = false;

    % Ray casting: count intersections with horizontal ray to the right
    % horizontal half-line in right direction is convention
    for i = 1:num_verts
        % Construct edge from vertex i to vertex i+1 (wrap around with
        % modulo)
        x1 = vertices(i, 1);
        y1 = vertices(i, 2);
        x2 = vertices(mod(i, num_verts) + 1, 1);
        y2 = vertices(mod(i, num_verts) + 1, 2);

        % if one y is above p and the other below p, then that edge must
        % span across the horizontal ray -> parallel edges
        % and line segments that are not able to interset = false
        if ((y1 > py) ~= (y2 > py)) % xor so only one vertex can be above
            % Find the x coord of intersection using linear interpolation
            x_intersect = (x2 - x1) * (py - y1) / (y2 - y1) + x1;

            % Check if intersection is to the right of point, then the
            % horizontal ray intersects that edge
            if px < x_intersect
                inside = ~inside;  % Toggle to count the number of intersections
            end
        end
    end
end
