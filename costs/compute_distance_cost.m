function cost = compute_distance_cost(point, target, w_x, w_y, w_z)
% Compute weighted Euclidean distance cost
%
% Calculates distance from point to target with separate weights for
% X, Y, and Z components. This allows prioritizing different directions
% (e.g., lower weight for altitude changes).
%
% Inputs:
%   point   - 3D candidate point [x, y, z] (ENU)
%   target  - 3D target position [x, y, z] (ENU)
%   w_x     - Weight for X-axis (East) component
%   w_y     - Weight for Y-axis (North) component
%   w_z     - Weight for Z-axis (Up) component
%
% Output:
%   cost    - Weighted Euclidean distance in natural units (meters * weights)
%             Formula: sqrt(w_x*(dx)^2 + w_y*(dy)^2 + w_z*(dz)^2)

    % Compute delta vector
    delta = point - target;

    % Weighted squared distance
    weighted_sq_dist = (w_x * delta(1)^2) + ...
                       (w_y * delta(2)^2) + ...
                       (w_z * delta(3)^2);

    % Return weighted Euclidean distance
    cost = sqrt(weighted_sq_dist);
end
