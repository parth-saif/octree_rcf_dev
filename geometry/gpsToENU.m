function [east, north, up] = gpsToENU(lat, lon, alt, lat_ref, lon_ref, alt_ref)
% Convert GPS coordinates to local ENU (East-North-Up) frame
%
% Vectorised version for array inputs. 
% Uses a local tangent plane approximation (valid for small regions).
%
% Inputs:
%   lat, lon, alt  - GPS coordinates (scalars or vectors)
%   lat_ref, lon_ref, alt_ref - reference GPS position (scalars)
% 
% Outputs:
%   east, north, up - ENU coordinates (same size as inputs)

    % WGS84 mean Earth radius
    R_earth = 6378137.0;

    % Convert degrees to radians
    lat_rad = deg2rad(lat);
    lon_rad = deg2rad(lon);
    lat_ref_rad = deg2rad(lat_ref);
    lon_ref_rad = deg2rad(lon_ref);

    % Compute differences
    dlat = lat_rad - lat_ref_rad;
    dlon = lon_rad - lon_ref_rad;

    % Convert to meters (element-wise)
    north = dlat .* R_earth;
    east  = dlon .* R_earth .* cos(lat_ref_rad);
    up    = alt - alt_ref;
end
