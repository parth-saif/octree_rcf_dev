function [lat, lon, alt] = enuToGPS(east, north, up, lat_ref, lon_ref, alt_ref)
% Convert local ENU coordinates (relative to reference) to GPS coordinates
%
% Inputs:
%   east, north, up - ENU coordinates in metres (can be vectors)
%   lat_ref, lon_ref, alt_ref - reference GPS position (scalars)
%
% Outputs:
%   lat, lon, alt - GPS coordinates (same size as east/north/up)

    % WGS84 mean Earth radius
    R_earth = 6378137.0;

    % Convert reference to radians
    lat_ref_rad = deg2rad(lat_ref);
    lon_ref_rad = deg2rad(lon_ref);

    % Convert ENU displacements to radians
    dlat = north ./ R_earth;
    dlon = east  ./ (R_earth * cos(lat_ref_rad));

    % Add to reference position
    lat_rad = lat_ref_rad + dlat;
    lon_rad = lon_ref_rad + dlon;

    % Convert back to degrees
    lat = rad2deg(lat_rad);
    lon = rad2deg(lon_rad);

    % Altitude offset
    alt = alt_ref + up;
end
