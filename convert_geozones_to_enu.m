function [circular_zones, polygon_zones] = convert_geozones_to_enu(geoData, currentTime, ref_lat, ref_lon, ref_alt)
% Convert geographical zone data from GPS to ENU format
% Includes both Restricted (ROZ) and Geofence zones with type flag
%
% FIXED SIZES FOR CODEGEN:
%   - Maximum 16 zones total (circular + polygon)
%   - Maximum 16 vertices per polygon
%
% Filters zones by:
%   - Active status (zone.status == 1)
%   - Active time window (currentTime within start/end times)
%   - Classification ('Restricted' or 'Geofence')
%
% Circular zones are treated as CYLINDERS:
%   - Circular cross-section in x-y plane with specified radius
%   - Vertical extrusion between min_z and max_z
%
% Inputs:
%   geoData       - Geographical zone data bus structure
%   currentTime   - Current time bus structure
%   ref_lat       - Reference latitude for ENU origin (degrees)
%   ref_lon       - Reference longitude for ENU origin (degrees)
%   ref_alt       - Reference altitude for ENU origin (meters)
%
% Outputs:
%   circular_zones - 16×7 array [cx, cy, cz, radius, min_z, max_z, type]
%                    type = 0 (Restricted), 1 (Geofence)
%                    Unused rows filled with NaN
%   polygon_zones  - 16×36 array [v1x,v1y,...,v16x,v16y, min_z, max_z, type, num_verts]
%                    32 columns for vertices (16 verts × 2 coords)
%                    Unused vertices/rows filled with NaN

    zones = geoData.zones_to_set.zones;

    % Fixed-size preallocations
    MAX_ZONES = 16;
    MAX_VERTICES = 16;

    circular_zones = nan(MAX_ZONES, 7);   % [cx, cy, cz, r, min_z, max_z, type]
    polygon_zones = nan(MAX_ZONES, 36);   % [v1x,v1y,...,v16x,v16y, min_z, max_z, type, num_verts]

    circular_count = 0;
    polygon_count = 0;

    for j = 1:length(zones)
        zone = zones(j);

        % Filter 1: Skip inactive zones
        if ~is_zone_active(zone, currentTime)
            continue;
        end

        % Filter 2: Get classification string
        classificationStr = get_classification_string(zone);

        % Filter 3: Determine zone type
        isRestricted = strcmp(classificationStr, 'Restricted');
        isGeofence = strcmp(classificationStr, 'Geofence');

        if ~isRestricted && ~isGeofence
            continue;
        end

        % Set type flag: 0 = Restricted, 1 = Geofence
        if isRestricted
            zone_type = 0;
        else
            zone_type = 1;
        end

        % Convert zone to ENU based on shape type
        switch zone.shape_type
            case 2  % CIRCULAR TYPE (CYLINDER)
                if circular_count >= MAX_ZONES
                    warning('Maximum circular zones (%d) exceeded. Skipping remaining zones.', MAX_ZONES);
                    break;
                end

                circular_count = circular_count + 1;

                % Get center GPS coordinates
                center_lat = zone.circle_boundary.center.latitude_deg;
                center_lon = zone.circle_boundary.center.longitude_deg;

                % Get altitude bounds
                min_alt_gps = zone.min_altitude.value;
                max_alt_gps = zone.max_altitude.value;
                center_alt = (min_alt_gps + max_alt_gps) / 2.0;

                % Convert center to ENU
                [cx, cy, cz] = gpsToENU(center_lat, center_lon, center_alt, ref_lat, ref_lon, ref_alt);

                % Convert altitude bounds to ENU
                min_z_enu = min_alt_gps - ref_alt;
                max_z_enu = max_alt_gps - ref_alt;
                radius = zone.circle_boundary.radius_meters;

                % Store: [cx, cy, cz, radius, min_z, max_z, type]
                circular_zones(circular_count, :) = [cx, cy, cz, radius, min_z_enu, max_z_enu, zone_type];

            case 1  % POLYGONAL TYPE (EXTRUDED)
                if ~isempty(zone.polygon_boundary.vertices)
                    if polygon_count >= MAX_ZONES
                        warning('Maximum polygon zones (%d) exceeded. Skipping remaining zones.', MAX_ZONES);
                        break;
                    end

                    polygon_count = polygon_count + 1;

                    vertices_gps = zone.polygon_boundary.vertices;
                    n_vertices = min(length(vertices_gps), MAX_VERTICES);  % Cap at max

                    if length(vertices_gps) > MAX_VERTICES
                        warning('Polygon zone has %d vertices. Truncating to %d.', length(vertices_gps), MAX_VERTICES);
                    end

                    % Initialize row with NaN
                    poly_row = nan(1, 36);

                    % Convert vertices to ENU
                    for i = 1:n_vertices
                        vert_lat = vertices_gps(i).latitude_deg;
                        vert_lon = vertices_gps(i).longitude_deg;

                        [vx, vy, ~] = gpsToENU(vert_lat, vert_lon, ref_alt, ref_lat, ref_lon, ref_alt);

                        % Store in columns: v1x=1, v1y=2, v2x=3, v2y=4, etc.
                        poly_row((i-1)*2 + 1) = vx;
                        poly_row((i-1)*2 + 2) = vy;
                    end

                    % Convert altitude bounds
                    min_z_gps = zone.min_altitude.value;
                    max_z_gps = zone.max_altitude.value;
                    min_z_enu = min_z_gps - ref_alt;
                    max_z_enu = max_z_gps - ref_alt;

                    % Store metadata in last 4 columns
                    poly_row(33) = min_z_enu;
                    poly_row(34) = max_z_enu;
                    poly_row(35) = zone_type;
                    poly_row(36) = n_vertices;

                    polygon_zones(polygon_count, :) = poly_row;
                end
        end
    end
end

% --- Helper Functions ---

function str = get_classification_string(zone)
    classification_uint8 = zone.metadata.classification;
    first_null = find(classification_uint8 == 0, 1);
    effective_length = numel(classification_uint8);
    if ~isempty(first_null)
        effective_length = first_null(1) - 1;
    end
    if effective_length < 0
        effective_length = 0;
    end
    valid_chars = classification_uint8(1:effective_length);
    str = char(valid_chars(:)');
end

function isActive = is_zone_active(zone, currentTime)
    isActive = false;
    if zone.status ~= 1, return; end
    startTime = zone.active_time.start_time_utc;
    endTime = zone.active_time.end_time_utc;
    isStartTimeZero = (startTime.sec == 0 && startTime.nanosec == 0);
    isEndTimeZero = (endTime.sec == 0 && endTime.nanosec == 0);
    if isStartTimeZero && isEndTimeZero, isActive = true; return; end
    currentSec = currentTime.sec;
    currentNano = currentTime.nanosec;
    isAfterStart = isStartTimeZero || (currentSec > startTime.sec) || ...
                   (currentSec == startTime.sec && currentNano >= startTime.nanosec);
    isBeforeEnd = isEndTimeZero || (currentSec < endTime.sec) || ...
                  (currentSec == endTime.sec && currentNano <= endTime.nanosec);
    isActive = isAfterStart && isBeforeEnd;
end
