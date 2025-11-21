function [lat, lon, alt, best_cost, elap_time, status, p_complete] = GeoRCF(forcasted_states, geo_fences, current_time)    

%#codegen
    % GeoRCF Function: 
    %   Recovery function for Geographical Zone constraint assurance.
    %   Current implementation - Spatial Pruning via Octree Traversal (SPOT) -  Deterministic global
    %                            optimisation that uses a branch-and-bound approach on a bounded
    %                            spatial-tree representation of search region.
    %
    %   Inputs:
    %       forecasted_states: ForecastedState message containing
    %                          current_state, predicted states and requested
    %                          state
    %       geo_fences: UserDefinedGeoZones message containing all defined
    %                   'exclusion' zones (polygon + circle) in global GPS coordinates.
    %
    %   Outputs: 
    %       lat, lon, alt: GPS location of best recovery point 
    %       elap_time: Elapsed time of RCF in seconds 
    %       status: RCF status e.g. inactive (0), evaluating (1) ... (see
    %               RCFStatus Message def)
    %       p_complete: Percentage complete of RCF (NOT IMPLEMENTED)
    % --- Start timing ---

    t_start = tic;
    status = 0; % RCF selected but inactive

    % --- Fixed Reference GPS Position for ENU Frame ---
    % Set the reference point for the ENU coordinate frame
    % Change these values to set a different reference location
    ref_lat = -35.363261;   % Reference latitude (degrees)

    ref_lon = 149.165230;   % Reference longitude (degrees)

    ref_alt = 580.0;        % Reference altitude (meters)

    % --- Unpack inputs ---
    % Drone's current state

    status = 1; % RCF analysing system state
    current_state = forcasted_states.current_state;
    drone_lat = current_state.gps.latitude;
    drone_lon = current_state.gps.longitude;
    drone_alt = current_state.gps.altitude;

    % Extract drone attitude
    q0 = [current_state.pose.pose.orientation.x;...
        current_state.pose.pose.orientation.y;...
        current_state.pose.pose.orientation.z;...
        current_state.pose.pose.orientation.w];

    [roll0, pitch0, yaw0] = quaternion2euler(q0);

    % compute rotation matrix
    rotation_matrix = rpy_to_rotation_matrix(roll0, pitch0, yaw0);

    % Convert drone GPS position to fixed ENU frame
    [drone_x, drone_y, drone_z] = gpsToENU(drone_lat, drone_lon, drone_alt, ref_lat, ref_lon, ref_alt);
    drone_pos = [drone_x, drone_y, drone_z];

    % Extract drone velocity in ENU frame
    % Twist contains velocity in body frame, need to transform to ENU
    velocity_body = [current_state.twist.twist.linear.x;
                     current_state.twist.twist.linear.y;
                     current_state.twist.twist.linear.z];
    velocity_enu = rotation_matrix * velocity_body;  % Transform to ENU frame
    velocity_enu = velocity_enu';  % Convert to row vector [vx, vy, vz]

    % Original requested state from CF
    requested_state = forcasted_states.requested_state;

    req_lat = requested_state.global_position_target.latitude;
    req_long = requested_state.global_position_target.longitude;
    req_alt = double(requested_state.global_position_target.altitude); % for some reason, only requested altitude is single type

    % convert requested GPS point to fixed ENU frame
    [req_x, req_y, req_z] = gpsToENU(req_lat, req_long, req_alt, ref_lat, ref_lon, ref_alt);
    req_state = [req_x, req_y, req_z];  % Row vector to match drone_pos

    % Convert GPS zones to fixed ENU frame
    [circular_zones, polygon_zones] = convert_geozones_to_enu(geo_fences, current_time, ref_lat, ref_lon, ref_alt);

    % --- SPOT Search parameters ---
    center = drone_pos; % centre of octree -> centred on current drone position in ENU
    spatial_bounds = 10; % half-size of root node around the centre
    max_depth = 4; % depth of octree (increased from 4 for better resolution)
    target = req_state; % target point in ENU frame
    safety_buffer = 2.5; % safety buffer in metres around the geozones

    % Cost function parameters:
    % Weights: [w_x, w_y, w_z, w_momentum, w_yaw, decay_length]
    cost_weights = [1.0,    % w_x: X-axis distance weight
                    1.0,    % w_y: Y-axis distance weight
                    0.5,    % w_z: Z-axis distance weight (lower for altitude)
                    2.0,    % w_momentum: Momentum alignment weight (prefer current direction)
                    1.0,    % w_yaw: Yaw alignment weight (prefer forward direction)
                    2.0];   % decay_length: Exponential decay rate (smaller = steeper)

    % Maximum cost for constraint violatio
    % Set high enough so violations (500) >> sum of normalized costs (~5-6)
    max_cost = 500.0;

    % Maximum expected distance for cost normalization (meters)
    % Used to normalize distance costs to [0, 1] range + clipped -> so use
    % spatial search bounds.
    max_dist = spatial_bounds;

    % --- Find best recovery point using SPOT ---
    [best_point_enu, best_cost] = SPOT(center, spatial_bounds, max_depth, target, drone_pos, velocity_enu, yaw0, circular_zones, polygon_zones, safety_buffer, rotation_matrix, cost_weights, max_cost, max_dist);

    % ---  Convert ENU recovery point to GPS ---
    [lat,lon, alt] = enuToGPS(best_point_enu(1), best_point_enu(2), best_point_enu(3), ref_lat, ref_lon, ref_alt);

    status = 4; % success

    p_complete = 1;

    % --- End timing ---
    elap_time = toc(t_start);

end