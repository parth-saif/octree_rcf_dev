function R = rpy_to_rotation_matrix(roll, pitch, yaw)
% Convert roll-pitch-yaw Euler angles to rotation matrix
%
% Creates a 3x3 rotation matrix from Euler angles using ZYX convention
% (yaw-pitch-roll). This is the standard aerospace convention.
%
% COORDINATE FRAMES:
%   World frame: ENU (East-North-Up), fixed to ground
%     X_world = East
%     Y_world = North
%     Z_world = Up
%
%   Body frame: FLU (Forward-Left-Up), rotates with drone
%     X_body = Forward (nose direction)
%     Y_body = Left
%     Z_body = Up
%
%   The input angles (roll, pitch, yaw) describe how the drone body frame
%   is oriented relative to the ENU world frame. These are obtained
%   from MAVROS quaternion via quaternion2euler conversion.
%
%   - roll  (φ): Rotation about X-axis (East in ENU)  [radians]
%   - pitch (θ): Rotation about Y-axis (North in ENU) [radians]
%   - yaw   (ψ): Rotation about Z-axis (Up in ENU)    [radians]
%
% Inputs:
%   roll  - Roll angle (radians), rotation about X-axis (East)
%   pitch - Pitch angle (radians), rotation about Y-axis (North)
%   yaw   - Yaw angle (radians), rotation about Z-axis (Up)
%
% Output:
%   R     - 3x3 rotation matrix transforming body → world (ENU)

    % Rotation about x-axis (roll)
    Rx = [1,         0,          0;
          0, cos(roll), -sin(roll);
          0, sin(roll),  cos(roll)];

    % Rotation about y-axis (pitch)
    Ry = [ cos(pitch), 0, sin(pitch);
           0,          1,          0;
          -sin(pitch), 0, cos(pitch)];

    % Rotation about z-axis (yaw)
    Rz = [cos(yaw), -sin(yaw), 0;
          sin(yaw),  cos(yaw), 0;
          0,         0,        1];

    % Combined rotation (ZYX convention: R = Rz * Ry * Rx)
    R = Rz * Ry * Rx;
end
