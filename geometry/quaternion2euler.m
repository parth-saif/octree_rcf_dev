function [roll, pitch, yaw] = quaternion2euler(q)
% Convert quaternion to Euler angles (roll, pitch, yaw) in ENU frame
%
% Input:
%   q - [4x1] quaternion [qx, qy, qz, qw] (MAVROS/ROS format)
%       Quaternion represents orientation in ENU frame
%
% Output:
%   roll  - Roll angle φ (rad) - rotation about X-axis (East)
%   pitch - Pitch angle θ (rad) - rotation about Y-axis (North)  
%   yaw   - Yaw angle ψ (rad) - rotation about Z-axis (Up)
%
% Convention: ZYX Euler angles (yaw-pitch-roll)
%   - Matches the convention used in QuadcopterModel and FixedWingModel
%   - Rotation order: Yaw (ψ) → Pitch (θ) → Roll (φ)
%   - Body frame to world frame (ENU)

    % Validate input
    if length(q) ~= 4
        error('Quaternion must be a 4-element vector [qx, qy, qz, qw]');
    end
    
    % Ensure column vector
    q = q(:);
    
    % Extract components (MAVROS format: [qx, qy, qz, qw])
    qx = q(1);
    qy = q(2);
    qz = q(3);
    qw = q(4);
    
    % Normalize quaternion
    norm_q = sqrt(qw^2 + qx^2 + qy^2 + qz^2);

    qw = qw / norm_q;
    qx = qx / norm_q;
    qy = qy / norm_q;
    qz = qz / norm_q;
    
    % Convert quaternion to Euler angles (ZYX convention)
    % This matches the rotation matrix used in the predictive models
    
    % Roll (φ) - rotation about X-axis
    sinr_cosp = 2 * (qw * qx + qy * qz);
    cosr_cosp = 1 - 2 * (qx^2 + qy^2);
    roll = atan2(sinr_cosp, cosr_cosp);
    
    % Pitch (θ) - rotation about Y-axis
    sinp = 2 * (qw * qy - qz * qx);
    % Clamp to avoid numerical issues with asin
    if abs(sinp) >= 1
        pitch = sign(sinp) * pi/2;  % Use ±90° for singularity
    else
        pitch = asin(sinp);
    end
    
    % Yaw (ψ) - rotation about Z-axis
    siny_cosp = 2 * (qw * qz + qx * qy);
    cosy_cosp = 1 - 2 * (qy^2 + qz^2);
    yaw = atan2(siny_cosp, cosy_cosp);
    
end