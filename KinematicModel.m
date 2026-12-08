%--------------------------------------------------------------------
% Kinematic model for a front wheel drive car-like robot, based on the 
% Ackerman model. The referential is on the middle of the rear axis, with x
% pointed to the front axis and z to the up.
%
%   Inputs:
%       r_pose =  robot pose (car = [x, y, theta, phi] or wifibot = [x, y, theta])
%       v1 = front wheel velocity (car) or linear velocity (wifibot)
%       v2 = steering angle velocity (car) or angular velocity (wifibot)
%       l = Distance between axis (in this simulated car it is 2.61 meters)
%       robot_type = type of the robot (0 = car and 1 = wifibot)
%   Outputs:
%       r_velocities = robot velocites: car = [x_p, y_p, theta_p, phi_p] or
%                                       wifibot = [x_p, y_p, theta_p]
%--------------------------------------------------------------------
function[r_velocities] = KinematicModel(r_pose, v1, v2, l, robot_type)
    
    if(robot_type == 0)
        % |x_p    |   | cos(theta)*cos(phi) |      | 0 |
        % |y_p    | = | sin(theta)*cos(phi) |*v1 + | 0 |*v2
        % |theta_p|   |     sin(phi)/l      |      | 0 |
        % |phi_p  |   |         0           |      | 1 |

        x_p = v1*cos(r_pose(3))*cos(r_pose(4));

        y_p = v1*sin(r_pose(3))*cos(r_pose(4));

        theta_p = v1*sin(r_pose(4))/l;

        phi_p = v2;
        
        r_velocities = [x_p; y_p; theta_p; phi_p];
    else
        % |x_p    |   | cos(theta) |      | 0 |
        % |y_p    | = | sin(theta) |*v1 + | 0 |*v2
        % |theta_p|   |     0      |      | 1 |
        
        x_p = v1*cos(r_pose(3));

        y_p = v1*sin(r_pose(3));

        theta_p = v2;
        
        r_velocities = [x_p; y_p; theta_p];
    end
    
end