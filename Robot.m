%%
% Define the robot class with the robot type
%%
classdef Robot < handle
    properties
        r_pose = {0.0; 0.0; 0.0; 0.0};  % Store the robot pose: car-like robot = { x_c;        % Car frame position in X (m)
                                        %                                          y_c;        % Car frame position in Y (m)
                                        %                                          theta_c;    % Car frame orientation Theta (rad)
                                        %                                          phi_c}      % Car front wheel angle Phi (rad)
                                        %                       pioneer-like robot = { x_c         % Robot frame position in X (m)
                                        %                                              y_c;        % Robot frame position in Y (m)
                                        %                                              theta_c;    % Robot frame orientation Theta (rad)
                                        
        r_pose_prev = {0.0; 0.0; 0.0; 0.0};       % Car's previous pose

        vel = {0.0; 0.0};            % Store the robot velocities: car-like robot = {   v_1;        % Car front wheel linear velocity (m/s)
                                     %                                                  v_2;        % Car steering angle velocity (rad/s)
                                     %                             pioneer-like robot = {   v_1;    % Robot linear velocity oriented in the X axis (m/s)
                                     %                                                      v_2;    % Robot angular velocity around the robot frame (rad/s)

        robot_type = 0;              % 0 = car-like robot
                                     % 1 = pioneer-like robot
                                     
        delta_t = 0.1;              % Integration time      
        
        r_color;                   % Robot color to be drawn
        
        robot_model = 0;            % 0 = Kinematic Model
                                    % 1 = Dynamic Model
                                
        %----------------------- Kinematic constraints ----------------------------
        %------------ Car and Pionner kinematic model parameters -------------
        v1_max;      % Car front wheel top speed (m/s) or
                            % Pionner linear top speed (m/s)
        v1_min;      % Car front wheel minimal speed (m/s) or
                            % Pionner linear minimal speed (m/s)
        v1_acc;      % Car front wheel maximum aceleration (m/s^2) or
                            % Pionner linear maximum aceleration (m/s^2)
        v1_dec;      % Car front wheel max deceleration (m/s^2) or 
                            % Pionner linear deceleration (m/s^2)
        v2_max;      % Car maximum stearing angle velicity (rad/s) or
                            % Pionner angular top speed (rad/s)
        v2_acc;      % Wifibot maximum angular aceleration (rad/s)
        phi_max;     % Car maximum stearing angle (rad)
        l;           % Car distance between axis (m) or
                            % Pionner distance from the robot frame and the wheel (m)
        wheel_r;     % Pionner wheel radius (m)
        wheel_w_max; % Pionner wheel angular velocity max (rad/s)
        
        %------------------ Car dynamic model parameters ------------------
        F_xF;        % Longitudinal force in the front wheel (N)
        F_yF;        % Lateral force in the front wheel (N)
        F_xR;        % Longitudinal force in the rear wheel (N)   
        F_yR;        % Lateral force in the rear wheel (N)   
        F_Ax;        % Longitudinal air resistance force (N)
        F_Ay;        % Lateral air resistance force (N)
        
        % Vehicle state
        x_cg;        % X of the Center of Gravity (CG) (m)
        y_cg;        % Y of the Center of Gravity (CG) (m)
        psi;         % Yaw angle (orientation) (rad)
        psi_p;       % Yaw angle (orientation) velocity (rad/s)
        beta;        % Sideslip angle (rad/s)
        v_cg;        % Vehicle velocity on the CG (m/s)
        delta_F;     % Steering angle (rad)

        psi_pp;      % Yaw angle (orientation) acceleration (rad/s^2)
        beta_p;      % Sideslip angle ratio (velocity) (rad/s)
        v_cg_p;      % Vehicle acceleration on the CG (m/s^2)

        mass;    % Vehicle mass in the CG = 2900 kg
        J_z;     % Inertial moment = 5561 kgm^2
        c_aF;    % Lateral force coeficient for front wheels = 80000 N/rad
        c_aR;    % Lateral force coeficient for rear wheels = 110000 N/rad
        l_F;     % Distance from center of gravity to front axis = 1.425 m
        l_R;     % Distance from center of gravity to rear axis = 1.425 m
        e_F;     % Front vehicle's track = 1.511 m
        e_R;     % Rear vehicle's track = 1.511 m
        e_CG;    % Distance from center of gravity to pressure point PP = 1.425 m
        g;       % Gravity = 9.81 m/s^2
        h_cog;   % Height of the COG = 0.781m
        mi_max;  % Maximum friction coefficient = 0.3

        %------ Robot dimentions related to the robot frame
        ROBOT_LEFT;      % Dimension in meters
        ROBOT_RIGHT;     % Dimension in meters
        ROBOT_FRONT;     % Dimension in meters
        ROBOT_BACK;      % Dimension in meters                        

    end
    methods
        %%
        % Constructor
        %   Inputs:
        %       robot_type: type of the robot (0 = car-like robot; 1 = pioneer-like robot)
        %       robot_model: model of the robot (0 = kinematic model; 1 = dynamic model)
        %       t: Integration time (s) 
        %       color: colour to draw the robot
        %   Outputs:
        %       obj = new object
        %%
        function obj = Robot(r_type,r_model, t, color)
            obj.robot_type = r_type;
            obj.robot_model = r_model;
            obj.delta_t = t;
            obj.r_color = color;
            
            if(obj.robot_type == 0)
                %------- Car kinematic model parameters -------
                obj.v1_max = 5;             % m/s
                obj.v1_min = 0;             % m/s
                obj.v1_acc = 0.6;           % m/s^2
                obj.v1_dec = 1.8; % m/s^2
                obj.phi_max = 2*pi*29/360;  % rad
                obj.v2_max = 0.2556;        % rad/s
                obj.l = 2.588;              % m
                
                %------- Car dynamic model parameters -------
                obj.mass = 2000;    % kg
                obj.J_z = 3349;     % kgm^2
                obj.c_aF = 80000;   % N/rad
                obj.c_aR = 110000;  % N/rad
                obj.l_F	= 1.294;    % m
                obj.l_R = 1.294;    % m
                obj.e_F = 1.511;    % m
                obj.e_R = 1.511;    % m
                obj.e_CG = 0.425;   % m
                obj.g = 9.81;       % m/s^2
                obj.h_cog = 0.781;  % m
                obj.mi_max = 0.3;
                
                obj.F_xF = 0;
                obj.F_xR = 0;
                obj.F_Ax = 0;
                obj.F_Ay = 0;

                obj.psi_pp = 0;
                obj.beta_p = 0;
                obj.v_cg_p = 0;

                % Initial state
                obj.psi_p = 0;      % rad/s
                obj.beta = 0;       % rad
                obj.v_cg = 0;         % m/s
                obj.delta_F = 0;     % rad

                obj.ROBOT_LEFT = 0.9725;         % m
                obj.ROBOT_RIGHT = -0.9725;       % m
                obj.ROBOT_FRONT = 3.427;        % m
                obj.ROBOT_BACK = -0.657;        % m
            else
                %------- Wifibot kinematic model parameters -------
                obj.l = 0.19;               % m
                obj.wheel_r = 0.07;         % m

                %----------------- Real limits (approximation) ------------------------
                %     v1_max = 1.355;                 % m/s
                %     v1_min = 0.0;                   % m/s
                %     v1_acc = 0.6;                   % m/s^2 
                %     v2_max = v1_max/(2.0*l);        % rad
                %     v2_acc = v1_acc/(2.0*l);        % rad/s
                %     v3_max = pi/8;                  % rad/s
                %     wheel_w_max = v1_max/wheel_r;   % rad/s
                %----------------------------------------------------------------------

                %------------------- Smooth actuator limits ---------------------------
                obj.v1_max = 0.6;                   % m/s
                obj.v1_min = 0.0;                   % m/s
                obj.v1_acc = 0.4;                   % m/s^2 
                obj.v2_max = pi/4.0;                % rad
                obj.v2_acc = pi/4.0;                % rad/s
                obj.wheel_w_max = obj.v1_max/obj.wheel_r;   % rad/s
                %----------------------------------------------------------------------

                obj.ROBOT_LEFT = 0.2;       % m
                obj.ROBOT_RIGHT = -0.2;     % m
                obj.ROBOT_FRONT = 0.2;      % m
                obj.ROBOT_BACK = -0.2;      % m
            end
            %-----------------------------------------------------------------------
        end
        
        %%
        % Set the initial state of the robot
        %   Inputs:
        %       x_c, y_c, theta_c, phi_c: robot pose
        %       v_1, v_2: robot velocities     
        %%
        function InitialState(obj, x_c, y_c, theta_c, phi_c, v_1, v_2)
         	%------------------------- Robot initial State ----------------------------
            if(obj.robot_model == 1)
                obj.psi_p = 0;          % rad/s
                obj.beta = 0;           % rad
                obj.v_cg = v_1;         % m/s
                obj.delta_F = phi_c;    % rad
                obj.psi = theta_c;
                obj.x_cg = x_c + obj.l_R*cos(obj.psi);
                obj.y_cg = y_c + obj.l_R*sin(obj.psi);
            end
            
            obj.r_pose = [x_c; y_c; theta_c; phi_c];
            obj.r_pose_prev = [x_c; y_c; theta_c; phi_c];

            obj.vel = [v_1; v_2];
        end
        
        %%
        % Set robot velocities
        %   Inputs:
        %       v_1, v_2: robot velocities     
        %%
        function SetRobotVel(obj, v_1, v_2)
         	
            if(v_1 > obj.v1_max)
                obj.vel(1) = obj.v1_max; 
            else if(v_1 < obj.v1_min)
                    obj.vel(1) = obj.v1_min; 
                else
                    obj.vel(1) = v_1; 
                end
            end
            
            if(v_2 > obj.v2_max)
                obj.vel(2) = obj.v2_max; 
            else if(v_1 < obj.v1_min)
                    obj.vel(1) = obj.v1_min; 
                else
                    obj.vel(2) = v_2; 
                end
            end            
        end
        
        %%
        % Perform the robot movement related to the current state
        %   Inputs:
        %       dt: total simulation time for integration
        %%
        function DoRobotMovement(obj, dt)
            
            % If dynamic model
            if(obj.robot_model == 1)
                
                % Car's previous pose (necessario para o ActualizeGridPosition)
                obj.r_pose_prev = obj.r_pose;
                
                % Do dynamic model integration (if delta_t = 0.001 and dt =
                % 0.1, the number of samples is 0.1/0.001 = 100
                for i = 1:round(dt/obj.delta_t)
                    DynamicModel(obj);
                    
                    obj.psi_p = obj.psi_p + obj.psi_pp*obj.delta_t;
                    obj.beta = obj.beta + obj.beta_p*obj.delta_t;
                    obj.v_cg = obj.v_cg + obj.v_cg_p*obj.delta_t;
                    obj.psi = obj.psi + obj.psi_p*obj.delta_t;

                    % Limit for the drift angle beta between -180 and 180 degree (in rad)
                    if (obj.beta > pi)
                        obj.beta = obj.beta - 2*pi; 
                    elseif (obj.beta < -pi)
                        obj.beta = obj.beta + 2*pi; 
                    end

                    % Limit for the orietation angle psi between -180 and 180 degree (in
                    % rad)
                    if (obj.psi > pi)
                        obj.psi = obj.psi - 2*pi; 
                    elseif (obj.psi < -pi)
                        obj.psi = obj.psi + 2*pi; 
                    end

                    obj.x_cg = obj.x_cg + obj.v_cg*cos(obj.beta + obj.psi)*obj.delta_t;
                    obj.y_cg = obj.y_cg + obj.v_cg*sin(obj.beta + obj.psi)*obj.delta_t;
                end
                
                obj.r_pose(1) = obj.x_cg - obj.l_R*cos(obj.psi);
                obj.r_pose(2) = obj.y_cg - obj.l_R*sin(obj.psi);                
                obj.r_pose(3) = obj.psi;
                obj.r_pose(4) = obj.delta_F;
            
            else
                % Velocities of each pose parameters for the car Kinematic model
                [r_pose_p] = KinematicModel(obj.r_pose, obj.vel(1), obj.vel(2), obj.l, obj.robot_type);
                
                % Car's previous pose
                obj.r_pose_prev = obj.r_pose;

                % Robot new pose by the integral os the velocities acquired from the kinematic model
                obj.r_pose = obj.r_pose + r_pose_p.*dt;

                % Limit for the car orientation value between -180 and 180 degree (in rad)
                if (obj.r_pose(3) > pi)
                    obj.r_pose(3) = obj.r_pose(3) - 2*pi; 
                elseif (obj.r_pose(3) < -pi)
                    obj.r_pose(3) = obj.r_pose(3) + 2*pi; 
                end

                %limit the pose parameters
                if(obj.robot_type == 0)
                    % Limit for the front wheel steering angle
                    if( abs(obj.r_pose(4)) > obj.phi_max)
                        obj.r_pose(4) = obj.r_pose(4)*obj.phi_max/abs(obj.r_pose(4));
                    end
                end
            end
        end
        
        %--------------------------------------------------------------------
        % Dynamic model proposed by Hundelshausen et al 2008, for a car-like 
        % robot. The referential is on the center of gravity (CG), with x
        % pointed to the front axis and z to the up.
        %
        %   Inputs:
        %       obj = this object where:
        %           obj.beta = sideslip angle (angle between the velocity vector v 
        %                      and the heading direction
        %           obj.psi_p = yaw angle rate (orientation angle velocity)
        %           obj.v_cg = velocity at the CG
        %           obj.delta_F = steering angle approximation by the Ackerman model
        %           obj.F_xF = Front wheel force in the x direction
        %           obj.F_yF = Front wheel force in the y direction
        %           obj.F_xR = Rear wheel force in the x direction
        %           obj.F_yR = Rear wheel force in the y direction
        %           obj.F_Ax = Air resistance force in the pressure point PP
        %           obj.F_Ay = Air lateral force in the pressure point PP
        %           obj.psi_pp = yaw acceleration rate
        %           obj.beta_p = sideslip angle velocity
        %           obj.v_cg_p = vehicle acceleration at the CG
        %           obj.mass = Vehicle mass in the CG
        %           obj.J_z = Inertial moment
    	%           obj.l_F = Distance from center of gravity to front axis
        %           obj.l_R = Distance from center of gravity to rear axis
        %           obj.e_CG = Distance from center of gravity to pressure point PP
        %   Outputs:
        %--------------------------------------------------------------------
        function[] = DynamicModel(obj)
            % Add your code here!!!!!!!
            
            
        end
    end
end