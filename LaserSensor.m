%%
% Define the laser sensor parameters
%%
classdef LaserSensor < handle
    properties
        FOV_Laser;   % Field of view
        n_laser;     % Number of laser samples
        d_max_laser; % Max distance to an obstacle

        % Sensor pose in homogeneous coordinate
        l_pose0;   % Laser pose in the car-like robot [x y 0 1]
        
        v_sensor = 0;                   % Sensor angular velocity}
        v_sensor_max = 30*pi/180;       % Sensor maximum angular velicity (rad/s)
        
        x_map, y_map;   % map coordinates of the sensor readings
        r_obst, th_obst;      % radius and theta of each measurement
    end
    methods
        %%
        % Constructor
        %   Inputs:
        %       FOV = Field of view
        %       n = Number of laser samples
        %       d_max = Max distance to an obstacle
        %       l_pose0 = Laser pose [x y 0 1] in the robot frame
        %   Outputs:
        %       obj = new object
        %%
        function obj = LaserSensor(FOV, n, d_max, pose)
            obj.FOV_Laser = FOV;        % Field of view (rad)
            obj.n_laser = n;            % Number of laser samples
            obj.d_max_laser = d_max;    % Max distance to an obstacle (m)

            % Sensor pose in homogeneous coordinate
            obj.l_pose0 = pose;   % Laser pose [x y 0 1] in the robot frame 
        end
        
        %%
        % Perform the sensor reading in the original map
        %   Inputs:
        %       sensor = sensor object with the sensor parameters 
        %       map = map object with the image
        %       robot = robot object with pose and other parameters
        %   Outputs:
        %       x_min, y_min = map coordinates of the sensor readings
        %       r_min, th = radius and theta of each measurement
        %%
        function [xmin, ymin, rmin, th] = MesuarementModel(sensor, map, robot)

            l_pose_aux = trotz(robot.r_pose(3))*sensor.l_pose0;
                        
            l_pose_aux(1) = robot.r_pose(1) + l_pose_aux(1); 
            l_pose_aux(2) = robot.r_pose(2) + l_pose_aux(2);
            l_pose_aux(3) = robot.r_pose(3) + sensor.l_pose0(3);
            
            % Map Dimension 
            [lin, col, channels] = size(map.img);

            % sensor position 
            x = l_pose_aux(1)/map.img_scale;
            y = lin - l_pose_aux(2)/map.img_scale;

            % The map axis is inverted
            theta = -l_pose_aux(3);

            % Vector with the laser readings angles
            th = theta-(sensor.FOV_Laser/2):sensor.FOV_Laser/(sensor.n_laser-1):theta+(sensor.FOV_Laser/2);

            % Vector with the laser readings 
            dmax = round(sensor.d_max_laser/map.img_scale); % max laser distance (px)

            d = 0.5; % laser resolution (px)

            r = d:d:dmax; % resolution vector

            % initialize data
            rmin = zeros(size(th))+dmax;    
            xmin = x+(dmax*cos(th));
            ymin = y+(dmax*sin(th));

            if(channels == 3)      
                % for each angle
                for j = 1:length(th);
                    % for each radius
                    for i = 1:length(r);
                        % colision position
                        px = x+(r(i)*cos(th(j)));
                        py = y+(r(i)*sin(th(j)));

                        % map colision
                        if ( (px>col) || (py>lin) || (px<1) || (py<1) || (map.img(round(py), round(px),1) == 0) || (map.img(round(py), round(px), 1) == 185) )
                        %if ( (px>col) || (py>lin) || (px<1) || (py<1)  || (map(round(py), round(px), 3) == 185) )

                            rmin(j) = r(i);% + 0.05*r(i)*randn;
                            xmin(j) = x+(rmin(j)*cos(th(j)));
                            ymin(j) = y+(rmin(j)*sin(th(j)));

                            break; 
                        end
                    end

                    if(rmin(j) == dmax)
                        rmin(j) = rmin(j);% + 0.05*rmin(j)*randn;
                        xmin(j) = x+(rmin(j)*cos(th(j)));
                        ymin(j) = y+(rmin(j)*sin(th(j)));
                    end
                end
            else
                 % for each angle
                for j = 1:length(th);
                    % for each radius
                    for i = 1:length(r);
                        % colision position
                        px = x+(r(i)*cos(th(j)));
                        py = y+(r(i)*sin(th(j)));

                        % map colision
                        if ( (px>col) || (py>lin) || (px<1) || (py<1) || (map.img(round(py), round(px)) == 0) )

                            rmin(j) = r(i) + 0.05*r(i)*randn;
                            xmin(j) = x+(rmin(j)*cos(th(j)));
                            ymin(j) = y+(rmin(j)*sin(th(j)));

                            break;
                        end
                    end
                    if(rmin(j) == dmax)
                        rmin(j) = rmin(j) + 0.05*rmin(j)*randn;
                        xmin(j) = x+(rmin(j)*cos(th(j)));
                        ymin(j) = y+(rmin(j)*sin(th(j)));
                    end
                end
            end

            th = theta - th;
            
            sensor.x_map = xmin;
            sensor.y_map = ymin;
            
            rmin = rmin.*map.img_scale;
            sensor.r_obst = rmin;
            sensor.th_obst = th;

        end
        
        %%
        % Perform the sensor movement related to the current state
        %   Inputs:
        %       dt: total simulation time for integration
        %%
        function DoSensorMovement(obj, delta_t)
            
            obj.l_pose0(3) = obj.l_pose0(3) + obj.v_sensor*delta_t; 
        
            % Limit for the car orientation value between -180 and 180 degree (in
            % rad)
            if (obj.l_pose0(3) > pi)
                obj.l_pose0(3) = obj.l_pose0(3) - 2*pi; 
            elseif (obj.l_pose0(3) < -pi)
                obj.l_pose0(3) = obj.l_pose0(3) + 2*pi; 
            end
        end
        
        %%
        % Set sensor angular velocity
        %   Inputs:
        %       v_s: sensor velocity     
        %%
        function SetSensorVel(obj, v_s)
         	
            if(v_s > obj.v_sensor_max)
                obj.v_sensor = obj.v_sensor_max; 
            else if(v_s < -obj.v_sensor_max)
                    obj.v_sensor = -obj.v_sensor_max; 
                else
                    obj.v_sensor = v_s; 
                end
            end
        end
        
        %%
        % Draw the sensor readings
        %   Inputs:
        %       sensor = sensor object
        %       fig_num = figure number
        %   Outputs:
        %%
        function DrawSensorReadings(sensor, fig_num)
            figure(fig_num);    
            
            hold on;
            
            % Plot the laser readings
            plot(sensor.x_map, sensor.y_map, 'm.', 'linewidth', 1);
            
            hold off;
        end
    end
end