%%
% Define the camera sensor parameters
%%
classdef CameraSensor < handle & DefaultImage
    properties
        % Camera intrinsic parameters
        u_size;          % camera resolution u
        v_size;          % camera resolution v
        f_x;             % focal lenght x
        f_y;             % focal lenght y
        img_cx;          % image center in x
        img_cy;          % image center in y
        m_x;             % pixel ratio in x
        m_y;             % pixel ratio in y
        f_lenght;        % focal length (in mm)

        % Camera pose paramenters related to the robot referential
        c_pose0;        % camera pose (x, y, z, row, pitch, yaw)
        c_pose;        % current camera pose (x, y, z, row, pitch, yaw)
        
        cam_vectors;    % camera vectors to form the image
        
        v_sensor = 0;                   % Sensor angular velocity}
        v_sensor_max = 30*pi/180;       % Sensor maximum angular velicity (rad/s)
    end
    methods
        %%
        % Constructor
        %   Inputs:
        %       u = number of columns
        %       v = number of lines
        %       pose = the cameta pose (x, y, z, row, pitch, yaw)
        %       lens = lens type (0 = 6mm; 1 = 1.8mm)
        %   Outputs:
        %       obj = new object
        %%
        function obj = CameraSensor(u, v, pose, lens)
            obj.u_size = u;         % camera resolution u
            obj.v_size = v;         % camera resolution v
            obj.img_size_x = u;         % camera resolution u
            obj.img_size_y = v;         % camera resolution v
            
            % Sensor pose in homogeneous coordinate
            obj.c_pose0 = pose;   % camera pose in the robot frame [x y 0 1]
            
            if(lens == 0)
                %----------------------- Lens of 6 mm -------------------------------------
                obj.f_lenght = 0.006;       % focal lenght u (pixels) = 6 mm
                % 
                obj.f_x = 1.26209;          % focal lenght in x (normalized pixels)
                obj.f_y = 1.68279;          % focal lenght in y (normalized pixels)
                obj.m_x = obj.f_x/obj.f_lenght;     % pixel ratio in x
                obj.m_y = obj.f_y/obj.f_lenght;     % pixel ratio in y
                obj.img_cx = 0.50875;       % image center in x
                obj.img_cy = 0.510218;      % image center in y
                %--------------------------------------------------------------------------
            else
                
                %----------------------- Lens of 1.8 mm -----------------------------------
                obj.f_lenght = 0.0018;      % focal lenght u (pixels) = 1.8 mm

                obj.f_x = 0.3786;           % focal lenght in x (normalized pixels)
                obj.f_y = 0.5048;           % focal lenght in y (normalized pixels)
                obj.m_x = obj.f_x/obj.f_lenght;     % pixel ratio in x
                obj.m_y = obj.f_y/obj.f_lenght;     % pixel ratio in y
                obj.img_cx = 0.50875;       % image center in x
                obj.img_cy = 0.510218;      % image center in y
                %--------------------------------------------------------------------------

            end
                
            % Initialize the camera vectors
            obj.cam_vectors = Camera(obj);          
        end
        
        %%
        %--------------------------------------------------------------------
        % Creates vector between the camera origin and the image points.
        % inputs:
        %       f_lenght    = camera focal lenght (meters)
        %       m_x         = pixel ratio in x (pixel/m)
        %       m_y         = pixel ratio in y (pixel/m)
        %       img_cx      = principal point u
        %       img_cy      = principal point v
        %       u_size      = camera resolution u
        %       v_size      = camera resolution v
        % outputs:
        %       c       = camera vectors in homogeneous coordinates
        %--------------------------------------------------------------------
        function [c] = Camera(obj)

            c = zeros(4,obj.u_size*obj.v_size);

            for col = 1:obj.u_size
                for row = 1:obj.v_size

                    % Pixel position
                    pixel = col + (row - 1)*obj.u_size;

                    c(:, pixel) = [[0; 0; obj.f_lenght] + [((col - 1)/(obj.u_size - 1) - obj.img_cx)/obj.m_x; 0; 0] + [0; ((row - 1)/(obj.v_size - 1) - obj.img_cy)/obj.m_y; 0]; 1];
                end
            end
        end
        
        %%
        %--------------------------------------------------------------------
        % Return the current image of the world from the current position.
        % inputs:
        %       cam = camera object to retrieve the intrinsic parameters
        %       map = map object to retrieve the image
        %       robot = robot object to retrieve its parameters
        % outputs:
        %       img      = image projection from current position
        %--------------------------------------------------------------------
        function [img] = GetImage(cam, map, robot)

            [m,n,channels] = size(map.img_flip);
 
            persistent cols_matrix;
            persistent rows_matrix;
            persistent pixel_matrix;
            persistent pixel_vector;
            persistent v_vector;

            [~, cols] = size(cols_matrix);
            if(cols ~= cam.u_size)
                cols_matrix = repmat(linspace(1, cam.u_size, cam.u_size), cam.v_size, 1);

                rows_matrix = repmat(linspace(1, cam.v_size, cam.v_size), cam.u_size, 1)';

                % Pixel position
                pixel_matrix = cols_matrix + (rows_matrix - 1).*cam.u_size;

                pixel_vector = pixel_matrix(:);

                [p_rows, ~] = size(pixel_vector);

                v_vector = zeros(3,p_rows);
            end

            cam.c_pose = [cam.c_pose0(1); cam.c_pose0(2); cam.c_pose0(3); 1];

            % Apply the transformation to the camera position at the robot in the 
            % origin    
            camera_trans = transl(cam.c_pose0(1), cam.c_pose0(2), cam.c_pose0(3))*trotz(cam.c_pose0(6))*troty(cam.c_pose0(5))*trotx(cam.c_pose0(4))*cam.cam_vectors;

            % Transform to the current position of the robot
            cam.c_pose = transl(robot.r_pose(1), robot.r_pose(2),0)*trotz(robot.r_pose(3))*cam.c_pose;
            camera_trans = transl(robot.r_pose(1), robot.r_pose(2),0)*trotz(robot.r_pose(3))*camera_trans;

            v_vector(:) = [(camera_trans(1,pixel_vector(:)) - cam.c_pose(1)); (camera_trans(2,pixel_vector(:)) - cam.c_pose(2));(camera_trans(3,pixel_vector(:)) - cam.c_pose(3))];

            v_valids = (v_vector(3,:) < 0);
            v_invalids = 1 - v_valids;

            if(channels == 3)        
                cam.img = uint8(ones(cam.v_size, cam.u_size,3));
                cam.img(:,:,1) = cam.img(:,:,1)*153;
                cam.img(:,:,2) = cam.img(:,:,2)*217;
                cam.img(:,:,3) = cam.img(:,:,3)*234;
            else
                cam.img = uint8(255.*ones(cam.v_size, cam.u_size));
            end

            t_vector = -cam.c_pose(3)./(v_vector(3,:) + 1*v_invalids);
            x_vector = v_valids(1,:).*round((cam.c_pose(1) + v_vector(1,:).*t_vector(1,:))./map.img_scale);% + (u_size - 1)/2 + 1);
            y_vector = v_valids(1,:).*round((cam.c_pose(2) + v_vector(2,:).*t_vector(1,:))./map.img_scale);% + (v_size - 1)/2 + 1);

            map_valid = (x_vector(:) > 0).*(x_vector(:) <= n).*(y_vector(:) > 0).*(y_vector(:) <= m);
            map_valid_inv = 1 - map_valid;

            map.img_flip(1,1,:) = 180;

            map_rows = map_valid(:).*y_vector(:) + map_valid_inv(:).*1;
            map_cols = map_valid(:).*x_vector(:) + map_valid_inv(:).*1;

            getImageC(map.img_flip, map_rows, map_cols, rows_matrix, cols_matrix, cam.img);
        
            img = cam.img;
        end
        
        %%
        % Draw the camera position
        %   Inputs:
        %       cam = camera object
        %       map = map object
        %       fig_num = figure number
        %   Outputs:
        %%
        function DrawCameraPosition(cam, map, fig_num)
            figure(fig_num);    
            
            hold on;
            
            % Plot the laser readings
            plot(cam.c_pose(1)/map.img_scale, map.img_size_y - cam.c_pose(2)/map.img_scale,'*g');
            
            hold off;
        end
        
        %%
        % Draw the camera image
        %   Inputs:
        %       cam = camera object
        %       fig_num = figure number
        %   Outputs:
        %%
        function DrawCameraImage(cam, fig_num)
            figure(fig_num);
            
            imshow(cam.img);
        end
    end
end