%%
% Define the occupancy grid class 
%%
classdef Occ_Grid < DefaultImage
    properties        
        FOV_occ;            % Field of view of the occupancy grid
        n_occ;              % Number of reading in the occupancy grid
        d_max_grid;         % Max distance to the obstacle
        d_min_grid;         % Min distance to the obstacle
        
        robot_pose;             % Robot position in the grid (x, y, theta)
        robot_pose_previous;    % Previou robot position in the grid (x, y, theta)
        
        xmin, ymin;         % x_min, y_min = occ grid coordinates of the sensor readings
        rmin, th;           % r_min, th = radius and theta of each measurement
    end
    
    methods
        %%
        % Constructor
        %   Inputs:
        %       FOV = Field of view of the occupancy grid
        %       num_read = Number of reading in the occupancy grid
        %       d_max_grid = Max distance to the obstacle
        %       d_min_grid = Min distance to the obstacle
        %       scale = Cell subdivision (meter/pixel)
        %   Outputs:
        %       m = new object
        %%
        function grid = Occ_Grid(FOV, num_read, d_max, d_min, scale)
            
            grid.FOV_occ = FOV;
            grid.n_occ = num_read; 
            grid.d_max_grid = d_max; 
            grid.d_min_grid = d_min; 
            
            grid.img_scale = scale; % Cell subdivision meter/pixel

            grid.img = zeros(round(2*grid.d_max_grid/grid.img_scale + 1)); % log(1) for all positions
            
            % Grid size
            [grid.img_size_y, grid.img_size_x] = size(grid.img);
            
            grid.robot_pose = {round(grid.d_max_grid/grid.img_scale + 1); round(grid.d_max_grid/grid.img_scale + 1); 0};
        end
        
        %%
        % Function to apply the grid transformation according to the robot movement 
        %   Inputs:
        %       r_orig = robot start position
        %       r_dest = robot final position
        %   Outputs:
        %       new_grid = new grid image
        %%
        function [new_grid] = ActualizeGridPosition(grid, r_orig, r_dest)

            %new_grid = zeros(size(grid.img)); % log(1) for all positions

            delta_x = r_dest(1) - r_orig(1);
            delta_y = r_dest(2) - r_orig(2);
            theta = r_dest(3) - r_orig(3);

            % Deslocamento do robo expresso no referencial atual do robo
            % (rotacao de -r_dest(3) aplicada ao deslocamento no mundo)
            x =  delta_x*cos(r_dest(3)) + delta_y*sin(r_dest(3)); 
            y = -delta_x*sin(r_dest(3)) + delta_y*cos(r_dest(3)); 
            theta = 180*theta/pi;

            % Sem o Image Processing Toolbox (imrotate/maketform/imtransform):
            % o mesmo efeito e obtido com mapeamento inverso + interp2 (MATLAB base).
            %   1) rotaciona a grade em torno do centro por -theta (graus), 'crop'
            %   2) translada por (-x/escala, +y/escala) pixels
            % Celulas que saem da imagem recebem 0 (= l_0, nao descoberto).
            [m, n] = size(grid.img);
            [U, V] = meshgrid(1:n, 1:m);
            cx = (n + 1)/2;
            cy = (m + 1)/2;

            % Inversa da translacao: ponto de saida -> ponto da imagem rotacionada
            Up = U + x/grid.img_scale;
            Vp = V - y/grid.img_scale;

            % Inversa da rotacao (angulo -theta, em rad = -theta_rad):
            A = -theta*pi/180;
            dU = Up - cx;
            dV = Vp - cy;
            Us = cx + dU*cos(A) - dV*sin(A);
            Vs = cy + dU*sin(A) + dV*cos(A);

            new_grid = interp2(grid.img, Us, Vs, 'linear', 0);

        end
        
        %%
        % Function to map the sensor's readings into the occupancy grid
        %   Inputs:
        %       grid = occupancy grid object
        %       sensor = laser sensor object
        %       r_min = radius of the sensor's mesaurements
        %       th = angle of the sensor's measurements
        %   Outputs:
        %       new_grid = new grid image
        %%
        function [grid_t] = occcupancy_grid_mapping(grid, sensor, r_min, th)
        
            grid_t = grid.img; % init the new grid image with the previous one

            occupancy_grid_mappingC(grid.img, grid_t, sensor.l_pose0, r_min, th, sensor.FOV_Laser, grid.d_max_grid, sensor.d_max_laser, grid.img_scale);
        
        end
                
        %%
        % Function to map the sensor's readings into the occupancy grid
        %   Inputs:
        %       grid = occupancy grid object
        %       sensor = laser sensor object
        %       r_min = array with the sensor measurements in meters
        %       th = array with the angles of the sensor measurements 
        %   Outputs:
        %       new_grid = new grid image
        %%
        function [new_grid] = occupancy_grid_mappingM(grid, sensor, r_min, th)
            new_grid = grid.img; % init the new grid image with the previous one
                
            % Grid image size
            [m,n] = size(new_grid);

            % Sensor pose
            sensor_x = round(n/2) + round(sensor.l_pose0(1)/grid.img_scale);
            sensor_y = round(m/2) - round(sensor.l_pose0(2)/grid.img_scale);
            sensor_theta = -sensor.l_pose0(3);

            x_inf = 1;%n - x;
            x_sup = n;

            y_inf = 1;
            y_sup = n;
            
            % l_0 constant to be attributed to all cells in the begining of
            % the mapping process, indicating that they have not been 
            % mapped.
            l_0 = 0.0; %log(0.5/0.5); 

            % For all grid cell 
            for i = x_inf:x_sup
                for j = y_inf:y_sup

                    grid_x = i;
                    grid_y = j;

                    % Euclidean distance between the sensor and the cell
                    r_i = ((grid_x - sensor_x)^2 + (grid_y - sensor_y)^2)^(1/2);
                    
                    % Angle between the sensor X axis and the grid cell
                    phi_i = -1.0*atan2((grid_y - sensor_y), (grid_x - sensor_x)) - sensor_theta;

                    % Range the angle phi to be between [-pi,pi]
                    if (phi_i > pi)
                        phi_i = phi_i - 2*pi; 
                    elseif (phi_i < -pi)
                        phi_i = phi_i + 2*pi; 
                    end

                    % if m_i in perceptual fiel of z_t then
                    if((abs(phi_i) <= sensor.FOV_Laser/2)&&(r_i <= grid.d_max_grid/grid.img_scale))
                                               
                        %--------------- Add your code here!!! ------------

                        % Algoritmo occupancy_grid_mapping (linha 3):
                        %   l_t,i = l_(t-1),i + inv_sensor_model(m_i, x_t, z_t) - l_0
                        %
                        % m_i         = [x_i y_i l_(t-1),i] (centro de massa da celula, em pixels)
                        % sensor_pose = [x y theta] do sensor na grade (pixels, rad)
                        % r_i, phi_i  = distancia (pixels) e angulo (rad) da celula ao sensor
                        m_i = [grid_x, grid_y, grid.img(j,i)];
                        sensor_pose = [sensor_x, sensor_y, sensor_theta];

                        l_t_i = grid.img(j,i) + inverse_sensor_modelM(m_i, sensor_pose, r_min, th, r_i, phi_i, grid.img_scale) - l_0;

                        new_grid(j,i) = l_t_i;

                        %--------------------------------------------------

                        % Limit for the logarithm to avoid  numeric 
                        % imprecision
                        if(new_grid(j,i) > 9.210240366975960)
                            new_grid(j,i) = 9.210240366975960;
                        elseif(new_grid(j,i) < -9.210240366975960)
                            new_grid(j,i) = -9.210240366975960;
                        end
                    %else
                    %    % This is not necessary, once we have initiated
                    %    % the new_grid image with the previous one
                    %    new_grid(j,i) = grid.img(j,i);
                    end % if m_i
                end % for
            end % for
        end
        
        %%
        % Function to perform sensor measurements in the occupancy grid
        %   Inputs:
        %       grid = occupancy grid object
        %   Outputs:
        %%
        function [] = LocalSensorModel(grid)

            img = 1-1./(1+exp(grid.img));
            
            % map dimension
            [lin, col] = size(img);

            % robot position
            x = grid.d_max_grid/grid.img_scale + 1;
            y = grid.d_max_grid/grid.img_scale + 1;

            % vector with the sensor's measurements radius
            dmax = round(grid.d_max_grid/grid.img_scale); % max distance of the laser (px)

            
            persistent d; % laser resolution (px)
            persistent r; % resolution sampled vector

            % start variables
            if(length(grid.th) ~= grid.n_occ)                             
                % vetor with the angles of the sensor's measurement
                grid.th = -(grid.FOV_occ/2):grid.FOV_occ/(grid.n_occ-1):(grid.FOV_occ/2);
                
                d = grid.img_scale; % laser resolution (px)
                r = d:d:dmax; % resolution sampled vector         
            end
            grid.rmin = zeros(size(grid.th)) + grid.d_max_grid;    
            grid.xmin = x + (dmax*cos(grid.th));
            grid.ymin = y + (dmax*sin(grid.th));

            % for each angle
            for j = 1:length(grid.th)
                % for each radius
                for i = 1:length(r)
                    % collision position
                    px = x+(r(i)*cos(grid.th(j)));
                    py = y+(r(i)*sin(grid.th(j)));

                    % collision mapping
                    if ( (px>col) || (py>lin) || (px<1) || (py<1) )

                        grid.xmin(j) = x+(r(i)*cos(grid.th(j)));
                        grid.ymin(j) = y+(r(i)*sin(grid.th(j)));
                        grid.rmin(length(grid.th) - j +1) = r(i)*d;

                        break;
                    else if(img(round(py), round(px)) > 0.505) %image precision error
                            grid.xmin(j) = x+(r(i)*cos(grid.th(j)));
                            grid.ymin(j) = y+(r(i)*sin(grid.th(j)));
                            grid.rmin(length(grid.th) - j +1) = r(i)*d;

                            break;
                        end
                    end
               end
            end

        end
        
        %%
        % Draw the occupancy grid image and the robot
        %   Inputs:
        %       grid = grid object to be drawn
        %       robot = robot object to be drawn
        %       fig_num = figure number
        %   Outputs:
        %%
        function DrawOccGrid(grid, robot, fig_num)
            figure(fig_num);
            imagesc(1-1./(1+exp(grid.img)), [0 1]);
            colormap(gca, gray(256));
            axis image off;
            
            hold on;
            DrawRobot(grid, robot, [grid.d_max_grid grid.d_max_grid 0], 0.75);
            plot(grid.xmin, grid.ymin, 'm.', 'linewidth', 1);
            hold off;
        end
    end
end