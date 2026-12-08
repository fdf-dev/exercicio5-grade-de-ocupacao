%--------------------------------------------------------------------------
%   This application was developped by Danilo Alves de Lima to 
% simulate a robot movement in an environment with a camera and a laser. 
% Due to the complexity of the camera reprojection implemented, the 
% algorithm is not real time. So to stop it in any moment use the 
% CTRL + c command. It is also able to record a video of the 
% simulation, which must be closed by the command 
%--------------------------------------------------------------------------

clear all; close all;  clc;

video = 0;              % Enable the video writer: 0 = no
                        %                          1 = yes

use_camera = 0;        % 0 = no
                       % 1 = yes
use_laser = 1;         % 0 = no
                       % 1 = yes
use_occ = use_laser;
                       
steps = 800;        % Simulation steps

delta_t = 0.1;      % time between each step

%%
%------------------------- Robot definition -------------------------------
% Constructor
%   Inputs:
%       robot_type: type of the robot (0 = car-like robot; 1 = pioneer-like robot)
%       robot_model: model of the robot (0 = kinematic model; 1 = dynamic model)
%       t: Integration time (s) 
%       color: colour to draw the robot
%   Outputs:
%       obj = new object
% Modelo cinematico (o dinamico, exercicio 1, ainda nao esta implementado)
robot = Robot(0, 0, delta_t, 'r');
%robot = Robot(0, 1, 0.001, 'r');

v_1 = 1;
v_2 = 0;

% Set robot state (x, y, \theta, \phi, v_1, v_2)
% Partida na faixa externa da reta inferior, esterçamento zero (a faixa interna tem um carro parado logo a frente)
InitialState(robot, 50, 3.9, pi, 0, v_1, v_2);

%--------------------------------------------------------------------------

%%
%------------------------- Map initialization -----------------------------
% File name and map scale
map = Map('road with uncontinuos lanes.png', 0.063);
%--------------------------------------------------------------------------

%%
%------------------- Laser sensor parameters ---------------------------
% Constructor
%   Inputs:
%       FOV = Field of view
%       n = Number of laser samples
%       d_max = Max distance to an obstacle
%       l_pose0 = Laser pose in the car-like robot [x y 0 1]
%   Outputs:
%       obj = new object
laser = LaserSensor(270*pi/180, 90, 30, [3 0 0 1]');
%laser = LaserSensor(270*pi/180, 90, 17, [0.2 0 0 1]');
%-----------------------------------------------------------------------

%%
%-------------------- Camera sensor parameters -------------------------
% Constructor
%   Inputs:
%       u = number of columns
%       v = number of lines
%       pose = the camera pose (x, y, z, row, pitch, yaw)
%       lens = lens type (0 = 6mm; 1 = 1.8mm)
%   Outputs:
%       obj = new object
camera = CameraSensor(1024, 540, [2 0 2 -(12.5288 + 90)*pi/180 0 -pi/2], 1); 
%camera = CameraSensor(640, 480, [2 0 2 -(12.5288 + 90)*pi/180 0 -pi/2], 1); 
%camera = CameraSensor(640, 480, [0 0 0.3 -(c_tilt + 90)*pi/180 0 -pi/2], 1); 
%-----------------------------------------------------------------------

%%
%------------------- Occupancy Grid Parameters -------------------------
% Constructor
%   Inputs:
%       FOV = Field of view of the occupancy grid
%       num_read = Number of reading in the occupancy grid
%       d_max_grid = Max distance to the obstacle
%       d_min_grid = Min distance to the obstacle
%       scale = Cell subdivision (meter/pixel)
%   Outputs:
%       m = new object
grid = Occ_Grid(2*pi*270/360, 150, 25, 0.25, 0.20);
%-----------------------------------------------------------------------

%%
%------------------------- Video recorder ------------------------------
if (video == 1)
    avi1 = VideoWriter('Video global.avi');
    avi1.FrameRate = 1/robot.delta_t;
    open(avi1);
    fig1 = figure(1);
    
    if(use_camera)
        avi2 = VideoWriter('Video camera image.avi');
        avi2.FrameRate = 1/robot.delta_t;
        open(avi2);
        fig2 = figure(2);
    end
    
    if(use_laser)
        avi3 = VideoWriter('Video occupancy grid image.avi');
        avi3.FrameRate = 1/robot.delta_t;
        open(avi3);
        fig3 = figure(3);
    end
    
    h = waitbar(0,'Please wait...');
end

%%
% Main loop
for i = 1:steps
    
    if(use_camera == 1)
        
        % Get the camera image for the current robot's pose
        [img] = GetImage(camera, map, robot);

    end
    
    %%
    % Get laser data
    if(use_laser == 1)
        
        if(use_occ == 1)
            % Translate the grid to the desired position
            grid.img = ActualizeGridPosition(grid, robot.r_pose_prev, robot.r_pose);
        end

        % Laser readings in the map
        [x_o, y_o, r_o, theta_o] = MesuarementModel(laser, map, robot);
        
        % Data filtering
        r_o = RankFilter(r_o, 5);

        if(use_occ == 1)
            % Function to apply the grid transformation according to the robot movement 
            grid.img = occupancy_grid_mappingM(grid, laser, r_o, theta_o);
            
            % Local occupancy grid readings (grid.xmin, grid.ymin,
            % grid.rmin, grid.th)
            LocalSensorModel(grid);
        end
    end
   
    %----------------------------------------------------------------------

    
    %%
    %----------------------------------------------------------------------
    
    % O seu codigo tem que estar aqui!!!!
    % Lembrando que v_1 e a velocidade linear do veiculo e v_2 e a
    % velocidade de estercamento. Você vai precisar dos obstaculos
    % detectados e eles estao representados em coordenadas polares com raio
    % r_o e angulo theta_o.
    
    if(robot.robot_model == 0)
        % In the kinematic model, the inputs are the velocities
        %
        % Controle reativo "seguir o espaco livre" usando o laser:
        %   1) considera os feixes frontais (|theta_o| <= 90 graus) com
        %      alcance limitado a 8 m, para que os obstaculos proximos
        %      (bordas da pista e carros) pesem mais que o horizonte;
        %   2) calcula a direcao media do espaco livre, com peso r^2;
        %   3) converte essa direcao em angulo de esterçamento (pure pursuit);
        %   4) v_2 (velocidade de esterçamento) e um controle proporcional
        %      saturado em v2_max.
        v_1 = min(v_1 + 0.01, 2.0);                   % acelera ate 2 m/s

        idx = abs(theta_o) <= pi/2;                   % feixes frontais
        rc  = min(r_o(idx), 8);                       % alcance limitado
        w   = rc.^2;                                  % peso de cada feixe
        psi = atan2(sum(w.*sin(theta_o(idx))), sum(w.*cos(theta_o(idx))));

        Ld = 5.0;                                     % distancia de mira (m)
        phi_des = atan(2*robot.l*sin(psi)/Ld);        % esterçamento desejado
        phi_des = max(-robot.phi_max, min(robot.phi_max, phi_des));

        v_2 = max(-robot.v2_max, min(robot.v2_max, 1.0*(phi_des - robot.r_pose(4))));
    else 
        % In the dynamic model, the inputs are the forces and the steering
        % angle delta_F
        robot.F_xF = 0.1;
        robot.F_xR = 0;
        robot.F_Ax = 0;
        robot.F_Ay = 0;
        robot.delta_F = -20*pi/180;
        
        % For visualization only
        v_1 = robot.v_cg;
    end
    
    %----------------------------------------------------------------------
    
    if(robot.robot_model == 0)
        %%
        % Set robot velocities
        %   Inputs:
        %       v_1, v_2: robot velocities  
        SetRobotVel(robot, v_1, v_2);
    end
    
    % Perform the robot movement related to the current state
    %   Inputs:
    %       dt: total simulation time for integration
    DoRobotMovement(robot, delta_t);
        
    fprintf('Inputs: v_1 = %1.3f , phi_c = %1.3f and theta_s = %1.3f; \n', v_1, robot(1).r_pose(4)*180/pi, laser.l_pose0(3)*180/pi);
    
    
    %%
    %-------------- Simulation ---------------------
    % Plot the simulated movement of the robot
    DrawMapAndRobot(map, robot, 1);
    
    if(use_laser == 1)
        % Draw the sensor readings
        %   Inputs:
        %       sensor = sensor object
        %       fig_num = figure number
        DrawSensorReadings(laser, 1);
    end
    
    if(use_camera == 1)
        % Draw the camera position
        DrawCameraPosition(camera, map, 1);
    end
   
    xlabel('X');
    ylabel('Y');

	title(['t = ' num2str(i*delta_t) ' s  step = ' num2str(i) '     v_1 = ' num2str(v_1) ' m/s   v_2 = ' num2str(v_2) 'rad/s'])  

    
    if(use_camera == 1)
       %------------------- Draw the camera image ----------------------------
        DrawCameraImage(camera, 2);
        %----------------------------------------------------------------------
    end
    
    if(use_occ == 1)
        %---------------------- Local Occupancy Grid -------------------------
        DrawOccGrid(grid, robot(1), 3)
        %----------------------------------------------------------------------
    end
    
    drawnow;
    
    % Save video frame
    if (video == 1)
        waitbar(i/steps,h)
    
        F1 = getframe(fig1);
        writeVideo(avi1, F1);
        
        if(use_camera)
            F2 = getframe(fig2);
            writeVideo(avi2, F2);
        end
        
        if(use_laser)
            F3 = getframe(fig3);
            writeVideo(avi3, F3);
        end
    end
end

% Stop the video recording
if (video == 1)
    close(h)

    close(avi1);
    if(use_camera)
        close(avi2);    
    end
    
    if(use_laser)
        close(avi3);    
    end
end