%%
% Define the map class to access the map data
%%
classdef Map < DefaultImage
    properties        
        img_flip;        % image of the map flipped in the x axis
    end

    methods
        %%
        % Constructor
        %   Inputs:
        %       filename = name of the image file 
        %       scale = scale of the map
        %   Outputs:
        %       m = new object
        %%
        function m = Map(filename, scale)
            % image reading
            m.img = imread(filename);
            m.img_flip = m.img;
            %m.img = flip(m.img,1);
            m.img = img_flip(m.img);

            m.img_scale = scale; % m/px

            % Map size
            [m.img_size_y, m.img_size_x] = size(m.img);
        end

        %%
        % Draw the map image and the robot
        %   Inputs:
        %       robot = robot object to be drawn
        %       fig_num = figure number
        %   Outputs:
        %%
        function DrawMapAndRobot(m, robot, fig_num)
            figure(fig_num);    
            image(m.img);
            if ndims(m.img) == 2, colormap(gca, gray(256)); end
            axis image;
            set(gca, 'XTick', [], 'YTick', []);

            num = size(robot,2);

            hold on;

            for i = 1:num
                % Draw the retangle representing the robot
                DrawRobot(m, robot(i), robot(i).r_pose, 0);
            end
            hold off;
        end

    end
end