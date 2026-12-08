%--------------------------------------------------------------------
% Return the current image of the world from the current position.
% inputs:
%       map = map object to retrieve the image
%       camera = camera to pixels vectors at the origin
%       u_size = camera resolution u
%       v_size = camera resolution v
%       r_pose = robot pose (x,y,theta)
%       c_pose = camera pose (x,y,z,roll,pitch,yaw)
% outputs:
%       img      = image projection from current position
%       camera_position = camera current position
%       projection = image projection limits
%--------------------------------------------------------------------
function [img, camera_position, projection] = GetImage(map, camera, u_size, v_size, r_pose, c_pose_0)
    
    [m,n,channels] = size(map.img_flip);

%%  
    persistent cols_matrix;
    persistent rows_matrix;
    persistent pixel_matrix;
    persistent pixel_vector;
    persistent v_vector;
    
    [rows, cols] = size(cols_matrix);
    if(cols ~= u_size)
        cols_matrix = repmat(linspace(1,u_size,u_size),v_size,1);
    
        rows_matrix = repmat(linspace(1,v_size,v_size),u_size,1)';
        
        % Pixel position
        pixel_matrix = cols_matrix + (rows_matrix - 1).*u_size;

        pixel_vector = pixel_matrix(:);
        
        [p_rows, p_cols] = size(pixel_vector)
        
        v_vector = zeros(3,p_rows);
    end
     
    n_elements = size(pixel_vector);
    
    camera_position = [c_pose_0(1);c_pose_0(2);c_pose_0(3); 1];
    
    % Apply the transformation to the camera position at the robot in the 
    % origin    
    camera_trans = transl(c_pose_0(1), c_pose_0(2),c_pose_0(3))*trotz(c_pose_0(6))*troty(c_pose_0(5))*trotx(c_pose_0(4))*camera;
    
    % Transform to the current position of the robot
    camera_position = transl(r_pose(1), r_pose(2),0)*trotz(r_pose(3))*camera_position;
    camera_trans = transl(r_pose(1), r_pose(2),0)*trotz(r_pose(3))*camera_trans;
    
    v_vector(:) = [(camera_trans(1,pixel_vector(:)) - camera_position(1)); (camera_trans(2,pixel_vector(:)) - camera_position(2));(camera_trans(3,pixel_vector(:)) - camera_position(3))];
    
    v_valids = (v_vector(3,:) < 0);
    v_invalids = 1 - v_valids;
            
    if(channels == 3)        
        img = uint8(ones(v_size,u_size,3));
        img(:,:,1) = img(:,:,1)*153;
        img(:,:,2) = img(:,:,2)*217;
        img(:,:,3) = img(:,:,3)*234;
    else
        img = uint8(255.*ones(v_size,u_size));
    end
    
    t_vector = -camera_position(3)./(v_vector(3,:) + 1*v_invalids);
    x_vector = v_valids(1,:).*round((camera_position(1) + v_vector(1,:).*t_vector(1,:))./map.img_scale);% + (u_size - 1)/2 + 1);
    y_vector = v_valids(1,:).*round((camera_position(2) + v_vector(2,:).*t_vector(1,:))./map.img_scale);% + (v_size - 1)/2 + 1);

    map_valid = (x_vector(:) > 0).*(x_vector(:) <= n).*(y_vector(:) > 0).*(y_vector(:) <= m);
    map_valid_inv = 1 - map_valid;
    
    map.img_flip(1,1,:) = 180;
    
    map_rows = map_valid(:).*y_vector(:) + map_valid_inv(:).*1;
    map_cols = map_valid(:).*x_vector(:) + map_valid_inv(:).*1;

    %img = getImageC(map.img_flip, map_rows, map_cols, rows_matrix, cols_matrix);
    getImageC(map.img_flip, map_rows, map_cols, rows_matrix, cols_matrix, img);
%     fprintf('Before for\n');
%     for i = 1:n_elements
%         img(rows_matrix(i),cols_matrix(i),:) = map.img_flip(map_rows(i), map_cols(i), :);
%     end
%     
%     fprintf('After for\n');

%%    
%     camera_position = [c_pose_0(1);c_pose_0(2);c_pose_0(3); 1];
%     
%     % Apply the transformation to the camera position at the robot in the 
%     % origin    
%     camera_trans = transl(c_pose_0(1), c_pose_0(2),c_pose_0(3))*trotz(c_pose_0(6))*troty(c_pose_0(5))*trotx(c_pose_0(4))*camera;
%     
%     % Transform to the current position of the robot
%     camera_position = transl(r_pose(1), r_pose(2),0)*trotz(r_pose(3))*camera_position;
%     camera_trans = transl(r_pose(1), r_pose(2),0)*trotz(r_pose(3))*camera_trans;
%    
%     if(channels == 3)        
%         img = uint8(ones(v_size,u_size,3));
%         img(:,:,1) = img(:,:,1)*153;
%         img(:,:,2) = img(:,:,2)*217;
%         img(:,:,3) = img(:,:,3)*234;
%     else
%         img = uint8(255.*ones(v_size,u_size));
%     end 
%         
%     for col = 1:u_size
%         for row = 1:v_size
%             
%             % Pixel position
%             pixel = col + (row - 1)*u_size;
%             
%             v = [(camera_trans(1,pixel) - camera_position(1)); (camera_trans(2,pixel) - camera_position(2));(camera_trans(3,pixel) - camera_position(3))];
%             
%             % Check if z coordinate is negative
%             if((v(3)) < 0)
%                 
%                 % Intersection between line and plane
%                 % x = x0 + at
%                 % y = y0 + bt
%                 % z = z0 + ct
%                 % z = 0; % plane                
%                 t = -camera_position(3)/v(3);
%                 x = round((camera_position(1) + v(1)*t)/map.img_scale);% + (u_size - 1)/2 + 1);
%                 y = round((camera_position(2) + v(2)*t)/map.img_scale);% + (v_size - 1)/2 + 1);
%                 
%                 if( (x > 0)&&(x <= n)&&(y > 0)&&(y <= m) )
%                     if(channels == 3)
%                         %if( (map.img_flip(y, x, 1) ~= 255)||(map.img_flip(y, x, 1) ~= 255)||(map.img_flip(y, x, 1) ~= 255) )
%                             img(row,col,1) = map.img_flip(y, x, 1);
%                             img(row,col,2) = map.img_flip(y, x, 2);
%                             img(row,col,3) = map.img_flip(y, x, 3);                          
%                         %end
%                     else
%                         %if(map.img_flip(y, x) ~= 255)
%                             img(row,col) = map.img_flip(y, x);
%                         %end    
%                     end
%                 end
%             end
%         end
%     end  
    
    %%
    projection = zeros(2,5);
%     for row = 1:v_size
%         % Pixel position
%         col = 1;
%         pixel = col + (row - 1)*u_size;
%         v = [(camera_trans(1,pixel) - camera_position(1)); (camera_trans(2,pixel) - camera_position(2));(camera_trans(3,pixel) - camera_position(3))];
% 
%         % Check if z coordinate is negative
%          if(v(3) < 0)
% 
%             % Intersection between line and plane             
%             t = -camera_position(3)/(v(3));
%             x = round((camera_position(1) + v(1)*t)/map.img_scale);% + (u_size - 1)/2 + 1);
%             if(x <= 0)
%                 x = 1;
%             end
%             if(x > n)
%                 x = n;
%             end
%             y = round((camera_position(2) + v(2)*t)/map.img_scale);% + (v_size - 1)/2 + 1);
%             if(y <= 0)
%                 y = 1;
%             end
%             if(y > m)
%                 y = m;
%             end
% 
%             projection(:,1) = [x;y];
%             projection(:,5) = [x;y];
%             
%             break;
%          end
%     end
%     
%     % Pixel position
%     col = 1; row = v_size;
%     pixel = col + (row - 1)*u_size;
%     v = [(camera_trans(1,pixel) - camera_position(1)); (camera_trans(2,pixel) - camera_position(2));(camera_trans(3,pixel) - camera_position(3))];
% 
%     % Check if z coordinate is negative
%      if(v(3) < 0)
% 
%         % Intersection between line and plane             
%         t = -camera_position(3)/(v(3));
%         x = round((camera_position(1) + v(1)*t)/map.img_scale);% + (u_size - 1)/2 + 1);
%         if(x <= 0)
%             x = 1;
%         end
%         if(x > n)
%             x = n;
%         end
%         y = round((camera_position(2) + v(2)*t)/map.img_scale);% + (v_size - 1)/2 + 1);
%         if(y <= 0)
%             y = 1;
%         end
%         if(y > m)
%             y = m;
%         end
%         
%         projection(:,2) = [x;y];
%     end
% 
%     % Pixel position
%     col = u_size; row = v_size;
%     pixel = col + (row - 1)*u_size;
%     v = [(camera_trans(1,pixel) - camera_position(1)); (camera_trans(2,pixel) - camera_position(2));(camera_trans(3,pixel) - camera_position(3))];
% 
%     % Check if z coordinate is negative
%      if(v(3) < 0)
% 
%         % Intersection between line and plane             
%         t = -camera_position(3)/(v(3));
%         x = round((camera_position(1) + v(1)*t)/map.img_scale);% + (u_size - 1)/2 + 1);
%         if(x <= 0)
%             x = 1;
%         end
%         if(x > n)
%             x = n;
%         end
%         y = round((camera_position(2) + v(2)*t)/map.img_scale);% + (v_size - 1)/2 + 1);
%         if(y <= 0)
%             y = 1;
%         end
%         if(y > m)
%             y = m;
%         end
%         
%         projection(:,3) = [x;y];
%     end
%     
%     % Pixel position
%     for row = 1:v_size
%         col = u_size; 
%         pixel = col + (row - 1)*u_size;
%         v = [(camera_trans(1,pixel) - camera_position(1)); (camera_trans(2,pixel) - camera_position(2));(camera_trans(3,pixel) - camera_position(3))];
% 
%         % Check if z coordinate is negative
%         if(v(3) < 0)
% 
%             % Intersection between line and plane             
%             t = -camera_position(3)/(v(3));
%             x = round((camera_position(1) + v(1)*t)/map.img_scale);% + (u_size - 1)/2 + 1);
%             if(x <= 0)
%                 x = 1;
%             end
%             if(x > n)
%                 x = n;
%             end
%             y = round((camera_position(2) + v(2)*t)/map.img_scale);% + (v_size - 1)/2 + 1);
%             if(y <= 0)
%                 y = 1;
%             end
%             if(y > m)
%                 y = m;
%             end
% 
%             projection(:,4) = [x;y];
%             
%             break;
%         end
%     end
    
end