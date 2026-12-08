%--------------------------------------------------------------------
% Draw the target line in the current image
% inputs:
%       img_features = image features (X1, Y1,THETA1, ...)
%       pt_2 = second point of the line
%       colour = line colour
% outputs:
%     
%--------------------------------------------------------------------
function[] = DrawTarget(img_features, pt_2, colour)

    [size_y, ~] = size(img_features);
    
    for i = 1:size_y
        % Line points
        pts = [ img_features(i, 1)     pt_2(i, 1)
                img_features(i, 2)     pt_2(i, 2) ];

        % Compose the points as homogeneous coordinates
        plot(pts(1,:), pts(2,:), colour);
    end
    
end

% %--------------------------------------------------------------------
% % Draw the vanish point in the current image
% % inputs:
% %       pt = point coordinates
% %       radius = radius of the circle 
% %       n_points = number of points of the circle
% %       colour = circle colour
% % outputs:
% %     
% %--------------------------------------------------------------------
% function[] = DrawTarget(pt, radius, n_points, colour)
% 
%     % Circle points
%     [x_cy,y_cy,z_cy] = cylinder(radius,n_points);
%     p1 = ones(4, 10 + 1);
%        
%     % Compose the points as homogeneous coordinates
%     p1(1,:) = x_cy(1,:);
%     p1(2,:) = y_cy(1,:);
%     p1(3,:) = z_cy(1,:);
%     p1 = transl(pt(1), pt(2), 0)*p1;
%     
%     fill(p1(1,:), p1(2,:), colour);
%     
% end