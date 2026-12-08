%--------------------------------------------------------------------
% Find the line parameters by the SVD method
% inputs:
%       point_list = point list with the problable line
%       point_list_size = Size of the point list
%       s_cols = image column size
%       s_rows = image row size
% outputs:
%       main_angle = main component angle
%       pt1 = first point of the line
%       pt2 = second point of the line
%--------------------------------------------------------------------
function [main_angle, pt1, pt2] = FindLine(point_list, point_list_size, s_cols, s_rows)

    center = sum(point_list)/point_list_size;

    new_list = [ (point_list(:,1) - center(1)) (point_list(:,2) - center(2)) ];

    [~,~,V] = svd(new_list);

    main_angle = atan2(V(2, 1), V(1, 1))*180.0/pi;
    main_angle_aux = atan2(V(2, 2), V(1, 2))*180.0/pi;

    % Check if the axes are mirrored
    if (PositiveAngle(main_angle_aux - main_angle, 360.0) > 180.0)
        main_angle = atan2(-V(2, 1), -V(1, 1))*180.0/pi;			
    end

    main_angle = PositiveAngle(main_angle, 360.0);

    main_angle = CheckAngleConformity(point_list, center, main_angle);  

    dist = DistMod(point_list(point_list_size,:), center);
    
    % Adjust the new line features to the image limit
    % y = m*x + b
    if(cos(main_angle*pi/180.0) == 0)
        pt1 = [center(1) s_rows];
    else
        m_line = tan(main_angle*pi/180.0);
        b_line = center(2) - m_line*center(1);

        pt1 = [ (s_rows - b_line)/m_line     s_rows];  

        if(pt1(1) < 1)
            pt1 = [ 1  m_line*1+b_line]; 
        end

        if(pt1(1) > s_cols)
            pt1 = [ s_cols m_line*s_cols+b_line]; 
        end
    end

    pt2 = Polar2Cart(center, dist, main_angle*pi/180.0);

end