%--------------------------------------------------------------------
% Draw the robot in the current image
% inputs:
%       map = map where the robot will be drawn
%       robot = robot to be drawn
%       draw_pose = pose to be drawn (x, y, theta)
%       expansion = robot expation in meters
% outputs:
%     
%--------------------------------------------------------------------
function[] = DrawRobot(map, robot, draw_pose, expansion)
    
    robot_dim = [   robot.ROBOT_BACK      robot.ROBOT_FRONT     robot.ROBOT_FRONT     robot.ROBOT_BACK      robot.ROBOT_BACK
                    robot.ROBOT_RIGHT     robot.ROBOT_RIGHT     robot.ROBOT_LEFT      robot.ROBOT_LEFT      robot.ROBOT_RIGHT
                    0               0               0               0               0
                    1               1               1               1               1];
    
    robot_expansion  = [    (robot.ROBOT_BACK-expansion)  (robot.ROBOT_FRONT+2.0*expansion) (robot.ROBOT_FRONT+2.0*expansion) (robot.ROBOT_BACK-expansion)  (robot.ROBOT_BACK-expansion)
                            (robot.ROBOT_RIGHT-expansion) (robot.ROBOT_RIGHT-expansion)     (robot.ROBOT_LEFT+expansion)      (robot.ROBOT_LEFT+expansion)  (robot.ROBOT_RIGHT-expansion)
                            0                       0                           0                           0                       0
                            1                       1                           1                           1                       1];   
  
    robot_dim(1,:) = robot_dim(1,:)./map.img_scale;
    robot_dim(2,:) = robot_dim(2,:)./map.img_scale;

    robot_expansion(1,:) = robot_expansion(1,:)./map.img_scale;
    robot_expansion(2,:) = robot_expansion(2,:)./map.img_scale;

    robot_dim = transl(draw_pose(1)/map.img_scale, draw_pose(2)/map.img_scale,0)*trotz(draw_pose(3))*robot_dim;
    robot_expansion = transl(draw_pose(1)/map.img_scale, draw_pose(2)/map.img_scale,0)*trotz(draw_pose(3))*robot_expansion;

    fill(round(robot_dim(1,:)), map.img_size_y - round(robot_dim(2,:)), robot.r_color);

    if(expansion > 0)
        plot(round(robot_expansion(1,:)), map.img_size_y - round(robot_expansion(2,:)), 'y');
    end
    
end