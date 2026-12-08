%--------------------------------------------------------------------
% Draw the car-like robot in the current image
% inputs:
%       x = x coordinate of the car
%       y = y coordinate of the car
%       theta = car orientation angle
%       fi = car steering angle
%       color = color to draw the car
%       option = option to plot the car middle (0) or related to the
%       its pose (1)
%       size_x = image size in x
%       size_y = image size in y
% outputs:
%     
%--------------------------------------------------------------------
function[] = DrawCar(x, y, theta, fi, color, option, size_x, size_y)
    
    global scale_map;
    global d_max_grid;
    global subdiv;

    car = [-1.0 3.0  3.0 -1.0 -1.0
           -1.0 -1.0 1.0 1.0  -1.0
            0    0    0    0     0
            1    1    1    1     1];
        
    if(option == 1)
        car(1,:) = car(1,:)./scale_map;
        car(2,:) = car(2,:)./scale_map;
    
        car = transl(x/scale_map,y/scale_map,0)*trotz(theta)*car;
        
        plot(round(car(1,:)), size_y - round(car(2,:)), color);
    else
        car(1,:) = car(1,:)./subdiv;
        car(2,:) = car(2,:)./subdiv;
    
        car = transl(round(d_max_grid/subdiv + 1), round(d_max_grid/subdiv + 1),0)*car;
        
        plot(round(car(1,:)), round(car(2,:)), color);
    end
   
    

end