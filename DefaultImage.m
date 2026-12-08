%%
% Define the default image parameters
%%
classdef DefaultImage < handle
    properties
        img;                    % image data
        
        img_scale;              % scale of the image

        img_size_x, img_size_y;         %size of the image
    end
end