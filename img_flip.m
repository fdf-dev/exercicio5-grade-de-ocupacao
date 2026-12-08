function [flipped_img] = img_flip(img)

    [size_y, size_x, channels] = size(img);
    
    flipped_img = zeros(size_y, size_x, channels,'uint8');
    
    j = size_y;
    
    for i = 1:size_y
        flipped_img(i,:,:) = img(j,:,:);
        
        j = j-1;
    end

end