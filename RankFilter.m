%--------------------------------------------------------------------------
% RankFilter
% Description:
%     Mean filter aplied in the values vector in the window size defined.
% Parameters:
%     values = vector with the values
%     win_size = window size
%-------------------------------------------------------------------------- 
function [filtered_vector] = RankFilter( values, win_size)

    halfSize = floor(win_size/2);
    
    vector_size = length(values);
    
    filtered_vector = values;

    for i = 1:vector_size
        
        sum = 0;
        count = 0;
        
        for j = (i - halfSize):(i + halfSize)
            if( j >= 1 && j <= vector_size )
            
                sum = sum + values(j);
                count = count + 1;
            end
        end
        filtered_vector(i) = ( sum / count );
        
    end
end