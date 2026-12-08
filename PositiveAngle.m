%%-------------------------------------------------------------------------
% 	Description:
% 		Return angle value in a interval of (limit-360º) to the	limit.
% 	Parameters:
% 		angle = angle of analisis
% 		lim = range limit
%%-------------------------------------------------------------------------
function  [ang] = PositiveAngle(angle, lim)

    ang = angle;
    
	while (ang >= lim)
		ang = ang - 360.0;
    end
	
	while (ang < (lim - 360.0))
		ang = ang + 360.0;
    end
end