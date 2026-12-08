%%  CheckAngleConformity
% 	Descricao:
% 		Verifica e altera o angulo 'angle' para que o vetor partindo do ponto 'center' 
% 		respeite o sentido de ordenacao dos pontos contidos em point_list.
% 	Parametros:
% 		point_list = vetor com os pontos da reta
% 		center = ponto medio da lista de pontos e da reta
% 		angle = angulo da reta pincipal que mais se aproxima aos pontos em graus
%%-------------------------------------------------------------------------------------
function [ang] = CheckAngleConformity(point_list, center, angle)

    [n,m] = size(point_list);
    
    ang = angle;
	if(n > 1)
	
		% Angulos do centro ao primeiro ponto e ao segundo ponto
		first_point_angle = PositiveAngle(atan2((point_list(1,2) - center(2)), (point_list(1,1) - center(1)))*180.0/pi, 360.0);
		
		last_point_angle = PositiveAngle(atan2((point_list(n-1,2) - center(2)), (point_list(n-1, 1) - center(1)))*180.0/pi, 360.0);		

		if(first_point_angle == 0.0)
			first_point_angle = 360.0;
        end
            

		if(last_point_angle == 0.0)
			last_point_angle = 360.0;
        end

		if(ang == 0.0)
			ang = 360.0;
        end

		if(abs(first_point_angle - ang) < abs(last_point_angle - ang))
            ang = ang + 180.0;
        end	

		ang = PositiveAngle(ang, 360.0);
    end	
end