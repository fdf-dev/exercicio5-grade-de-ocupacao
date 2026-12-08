%%	Polar2Cart
% 	Descricao:
% 		Converte de coordenadas polares (raio e angulo) para coordenadas cartesianas 
% 		(x e y).
% 	Parametros:
% 		center = ponto central das coordenadas
% 		radius = raio
% 		angle = angulo
%%-------------------------------------------------------------------------
function [pt] = Polar2Cart(center, radius, angle)

    x_inc = radius*cos(angle);
	y_inc = radius*sin(angle);
	
	x_pos = center(1);
	if ( x_inc ~=  0.0)
		x_pos = x_pos + x_inc;
    end

	y_pos = center(2);
	if ( y_inc ~=  0.0)
		y_pos = y_pos + y_inc;
    end

	pt = [x_pos y_pos];
end