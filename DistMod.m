%%	DistMod
% 	Descricao:
% 		Calcula o modulo da distancia entre 2 pontos.
% 	Parametros:
% 		pt1 = ponto 1
% 		pt2 = ponto 2			
%%-------------------------------------------------------------------------
function [dist] = DistMod(pt1, pt2)

	delta_x = (pt2(1) - pt1(1));
	delta_y = (pt2(2) - pt1(2));

	if((pt1(1) == -1)||(pt2(1) == -1))
		dist = 10000.0;
	else
		dist = sqrt(delta_x*delta_x + delta_y*delta_y);
    end
end