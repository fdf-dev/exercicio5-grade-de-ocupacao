%%  InverseSensorModelM
%    Description: 
%       Function to use the probability density function (PDF) as a 
%       model for the measurements in the grid cell m_i.
%    Input:
%       m_i = the grid cell, where: 
%                   m_i(1) = cell position in x
%                   m_i(2) = cell position in y
%                   m_i(3) = current value of the cell
%       sensor_pose = sensor pose (x,y, theta), with the 
%                     orientation of the sensor related to the car 
%                     reference frame;
%       r_min = array with the sensor measurements in meters;
%       th = array with the readings angles in rad;
%       r_i = Euclidian distance between the sensor and the cel m_xy;
%       phi_i = orientation angle of the cell m_i related to the sensor frame;
%       subdiv = map scale (meter/pixel).
%    Output:
%       l_sensor = the logarithm of the probability (log_odd)
%%
function [l_sensor] = inverse_sensor_modelM(m_i, sensor_pose, r_min, th, r_i, phi_i, subdiv)

    % Mass center of the grid cell
    % x_i = m_i(1);
    % y_i = m_i(2);

    % Sensor pose
    % x = sensor_pose(1);
    % y = sensor_pose(2);
    % theta = sensor_pose(3);

    % Orientation angle of the grid cell
    % phi = atan2((grid_y - y), (grid_x - x)) - theta;

    % Range the angle phi to be between [-pi,pi]
    % if (phi > pi)
    %     phi = phi - 2*pi; 
    % elseif (phi < -pi)
    %     phi = phi + 2*pi; 
    % end
    
    %%--------------------- Define PDF parameters --------------------------
    % TODO: Add your code here!
        
    % distancia euclidiana entre o sensor e a celula m_i
    % r_i = ((x_i - x)^2 + (y_i - y)^2)^(1/2); 
    
    % angulo de orientacao da celula m_i
    %phi_i = phi; 
    
    % Indice da medicao mais proxima da celula analizada
    [~, k] = min(abs(phi_i - th));
    
    % Medicao do sensor no instante t (em pixels)
    z_t = r_min(k)/subdiv; 

    % Angulo de orientacao da leitura no instante t
    theta_t = th(k); 
    
    % desvio padrao referente ao erro na medicao da distancia do sensor ao obstaculo
    % (em pixels): 5% da distancia medida (mesmo ruido simulado no laser),
    % com minimo de 1 pixel para nao ficar degenerado perto do sensor.
    sigma_zt = max(1, 0.05*z_t);

    % desvio padrao referente ao erro no angulo de orientacao do sensor
    % (rad): metade da resolucao angular entre dois feixes consecutivos.
    if numel(th) > 1
        sigma_thetat = abs(th(2) - th(1))/2;
    else
        sigma_thetat = 0.5*pi/180;
    end

    % Gaussian probability model p(r_i|z_t, theta_t)
    prob = 1/(2*pi*sigma_zt*sigma_thetat) * ...
           exp(-0.5*( ((r_i - z_t)^2)/(sigma_zt^2) + ((phi_i - theta_t)^2)/(sigma_thetat^2) ));

    % If the cell is beyond the obstacle set as undiscovered region
    if ((prob < 0.5) && (r_i > z_t))
        prob = 0.5;   % regiao nao descoberta: log(0.5/0.5) = l_0 = 0
    end

    % Set max and min range to avoid numeric aproximation errors
    if (prob > 1) 
        prob = 0.9999;
    end
    if (prob < 0.0001) 
        prob = 0.0001;
    end

    % The logarithm of the probability (log_odd)
    l_sensor = log(prob/(1 - prob));

    %----------------------------------------------------------------------
end