function p = brazo_dc_params(push_to_base)
% BRAZO_DC_PARAMS Parametros fisicos y de experimento para el brazo de 1 GDL
% accionado por motor DC bajo gravedad.
%
% Uso:
%   p = brazo_dc_params();      % Devuelve estructura de parametros
%   p = brazo_dc_params(true);  % Ademas carga variables en el workspace base
%
% Modelo no lineal:
%   Electrica:  La * di/dt     = u - Ra*i - Ke*omega
%   Mecanica:   J_eq * d^2th/dt^2 + b_visc*omega + m*g*l*sin(theta) = Kt*i - tau_d
%   Actuador:   -Vmax <= u <= Vmax

if nargin < 1
    push_to_base = false;
end

% --- Parametros electricos del motor DC ---
p.Ra = 2.0;        % Resistencia de armadura [Ohm]
p.La = 0.05;       % Inductancia de armadura [H]
p.Kt = 0.5;        % Constante de par [N*m/A]
p.Ke = 0.5;        % Constante de fuerza contraelectromotriz [V*s/rad]

% --- Parametros mecanicos del brazo rigido (1 GDL bajo gravedad) ---
p.m_arm  = 0.8;    % Masa nominal del brazo + carga [kg]
p.L_arm  = 0.50;   % Longitud total del brazo [m]
p.l_arm  = 0.25;   % Distancia al centro de masas (L_arm/2) [m]
p.g_acc  = 9.81;   % Aceleracion de la gravedad [m/s^2]
p.J_mot  = 0.0133; % Inercia equivalente del rotor + reductora [kg*m^2]
p.J_eq   = (1/3) * p.m_arm * p.L_arm^2 + p.J_mot; % Inercia total [kg*m^2]
p.b_visc = 0.15;   % Coeficiente de friccion viscosa [N*m*s/rad]

% --- Actuador y controlador ---
p.Vmax   = 24.0;   % Saturacion de tension [V]
p.N_filt = 20.0;   % Coeficiente de filtro derivativo del PID [rad/s]

% --- Configuracion de simulacion ---
p.Tsim       = 12.0; % Tiempo total de simulacion [s]
p.tau_d_amp  = 0.0;  % Amplitud de perturbacion de par [N*m] (nominal = 0)
p.t_dist_on  = 6.0;  % Inicio de perturbacion [s]
p.t_dist_off = 7.5;  % Fin de perturbacion [s]

% --- Referencia multiescalon [rad]: 0 -> 90 -> 180 -> 45 grados ---
p.step_times = [0.0, 4.0, 8.0];
p.step_vals  = [pi/2, pi, pi/4];
p.theta0     = 0.0;
p.omega0     = 0.0;
p.i0         = 0.0;

% --- Cotas de busqueda para Differential Evolution [Kp, Ki, Kd] ---
p.XVmin = [0.0,   0.0,  0.0];   % Limite inferior de poblacion inicial
p.XVmax = [100.0, 100.0, 15.0]; % Limite superior de poblacion inicial
p.lb    = [0.0,   0.0,  0.0];   % Cota dura inferior
p.ub    = [150.0, 150.0, 25.0]; % Cota dura superior

% --- Escenario de robustez ---
p.m_arm_rob     = 1.2;  % +50% de masa (carga adicional en la punta) [kg]
p.tau_d_amp_rob = 0.6;  % Perturbacion de par externo [N*m]

% --- Nombre del modelo Simulink ---
p.mdl = 'brazo_dc_de';

if push_to_base
    campos = {'Ra', 'La', 'Kt', 'Ke', 'm_arm', 'L_arm', 'l_arm', ...
              'g_acc', 'J_mot', 'J_eq', 'b_visc', 'Vmax', 'N_filt', ...
              'Tsim', 'tau_d_amp'};
    for k = 1:numel(campos)
        assignin('base', campos{k}, p.(campos{k}));
    end
end
end
