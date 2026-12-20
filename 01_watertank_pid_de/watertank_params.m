function p = watertank_params(push_to_base)
% WATERTANK_PARAMS Parametros oficiales del modelo no lineal Water-Tank
% System de MathWorks y configuracion del experimento con DE.
%
% Uso:
%   p = watertank_params();      % Devuelve estructura de parametros
%   p = watertank_params(true);  % Ademas carga variables en el workspace base
%
% Modelo no lineal:
%   A * dH/dt = b*V - a*sqrt(H) - q_leak
%   Actuador:   0 <= V <= Vmax

if nargin < 1
    push_to_base = false;
end

% --- Parametros fisicos oficiales de MathWorks (watertank) ---
p.A_tank = 20.0;   % Area transversal del tanque [m^2]
p.b_tank = 5.0;    % Constante de caudal de entrada (bomba) [m^3/(s*V)]
p.a_tank = 2.0;    % Constante de caudal de salida [m^2.5/s]
p.H0     = 1.0;    % Altura inicial del agua [m]
p.H_max  = 30.0;   % Limite fisico superior de altura del tanque [m]

% --- Actuador y controlador ---
p.Vmax   = 5.0;    % Tension maxima de la bomba [V]
p.N_filt = 10.0;   % Coeficiente de filtro derivativo del PID [rad/s]

% --- Ganancias por defecto del PI de MathWorks ---
p.pid_mw = [1.599340, 0.079967, 0.0];

% --- Configuracion de simulacion ---
p.Tsim       = 180.0; % Tiempo total de simulacion [s]
p.q_leak_amp = 0.0;   % Caudal de fuga [m^3/s] (nominal = 0)
p.t_leak_on  = 90.0;  % Inicio de fuga [s]
p.t_leak_off = 110.0; % Fin de fuga [s]

% --- Referencia multiescalon [m]: 1 -> 10 -> 18 -> 5 m ---
p.step_times = [0.0, 60.0, 120.0];
p.step_vals  = [10.0, 18.0, 5.0];

% --- Cotas de busqueda para Differential Evolution [Kp, Ki, Kd] ---
p.XVmin = [0.0,  0.0, 0.0];   % Limite inferior poblacion inicial
p.XVmax = [15.0, 2.0, 5.0];   % Limite superior poblacion inicial
p.lb    = [0.0,  0.0, 0.0];   % Cota dura inferior
p.ub    = [30.0, 5.0, 10.0];  % Cota dura superior

% --- Escenario de robustez ---
p.a_tank_rob     = 2.5;  % Valvula de salida +25% mas abierta
p.q_leak_amp_rob = 2.0;  % Fuga externa en t in [90, 110] s

% --- Nombre del modelo Simulink ---
p.mdl = 'watertank_de';

if push_to_base
    campos = {'A_tank', 'b_tank', 'a_tank', 'H0', 'H_max', ...
              'Vmax', 'N_filt', 'Tsim', 'q_leak_amp'};
    for k = 1:numel(campos)
        assignin('base', campos{k}, p.(campos{k}));
    end
end
end
