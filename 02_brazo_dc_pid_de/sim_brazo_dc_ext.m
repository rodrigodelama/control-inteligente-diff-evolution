function [t, ref, theta, u, TV] = sim_brazo_dc_ext(x, p, mode)
% SIM_BRAZO_DC_EXT Simulador ode45 extendido para el brazo robotico de 1 GDL
% con motor DC bajo gravedad. Permite probar distintas estructuras de control
% sin modificar los scripts ni el modelo .slx de la Etapa 1.
%
% Uso:
%   [t, ref, theta, u, TV] = sim_brazo_dc_ext(x, p, mode)
%
% Modos soportados (mode):
%   'PID'     -> x = [Kp, Ki, Kd]         (usa p.N_filt, k_ff = 0)
%   'PID_N'   -> x = [Kp, Ki, Kd, N]      (k_ff = 0)
%   'PID_GFF' -> x = [Kp, Ki, Kd, k_ff]   (usa p.N_filt, feedforward k_ff*sin(theta))
%
% Salida adicional:
%   TV - Variacion total de u(t) evaluada sobre malla uniforme (0:0.02:Tsim)

if nargin < 2 || isempty(p)
    p = brazo_dc_params();
end
if nargin < 3 || isempty(mode)
    mode = 'PID';
end

Kp = x(1);
Ki = x(2);
Kd = x(3);

switch upper(char(mode))
    case 'PID'
        N_filt = p.N_filt;
        k_ff   = 0.0;
    case 'PID_N'
        N_filt = x(4);
        k_ff   = 0.0;
    case 'PID_GFF'
        N_filt = p.N_filt;
        k_ff   = x(4);
    otherwise
        error('sim_brazo_dc_ext: modo desconocido "%s".', char(mode));
end

x0 = [p.theta0; p.omega0; p.i0; 0.0; 0.0];
opts = odeset('RelTol', 1e-3, 'AbsTol', 1e-5, 'MaxStep', 0.04);

[t, X] = ode45(@(ti, xi) rhs(ti, xi, Kp, Ki, Kd, N_filt, k_ff, p), ...
               [0 p.Tsim], x0, opts);

theta = X(:, 1);
x_i   = X(:, 4);
x_d   = X(:, 5);

n = numel(t);
ref = zeros(n, 1);
u   = zeros(n, 1);
for k = 1:n
    ref(k) = get_ref(t(k), p);
    e = ref(k) - theta(k);
    u_raw = Kp * e + Ki * x_i(k) + Kd * N_filt * (e - x_d(k)) + k_ff * sin(theta(k));
    u(k) = min(max(u_raw, -p.Vmax), p.Vmax);
end

% Variacion total en malla temporal uniforme (independiente del paso variable)
if n >= 2 && t(end) >= 0.99 * p.Tsim && all(isfinite(u))
    t_u = (0:0.02:p.Tsim)';
    u_grid = interp1(t, u, t_u, 'linear', 'extrap');
    TV = sum(abs(diff(u_grid)));
else
    TV = 1e9;
end
end

function dx = rhs(t, x, Kp, Ki, Kd, N_filt, k_ff, p)
theta = x(1);
omega = x(2);
i_arm = x(3);
x_i   = x(4);
x_d   = x(5);

ref   = get_ref(t, p);
tau_d = get_dist(t, p);

e = ref - theta;
d_term = Kd * N_filt * (e - x_d);
u_raw = Kp * e + Ki * x_i + d_term + k_ff * sin(theta);
u = min(max(u_raw, -p.Vmax), p.Vmax);

% Anti-windup clamping
if (u_raw ~= u) && (e * (u_raw - u) > 0)
    dx_i = 0.0;
else
    dx_i = e;
end
dx_d = N_filt * (e - x_d);

% Dinamica electrica y mecanica no lineal
di     = (u - p.Ra * i_arm - p.Ke * omega) / p.La;
domega = (p.Kt * i_arm - p.b_visc * omega ...
         - p.m_arm * p.g_acc * p.l_arm * sin(theta) - tau_d) / p.J_eq;
dtheta = omega;

dx = [dtheta; domega; di; dx_i; dx_d];
end

function r = get_ref(t, p)
r = 0.0;
for k = 1:numel(p.step_times)
    if t >= p.step_times(k)
        r = p.step_vals(k);
    end
end
end

function td = get_dist(t, p)
if t >= p.t_dist_on && t < p.t_dist_off
    td = p.tau_d_amp;
else
    td = 0.0;
end
end
