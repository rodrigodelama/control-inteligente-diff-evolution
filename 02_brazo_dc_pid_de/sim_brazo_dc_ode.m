function [t, ref, theta, u, omega, i_arm] = sim_brazo_dc_ode(pid, p)
% SIM_BRAZO_DC_ODE Simulacion equivalente en MATLAB puro (ode45) del modelo
% Simulink brazo_dc_de.slx: motor DC + brazo de 1 GDL bajo gravedad con PID
% paralelo filtrado, saturacion [-Vmax, Vmax] y anti-windup por clamping.
%
% Estados: x = [theta; omega; i_arm; x_i; x_d]

if nargin < 2 || isempty(p)
    p = brazo_dc_params();
end

Kp = pid(1);
Ki = pid(2);
Kd = pid(3);

x0 = [p.theta0; p.omega0; p.i0; 0.0; 0.0];
opts = odeset('RelTol', 1e-4, 'AbsTol', 1e-6, 'MaxStep', 0.02);

[t, x] = ode45(@(ti, xi) rhs(ti, xi, Kp, Ki, Kd, p), [0 p.Tsim], x0, opts);

theta = x(:, 1);
omega = x(:, 2);
i_arm = x(:, 3);
x_i   = x(:, 4);
x_d   = x(:, 5);

n = numel(t);
ref = zeros(n, 1);
u   = zeros(n, 1);
for k = 1:n
    ref(k) = get_ref(t(k), p);
    e = ref(k) - theta(k);
    u_raw = Kp * e + Ki * x_i(k) + Kd * p.N_filt * (e - x_d(k));
    u(k) = min(max(u_raw, -p.Vmax), p.Vmax);
end
end

function dx = rhs(t, x, Kp, Ki, Kd, p)
theta = x(1);
omega = x(2);
i_arm = x(3);
x_i   = x(4);
x_d   = x(5);

ref   = get_ref(t, p);
tau_d = get_dist(t, p);

e = ref - theta;
d_term = Kd * p.N_filt * (e - x_d);
u_raw = Kp * e + Ki * x_i + d_term;
u = min(max(u_raw, -p.Vmax), p.Vmax);

% Anti-windup clamping equivalente al bloque PID Controller de Simulink
if (u_raw ~= u) && (e * (u_raw - u) > 0)
    dx_i = 0.0;
else
    dx_i = e;
end
dx_d = p.N_filt * (e - x_d);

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
