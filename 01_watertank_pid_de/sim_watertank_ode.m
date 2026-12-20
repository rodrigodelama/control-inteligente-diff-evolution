function [t, ref, H, u] = sim_watertank_ode(pid, p)
% SIM_WATERTANK_ODE Simulacion equivalente en MATLAB puro (ode45) del
% modelo Simulink watertank_de.slx con PID paralelo filtrado, saturacion
% de bomba [0, Vmax] y anti-windup por clamping.
%
% Estados: x = [H; x_i; x_d]

if nargin < 2 || isempty(p)
    p = watertank_params();
end

Kp = pid(1);
Ki = pid(2);
Kd = pid(3);

x0 = [p.H0; 0.0; 0.0];
opts = odeset('RelTol', 1e-4, 'AbsTol', 1e-6, 'MaxStep', 0.2);

[t, x] = ode45(@(ti, xi) rhs(ti, xi, Kp, Ki, Kd, p), [0 p.Tsim], x0, opts);

H   = min(max(x(:, 1), 0.0), p.H_max);
x_i = x(:, 2);
x_d = x(:, 3);

n = numel(t);
ref = zeros(n, 1);
u   = zeros(n, 1);
for k = 1:n
    ref(k) = get_ref(t(k), p);
    e = ref(k) - H(k);
    u_raw = Kp * e + Ki * x_i(k) + Kd * p.N_filt * (e - x_d(k));
    u(k) = min(max(u_raw, 0.0), p.Vmax);
end
end

function dx = rhs(t, x, Kp, Ki, Kd, p)
H   = x(1);
x_i = x(2);
x_d = x(3);

H_eff  = min(max(H, 0.0), p.H_max);
ref    = get_ref(t, p);
q_leak = get_leak(t, p);

e = ref - H_eff;
d_term = Kd * p.N_filt * (e - x_d);
u_raw = Kp * e + Ki * x_i + d_term;
u = min(max(u_raw, 0.0), p.Vmax);

% Anti-windup clamping equivalente al bloque PID Controller
if (u_raw ~= u) && (e * (u_raw - u) > 0)
    dx_i = 0.0;
else
    dx_i = e;
end
dx_d = p.N_filt * (e - x_d);

% Ecuacion diferencial no lineal del tanque: A*dH/dt = b*V - a*sqrt(H) - q_leak
dH = (p.b_tank * u - p.a_tank * sqrt(H_eff) - q_leak) / p.A_tank;

% Limite fisico del integrador [0, H_max]
if (H <= 0.0 && dH < 0.0) || (H >= p.H_max && dH > 0.0)
    dH = 0.0;
end

dx = [dH; dx_i; dx_d];
end

function r = get_ref(t, p)
r = p.H0;
for k = 1:numel(p.step_times)
    if t >= p.step_times(k)
        r = p.step_vals(k);
    end
end
end

function q = get_leak(t, p)
if t >= p.t_leak_on && t < p.t_leak_off
    q = p.q_leak_amp;
else
    q = 0.0;
end
end
