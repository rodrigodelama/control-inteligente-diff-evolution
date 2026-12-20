function [t, ref, H, u, TV] = sim_watertank_ext(pid, p, ripple_amp)
% SIM_WATERTANK_EXT Simulador ode45 extendido para el tanque no lineal con
% soporte opcional de ruido/rizado en el sensor de nivel y calculo de la
% variacion total TV(u) sobre malla uniforme.
%
% Uso:
%   [t, ref, H, u, TV] = sim_watertank_ext(pid, p, ripple_amp)
%
%   ripple_amp - Amplitud del rizado sinusoidal [m] (por defecto 0.0)
%   TV         - sum(abs(diff(u))) evaluado en (0:0.05:p.Tsim)

if nargin < 2 || isempty(p)
    p = watertank_params();
end
if nargin < 3 || isempty(ripple_amp)
    ripple_amp = 0.0;
end

Kp = pid(1);
Ki = pid(2);
Kd = pid(3);

x0 = [p.H0; 0.0; 0.0];
if ripple_amp > 0
    opts = odeset('RelTol', 1e-3, 'AbsTol', 1e-5, 'MaxStep', 0.05);
else
    opts = odeset('RelTol', 1e-3, 'AbsTol', 1e-5, 'MaxStep', 0.25);
end

[t, X] = ode45(@(ti, xi) rhs(ti, xi, Kp, Ki, Kd, p, ripple_amp), ...
               [0 p.Tsim], x0, opts);

H   = min(max(X(:, 1), 0.0), p.H_max);
x_i = X(:, 2);
x_d = X(:, 3);

n = numel(t);
ref = zeros(n, 1);
u   = zeros(n, 1);
for k = 1:n
    ref(k) = get_ref(t(k), p);
    h_meas = H(k) + ripple_amp * sin(15.0 * t(k));
    e = ref(k) - h_meas;
    u_raw = Kp * e + Ki * x_i(k) + Kd * p.N_filt * (e - x_d(k));
    u(k) = min(max(u_raw, 0.0), p.Vmax);
end

% Variacion total en malla uniforme (independiente del paso variable)
if n >= 2 && t(end) >= 0.99 * p.Tsim && all(isfinite(u))
    t_u = (0:0.05:p.Tsim)';
    u_grid = interp1(t, u, t_u, 'linear', 'extrap');
    TV = sum(abs(diff(u_grid)));
else
    TV = 1e9;
end
end

function dx = rhs(t, x, Kp, Ki, Kd, p, ripple_amp)
H   = x(1);
x_i = x(2);
x_d = x(3);

H_eff  = min(max(H, 0.0), p.H_max);
ref    = get_ref(t, p);
q_leak = get_leak(t, p);

h_meas = H_eff + ripple_amp * sin(15.0 * t);
e = ref - h_meas;
d_term = Kd * p.N_filt * (e - x_d);
u_raw = Kp * e + Ki * x_i + d_term;
u = min(max(u_raw, 0.0), p.Vmax);

% Anti-windup clamping
if (u_raw ~= u) && (e * (u_raw - u) > 0)
    dx_i = 0.0;
else
    dx_i = e;
end
dx_d = p.N_filt * (e - x_d);

% Dinamica no lineal del tanque: A*dH/dt = b*V - a*sqrt(H) - q_leak
dH = (p.b_tank * u - p.a_tank * sqrt(H_eff) - q_leak) / p.A_tank;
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
