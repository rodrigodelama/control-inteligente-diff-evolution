%% exp2_refinamiento_watertank.m
% Etapa 2 (standalone): Diagnostico y eliminacion del chattering de la bomba
% detectado en la Etapa 1 (DE - MULTI con Kd = 7.392 sobre planta de 1er orden).
%
% Compara 5 controladores sin tocar los archivos ni el .slx de Etapa 1:
%   1) MW default PI [1.599, 0.080, 0]
%   2) Lineal justo (pidtune con ancho de banda objetivo wc = 0.4 rad/s)
%   3) Etapa 1 DE-MULTI (chattering de referencia)
%   4) Etapa 2 DE PID + TV (3D, bajo rizado de sensor de 1 cm)
%   5) Etapa 2 DE PI  + TV (2D, Kd = 0, bajo rizado de sensor de 1 cm)
%
% Evalua bajo rizado de 1 cm (ode45) y valida en Simulink watertank_de.slx
% (nominal y robustez ante fuga + valvula +25%, sin guardar cambios en el .slx).

clear; clc; close all;

script_dir = fileparts(mfilename('fullpath'));
if ~isempty(script_dir)
    cd(script_dir);
end

fig_dir = fullfile(pwd, 'figuras');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

p = watertank_params(true);
ripple_amp = 0.01; % 1 cm de rizado sinusoidal a 15 rad/s

% Cargar ganancias de Etapa 1 DE-MULTI si existen
pid_act1 = [17.671, 3.173, 7.392];
mat_act1 = fullfile(pwd, 'resultados_watertank.mat');
if exist(mat_act1, 'file')
    d1 = load(mat_act1, 'gains');
    if isfield(d1, 'gains') && size(d1.gains, 1) >= 5
        pid_act1 = d1.gains(5, :);
        fprintf('Referencia Etapa 1 DE-MULTI cargada: [%.3f, %.3f, %.3f]\n', ...
            pid_act1(1), pid_act1(2), pid_act1(3));
    end
end

% Baseline lineal justo (wc = 0.4 rad/s en H_op = 10 m)
pid_lin_fair = calcular_pi_lineal_justo(p, 10.0, 0.4);
fprintf('Baseline lineal justo (wc=0.4 rad/s): [%.3f, %.3f, 0.000]\n', ...
    pid_lin_fair(1), pid_lin_fair(2));

% =========================================================================
% 1. OPTIMIZACION DE PID+TV (3D) Y PI+TV (2D) CON devec3.m
% =========================================================================
VTR      = 1e-6;
NP       = 30;
itermax  = 30;
F_de     = 0.7;
CR       = 0.8;
strategy = 7;
refresh  = 10;

fprintf('\n=== Optimizando Etapa 2: DE PID + TV (3D, ripple = %.2f m) ===\n', ripple_amp);
cfg_pid = struct('p', p, 'mode', 'PID_TV', 'ripple_amp', ripple_amp, ...
                 'lb', [0, 0, 0], 'ub', [30, 5, 10]);
tracklsq_watertank_exp2('reset');
rng(42);
t0 = tic;
[x_pid, f_pid, nf_pid] = devec3('tracklsq_watertank_exp2', VTR, 3, ...
    [0, 0, 0], [15, 2, 5], cfg_pid, NP, itermax, F_de, CR, strategy, refresh);
h_pid = tracklsq_watertank_exp2('history');
fprintf('-> PID+TV: [%.3f, %.3f, %.3f] | Coste=%.3f | nfe=%d | t=%.1f s\n', ...
    x_pid(1), x_pid(2), x_pid(3), f_pid, nf_pid, toc(t0));

fprintf('\n=== Optimizando Etapa 2: DE PI + TV (2D, Kd=0, ripple = %.2f m) ===\n', ripple_amp);
cfg_pi = struct('p', p, 'mode', 'PI_TV', 'ripple_amp', ripple_amp, ...
                'lb', [0, 0], 'ub', [30, 5]);
tracklsq_watertank_exp2('reset');
rng(42);
t0 = tic;
[x_pi, f_pi, nf_pi] = devec3('tracklsq_watertank_exp2', VTR, 2, ...
    [0, 0], [15, 2], cfg_pi, NP, itermax, F_de, CR, strategy, refresh);
h_pi = tracklsq_watertank_exp2('history');
fprintf('-> PI+TV : [%.3f, %.3f, 0.000] | Coste=%.3f | nfe=%d | t=%.1f s\n', ...
    x_pi(1), x_pi(2), f_pi, nf_pi, toc(t0));

% =========================================================================
% 2. EVALUACION CON RIZADO (ode45)
% =========================================================================
labels = {'MW default PI', 'Lineal justo (wc=0.4)', 'Act 1 DE-MULTI (chatter)', ...
          'Etapa 2 PID + TV', 'Etapa 2 PI + TV'};
pids = [p.pid_mw;
        pid_lin_fair;
        pid_act1;
        x_pid;
        [x_pi(1), x_pi(2), 0.0]];

n_ctrl  = numel(labels);
sim_rip = cell(n_ctrl, 1);
met_rip = cell(n_ctrl, 1);

for k = 1:n_ctrl
    [t, ref, H, u, TV] = sim_watertank_ext(pids(k, :), p, ripple_amp);
    m = calcular_metricas(t, ref, H, u, p.step_times, p.H0, p.step_vals(1));
    m.TV = TV;
    sim_rip{k} = struct('t', t, 'ref', ref, 'H', H, 'u', u, 'TV', TV);
    met_rip{k} = m;
end

% =========================================================================
% 3. EVALUACION EN SIMULINK (NOMINAL + ROBUSTEZ, SIN GUARDAR .slx)
% =========================================================================
p_rob = p;
p_rob.a_tank     = p.a_tank_rob;
p_rob.q_leak_amp = p.q_leak_amp_rob;

sim_nom = cell(n_ctrl, 1); met_nom = cell(n_ctrl, 1);
sim_rob = cell(n_ctrl, 1); met_rob = cell(n_ctrl, 1);
use_slx = exist(fullfile(pwd, [p.mdl '.slx']), 'file') && license('test', 'Simulink');

if use_slx
    fprintf('\n=== Validando en Simulink (%s.slx, sin guardar) ===\n', p.mdl);
    try
        load_system(p.mdl);
        for k = 1:n_ctrl
            [t, ref, H, u, TV] = sim_slx(pids(k, :), p);
            m = calcular_metricas(t, ref, H, u, p.step_times, p.H0, p.step_vals(1));
            m.TV = TV;
            sim_nom{k} = struct('t', t, 'ref', ref, 'H', H, 'u', u, 'TV', TV);
            met_nom{k} = m;

            [tr, refr, Hr, ur, TVr] = sim_slx(pids(k, :), p_rob);
            mr = calcular_metricas(tr, refr, Hr, ur, p_rob.step_times, p_rob.H0, p_rob.step_vals(1));
            mr.TV = TVr;
            sim_rob{k} = struct('t', tr, 'ref', refr, 'H', Hr, 'u', ur, 'TV', TVr);
            met_rob{k} = mr;
        end
        close_system(p.mdl, 0);
    catch ME
        warning('Validacion Simulink omitida (%s); usando ode45 limpio.', ME.message);
        if bdIsLoaded(p.mdl), close_system(p.mdl, 0); end
        use_slx = false;
    end
end

if ~use_slx
    for k = 1:n_ctrl
        [t, ref, H, u, TV] = sim_watertank_ext(pids(k, :), p, 0.0);
        m = calcular_metricas(t, ref, H, u, p.step_times, p.H0, p.step_vals(1)); m.TV = TV;
        sim_nom{k} = struct('t', t, 'ref', ref, 'H', H, 'u', u, 'TV', TV); met_nom{k} = m;

        [tr, refr, Hr, ur, TVr] = sim_watertank_ext(pids(k, :), p_rob, 0.0);
        mr = calcular_metricas(tr, refr, Hr, ur, p_rob.step_times, p_rob.H0, p_rob.step_vals(1)); mr.TV = TVr;
        sim_rob{k} = struct('t', tr, 'ref', refr, 'H', Hr, 'u', ur, 'TV', TVr); met_rob{k} = mr;
    end
end

% =========================================================================
% 4. TABLAS COMPARATIVAS
% =========================================================================
fprintf('\n========================================================================================================\n');
fprintf('  ETAPA 2 - WATERTANK BAJO RIZADO DE SENSOR (1 cm, 15 rad/s) — DIAGNOSTICO DE CHATTERING\n');
fprintf('========================================================================================================\n');
fprintf('%-25s | %6s %6s %6s | %7s %7s %7s %6s %6s %7s\n', ...
    'Controlador', 'Kp', 'Ki', 'Kd', 'IAE', 'E_u', 'TV(V)', 'OS(%)', 'Ts(s)', 'ess(m)');
fprintf('--------------------------------------------------------------------------------------------------------\n');
for k = 1:n_ctrl
    m = met_rip{k};
    fprintf('%-25s | %6.3f %6.3f %6.3f | %7.2f %7.1f %7.1f %6.2f %6.2f %7.4f\n', ...
        labels{k}, pids(k,1), pids(k,2), pids(k,3), m.IAE, m.E_u, m.TV, m.OS_pct, m.Ts, m.ess);
end
fprintf('--------------------------------------------------------------------------------------------------------\n');

fprintf('\n========================================================================================================\n');
fprintf('  ETAPA 2 - NOMINAL Y ROBUSTEZ (fuga=%.1f m^3/s, valvula a=%.2f) [%s]\n', ...
    p_rob.q_leak_amp, p_rob.a_tank, iff_str(use_slx, 'Simulink', 'ode45'));
fprintf('========================================================================================================\n');
fprintf('%-25s | %7s %7s %7s | %7s %7s %7s %7s\n', ...
    'Controlador', 'Nom_IAE', 'Nom_TV', 'Nom_Ts', 'Rob_IAE', 'Rob_Eu', 'Rob_TV', 'Rob_ess');
fprintf('--------------------------------------------------------------------------------------------------------\n');
for k = 1:n_ctrl
    mn = met_nom{k}; mr = met_rob{k};
    fprintf('%-25s | %7.2f %7.1f %7.2f | %7.2f %7.1f %7.1f %7.4f\n', ...
        labels{k}, mn.IAE, mn.TV, mn.Ts, mr.IAE, mr.E_u, mr.TV, mr.ess);
end
fprintf('--------------------------------------------------------------------------------------------------------\n\n');

% =========================================================================
% 5. FIGURAS
% =========================================================================
colores = [0.55 0.55 0.55;  % MW default PI
           0.50 0.25 0.70;  % Lineal justo
           0.85 0.33 0.10;  % Act 1 chatter
           0.00 0.45 0.74;  % Etapa 2 PID+TV
           0.13 0.60 0.25]; % Etapa 2 PI+TV
estilos = {':', '--', '-', '-.', '-'};
anchos  = [1.5, 1.5, 1.4, 1.7, 2.0];

% Figura 1: Eliminacion de chattering con zoom en [75, 115] s
fig1 = figure('Color', 'w', 'Position', [80 80 980 640]);
subplot(2,1,1); hold on; grid on;
plot(sim_rip{1}.t, sim_rip{1}.ref, 'k:', 'LineWidth', 1.6, 'DisplayName', 'Referencia');
for k = 1:n_ctrl
    plot(sim_rip{k}.t, sim_rip{k}.H, estilos{k}, ...
        'Color', colores(k,:), 'LineWidth', anchos(k), 'DisplayName', labels{k});
end
ylabel('Nivel H [m]');
title('Etapa 2 Watertank: seguimiento con rizado de sensor de 1 cm');
legend('Location', 'best');
ylim([0 21]);

ax2 = subplot(2,1,2); hold on; grid on;
for k = 1:n_ctrl
    plot(sim_rip{k}.t, sim_rip{k}.u, estilos{k}, ...
        'Color', colores(k,:), 'LineWidth', anchos(k), ...
        'DisplayName', sprintf('%s (TV=%.0f V)', labels{k}, met_rip{k}.TV));
end
yline(p.Vmax, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlabel('Tiempo [s]');
ylabel('Tension bomba V [V]');
title('Eliminacion del chattering de la bomba (zoom en t \in [75, 115] s)');
ylim([-0.3, p.Vmax + 0.5]);
legend('Location', 'northeast');

% Zoom inset en [75, 115] s
pos = get(ax2, 'Position');
ax_zoom = axes('Position', [pos(1) + 0.43*pos(3), pos(2) + 0.36*pos(4), 0.30*pos(3), 0.42*pos(4)]);
hold(ax_zoom, 'on'); grid(ax_zoom, 'on'); box(ax_zoom, 'on');
for k = [3, 4, 5]
    idx_z = sim_rip{k}.t >= 75 & sim_rip{k}.t <= 115;
    plot(ax_zoom, sim_rip{k}.t(idx_z), sim_rip{k}.u(idx_z), estilos{k}, ...
        'Color', colores(k,:), 'LineWidth', 1.3);
end
xlim(ax_zoom, [75 115]);
title(ax_zoom, 'Zoom 75-115 s', 'FontSize', 8);
set(ax_zoom, 'FontSize', 8);
guardar_figura(fig1, fullfile(fig_dir, 'exp2_01_eliminacion_chattering.png'));

% Figura 2: Robustez refinada
fig2 = figure('Color', 'w', 'Position', [100 100 980 580]);
subplot(2,1,1); hold on; grid on;
patch([p.t_leak_on p.t_leak_off p.t_leak_off p.t_leak_on], ...
      [0 0 21 21], [1 0.92 0.85], 'EdgeColor', 'none', ...
      'DisplayName', sprintf('Fuga q = %.1f m^3/s', p_rob.q_leak_amp));
plot(sim_rob{1}.t, sim_rob{1}.ref, 'k:', 'LineWidth', 1.6, 'DisplayName', 'Referencia');
for k = [2, 3, 5]
    plot(sim_rob{k}.t, sim_rob{k}.H, estilos{k}, ...
        'Color', colores(k,:), 'LineWidth', anchos(k), 'DisplayName', labels{k});
end
ylabel('Nivel H [m]');
title(sprintf('Robustez refinada (%s): fuga y valvula +25%% (a = %.2f)', ...
    iff_str(use_slx, 'Simulink', 'ode45'), p_rob.a_tank));
legend('Location', 'best');
ylim([0 21]);

subplot(2,1,2); hold on; grid on;
patch([p.t_leak_on p.t_leak_off p.t_leak_off p.t_leak_on], ...
      [-0.3 -0.3 p.Vmax+0.5 p.Vmax+0.5], [1 0.92 0.85], 'EdgeColor', 'none', 'HandleVisibility', 'off');
for k = [2, 3, 5]
    plot(sim_rob{k}.t, sim_rob{k}.u, estilos{k}, ...
        'Color', colores(k,:), 'LineWidth', anchos(k), 'DisplayName', labels{k});
end
yline(p.Vmax, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlabel('Tiempo [s]');
ylabel('Tension bomba V [V]');
ylim([-0.3, p.Vmax + 0.5]);
legend('Location', 'best');
guardar_figura(fig2, fullfile(fig_dir, 'exp2_02_robustez_refinada.png'));

% =========================================================================
% 6. GUARDAR RESULTADOS
% =========================================================================
save(fullfile(pwd, 'resultados_exp2_watertank.mat'), ...
    'p', 'p_rob', 'ripple_amp', 'labels', 'pids', 'f_pid', 'f_pi', 'h_pid', 'h_pi', ...
    'sim_rip', 'met_rip', 'sim_nom', 'met_nom', 'sim_rob', 'met_rob', 'use_slx');
fprintf('Resultados guardados en resultados_exp2_watertank.mat\n');

% --- Funciones locales ---
function pid_lin = calcular_pi_lineal_justo(ps, H_op, wc)
try
    G_lin = tf(ps.b_tank / ps.A_tank, ...
               [1, ps.a_tank / (2 * ps.A_tank * sqrt(H_op))]);
    C_pi = pidtune(G_lin, 'PI', wc);
    pid_lin = [C_pi.Kp, C_pi.Ki, 0.0];
catch
    pid_lin = [1.60, 0.20, 0.0];
end
end

function [t, ref, H, u, TV] = sim_slx(pid, ps)
campos = {'A_tank', 'b_tank', 'a_tank', 'H0', 'H_max', 'Vmax', 'N_filt', 'Tsim', 'q_leak_amp'};
for i = 1:numel(campos)
    assignin('base', campos{i}, ps.(campos{i}));
end
set_param([ps.mdl '/Controller'], 'P', num2str(pid(1), 10));
set_param([ps.mdl '/Controller'], 'I', num2str(pid(2), 10));
set_param([ps.mdl '/Controller'], 'D', num2str(pid(3), 10));
out = sim(ps.mdl, 'StopTime', num2str(ps.Tsim), 'ReturnWorkspaceOutputs', 'on');
s = out.get('simout');
t = s.time(:);
vs = s.signals.values;
ref = vs(:, 1);
H = vs(:, 2);
u = vs(:, 3);
t_u = (0:0.05:ps.Tsim)';
u_g = interp1(t, u, t_u, 'linear', 'extrap');
TV = sum(abs(diff(u_g)));
end

function s = iff_str(cond, a, b)
if cond, s = a; else, s = b; end
end

function guardar_figura(fig_handle, filepath)
try
    exportgraphics(fig_handle, filepath, 'Resolution', 150);
catch
    saveas(fig_handle, filepath);
end
end
