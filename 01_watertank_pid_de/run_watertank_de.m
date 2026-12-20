%% run_watertank_de.m
% Proyecto de Respaldo (Control Inteligente - Master en Robotica y Automatizacion)
% Sintonizacion optima de un controlador PID para el sistema no lineal
% Water-Tank System (MathWorks) mediante Differential Evolution (devec3.m).
%
% Compara:
%   1) PI por defecto de MathWorks [1.599340, 0.079967, 0]
%   2) PI/PID linealizado en H_op = 10 m (pidtune si disponible o respaldo)
%   3) PID optimizado con DE - coste IAE
%   4) PID optimizado con DE - coste ITAE (relativo por tramo)
%   5) PID optimizado con DE - coste MULTI (IAE + esfuerzo u^2 + sobreoscilacion)
%
% Evalua tambien robustez ante fuga externa y valvula de salida +25%.

clear; clc; close all;

script_dir = fileparts(mfilename('fullpath'));
if ~isempty(script_dir)
    cd(script_dir);
end

% =========================================================================
% CONFIGURACION GENERAL
% =========================================================================
use_simulink = true; % true: usa watertank_de.slx | false: usa ode45 en MATLAB puro
rng(42);

fig_dir = fullfile(pwd, 'figuras');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

p = watertank_params(true);

% Hiperparametros de Differential Evolution (devec3.m del profesor)
VTR      = 1e-6;
D        = 3;
XVmin    = p.XVmin;
XVmax    = p.XVmax;
NP       = 30;
itermax  = 25;
F_de     = 0.7;
CR       = 0.8;
strategy = 7; % DE/rand/1/bin
refresh  = 5;

% =========================================================================
% 1. PREPARACION DEL MODELO SIMULINK Y VALIDACION SIMULINK vs ODE45
% =========================================================================
if use_simulink
    fprintf('=== Creando/cargando modelo Simulink "%s" ===\n', p.mdl);
    crear_modelo_watertank(p, false);
    load_system(p.mdl);

    [t_slx, ~, H_slx, ~] = simular_escenario(p.pid_mw, p, true);
    [t_ode, ~, H_ode, ~] = simular_escenario(p.pid_mw, p, false);
    H_ode_interp = interp1(t_ode, H_ode, t_slx, 'linear', 'extrap');
    max_diff_m = max(abs(H_slx - H_ode_interp));
    fprintf('Validacion Simulink vs ode45 (PI MathWorks): dif max = %.5f m\n\n', max_diff_m);
    if ~isfinite(max_diff_m) || max_diff_m > 0.1
        warning('Diferencia apreciable entre Simulink y ode45: %.4f m', max_diff_m);
    end
end

% =========================================================================
% 2. CONTROLADORES BASE (MATHWORKS DEFAULT Y LINEALIZADO EN H_op = 10 m)
% =========================================================================
fprintf('=== Calculando PID linealizado base en H_op = 10 m ===\n');
pid_lin = calcular_pid_lineal(p, 10.0);
fprintf('PI MathWorks default: Kp = %.4f, Ki = %.4f, Kd = %.4f\n', ...
    p.pid_mw(1), p.pid_mw(2), p.pid_mw(3));
fprintf('PI/PID Lineal base:   Kp = %.4f, Ki = %.4f, Kd = %.4f\n\n', ...
    pid_lin(1), pid_lin(2), pid_lin(3));

% =========================================================================
% 3. OPTIMIZACION CON DIFFERENTIAL EVOLUTION (3 FUNCIONES DE COSTE)
% =========================================================================
cost_types = {'IAE', 'ITAE', 'MULTI'};
n_costs = numel(cost_types);

labels = {'MW default PI', 'Lineal base', 'DE - IAE', 'DE - ITAE', 'DE - MULTI'};
gains = zeros(n_costs + 2, 3);
gains(1, :) = p.pid_mw;
gains(2, :) = pid_lin;

hist_all  = cell(n_costs, 1);
best_vals = zeros(n_costs, 1);
nfevals   = zeros(n_costs, 1);

for c = 1:n_costs
    ctype = cost_types{c};
    fprintf('=== Optimizando con DE (coste: %s) ===\n', ctype);

    cfg = struct();
    cfg.p            = p;
    cfg.cost_type    = ctype;
    cfg.use_simulink = use_simulink;
    cfg.lb           = p.lb;
    cfg.ub           = p.ub;

    tracklsq_watertank('reset');
    rng(42);

    t_start = tic;
    [x_opt, f_opt, nf] = devec3('tracklsq_watertank', VTR, D, XVmin, XVmax, ...
                                cfg, NP, itermax, F_de, CR, strategy, refresh);
    elapsed = toc(t_start);

    gains(c + 2, :) = x_opt;
    best_vals(c)    = f_opt;
    nfevals(c)      = nf;
    hist_all{c}     = tracklsq_watertank('history');

    fprintf('Resultado %s -> Kp=%.4f, Ki=%.4f, Kd=%.4f | Coste=%.4f | nfeval=%d | t=%.1f s\n\n', ...
        ctype, x_opt(1), x_opt(2), x_opt(3), f_opt, nf, elapsed);
end

% =========================================================================
% 4. EVALUACION NOMINAL Y DE ROBUSTEZ (FUGA + VALVULA +25%)
% =========================================================================
n_ctrl = numel(labels);
sim_nom = cell(n_ctrl, 1);
met_nom = cell(n_ctrl, 1);
for k = 1:n_ctrl
    [t, ref, H, u] = simular_escenario(gains(k, :), p, use_simulink);
    sim_nom{k} = struct('t', t, 'ref', ref, 'H', H, 'u', u);
    met_nom{k} = calcular_metricas(t, ref, H, u, p.step_times, p.H0, p.step_vals(1));
end

p_rob = p;
p_rob.a_tank     = p.a_tank_rob;
p_rob.q_leak_amp = p.q_leak_amp_rob;

sim_rob = cell(n_ctrl, 1);
met_rob = cell(n_ctrl, 1);
for k = 1:n_ctrl
    [t, ref, H, u] = simular_escenario(gains(k, :), p_rob, use_simulink);
    sim_rob{k} = struct('t', t, 'ref', ref, 'H', H, 'u', u);
    met_rob{k} = calcular_metricas(t, ref, H, u, p_rob.step_times, p_rob.H0, p_rob.step_vals(1));
end

% Restaurar parametros nominales y dejar mejor DE-MULTI cargado en Simulink
if use_simulink
    cargar_en_base(p);
    pid_best = gains(5, :);
    set_param([p.mdl '/Controller'], 'P', num2str(pid_best(1), 10));
    set_param([p.mdl '/Controller'], 'I', num2str(pid_best(2), 10));
    set_param([p.mdl '/Controller'], 'D', num2str(pid_best(3), 10));
    save_system(p.mdl);
end

% =========================================================================
% 5. TABLAS COMPARATIVAS POR CONSOLA
% =========================================================================
fprintf('====================================================================================================\n');
fprintf('  COMPARATIVA NOMINAL - WATER-TANK SYSTEM (1 -> 10 -> 18 -> 5 m)\n');
fprintf('====================================================================================================\n');
fprintf('%-15s | %7s %7s %7s | %8s %9s %8s %7s %7s %7s\n', ...
    'Controlador', 'Kp', 'Ki', 'Kd', 'IAE', 'ITAE', 'E_u', 'OS(%)', 'Ts(s)', 'ess(m)');
fprintf('----------------------------------------------------------------------------------------------------\n');
for k = 1:n_ctrl
    m = met_nom{k};
    fprintf('%-15s | %7.3f %7.3f %7.3f | %8.2f %9.1f %8.1f %7.2f %7.2f %7.4f\n', ...
        labels{k}, gains(k,1), gains(k,2), gains(k,3), ...
        m.IAE, m.ITAE, m.E_u, m.OS_pct, m.Ts, m.ess);
end
fprintf('----------------------------------------------------------------------------------------------------\n\n');

fprintf('====================================================================================================\n');
fprintf('  COMPARATIVA DE ROBUSTEZ (a = %.2f [+25%%], fuga q = %.1f m^3/s en [90, 110] s)\n', ...
    p_rob.a_tank, p_rob.q_leak_amp);
fprintf('====================================================================================================\n');
fprintf('%-15s | %8s %9s %8s %7s %7s %7s\n', ...
    'Controlador', 'IAE', 'ITAE', 'E_u', 'OS(%)', 'Ts(s)', 'ess(m)');
fprintf('----------------------------------------------------------------------------------------------------\n');
for k = 1:n_ctrl
    m = met_rob{k};
    fprintf('%-15s | %8.2f %9.1f %8.1f %7.2f %7.2f %7.4f\n', ...
        labels{k}, m.IAE, m.ITAE, m.E_u, m.OS_pct, m.Ts, m.ess);
end
fprintf('----------------------------------------------------------------------------------------------------\n\n');

% =========================================================================
% 6. GENERACION DE FIGURAS
% =========================================================================
colores = [0.55 0.55 0.55;  % MW default PI (gris)
           0.50 0.25 0.70;  % Lineal base (morado)
           0.00 0.45 0.74;  % DE - IAE (azul)
           0.85 0.33 0.10;  % DE - ITAE (naranja)
           0.13 0.60 0.25]; % DE - MULTI (verde)
estilos = {':', '--', '-', '-.', '-'};
anchos  = [1.6, 1.5, 1.4, 1.4, 2.0];

% --- Figura 1: Respuesta nominal ---
fig1 = figure('Color', 'w', 'Position', [80 80 960 620]);
subplot(2,1,1); hold on; grid on;
plot(sim_nom{1}.t, sim_nom{1}.ref, 'k:', 'LineWidth', 1.6, 'DisplayName', 'Referencia');
for k = 1:n_ctrl
    plot(sim_nom{k}.t, sim_nom{k}.H, estilos{k}, ...
        'Color', colores(k,:), 'LineWidth', anchos(k), 'DisplayName', labels{k});
end
ylabel('Nivel H [m]');
title('Respuesta nominal del tanque no lineal (1 \rightarrow 10 \rightarrow 18 \rightarrow 5 m)');
legend('Location', 'best');
ylim([0 21]);

subplot(2,1,2); hold on; grid on;
for k = 1:n_ctrl
    plot(sim_nom{k}.t, sim_nom{k}.u, estilos{k}, ...
        'Color', colores(k,:), 'LineWidth', anchos(k), 'DisplayName', labels{k});
end
yline(p.Vmax, 'r--', 'LineWidth', 1.0, 'DisplayName', 'Saturacion V_{max}');
xlabel('Tiempo [s]');
ylabel('Tension bomba V [V]');
title('Esfuerzo de control con saturacion [0, 5] V');
ylim([-0.3, p.Vmax + 0.5]);
legend('Location', 'best');
guardar_figura(fig1, fullfile(fig_dir, '01_respuesta_nominal.png'));

% --- Figura 2: Convergencia de DE por generacion ---
fig2 = figure('Color', 'w', 'Position', [100 100 960 360]);
for c = 1:n_costs
    subplot(1, n_costs, c); hold on; grid on;
    h = hist_all{c};
    n_gen = floor(numel(h.best_cost) / NP);
    if n_gen >= 1
        gens = 0:(n_gen - 1);
        bc_gen = h.best_cost((1:n_gen) * NP);
        plot(gens, bc_gen, '-o', 'Color', colores(c+2,:), ...
            'LineWidth', 1.8, 'MarkerSize', 4, 'MarkerFaceColor', colores(c+2,:));
    else
        plot(1:numel(h.best_cost), h.best_cost, '-', 'Color', colores(c+2,:), 'LineWidth', 1.8);
    end
    xlabel('Generacion');
    ylabel('Mejor coste');
    title(sprintf('Convergencia DE (%s)', cost_types{c}));
end
guardar_figura(fig2, fullfile(fig_dir, '02_convergencia_de.png'));

% --- Figura 3: Robustez ante fuga y valvula +25% ---
fig3 = figure('Color', 'w', 'Position', [120 120 960 560]);
subplot(2,1,1); hold on; grid on;
patch([p.t_leak_on p.t_leak_off p.t_leak_off p.t_leak_on], ...
      [0 0 21 21], [1 0.92 0.85], 'EdgeColor', 'none', ...
      'DisplayName', sprintf('Fuga q = %.1f m^3/s', p_rob.q_leak_amp));
plot(sim_rob{1}.t, sim_rob{1}.ref, 'k:', 'LineWidth', 1.6, 'DisplayName', 'Referencia');
plot(sim_rob{1}.t, sim_rob{1}.H, ':', 'Color', colores(1,:), 'LineWidth', 1.7, 'DisplayName', 'MW default PI (robusto)');
plot(sim_rob{2}.t, sim_rob{2}.H, '--', 'Color', colores(2,:), 'LineWidth', 1.6, 'DisplayName', 'Lineal base (robusto)');
plot(sim_rob{5}.t, sim_rob{5}.H, '-', 'Color', colores(5,:), 'LineWidth', 2.0, 'DisplayName', 'DE - MULTI (robusto)');
ylabel('Nivel H [m]');
title(sprintf('Robustez ante fuga y valvula de salida +25%% (a = %.2f)', p_rob.a_tank));
legend('Location', 'best');
ylim([0 21]);

subplot(2,1,2); hold on; grid on;
patch([p.t_leak_on p.t_leak_off p.t_leak_off p.t_leak_on], ...
      [-0.3 -0.3 p.Vmax+0.5 p.Vmax+0.5], [1 0.92 0.85], 'EdgeColor', 'none', 'HandleVisibility', 'off');
plot(sim_rob{1}.t, sim_rob{1}.u, ':', 'Color', colores(1,:), 'LineWidth', 1.7, 'DisplayName', 'MW default PI (robusto)');
plot(sim_rob{2}.t, sim_rob{2}.u, '--', 'Color', colores(2,:), 'LineWidth', 1.6, 'DisplayName', 'Lineal base (robusto)');
plot(sim_rob{5}.t, sim_rob{5}.u, '-', 'Color', colores(5,:), 'LineWidth', 2.0, 'DisplayName', 'DE - MULTI (robusto)');
yline(p.Vmax, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlabel('Tiempo [s]');
ylabel('Tension bomba V [V]');
ylim([-0.3, p.Vmax + 0.5]);
legend('Location', 'best');
guardar_figura(fig3, fullfile(fig_dir, '03_robustez_fuga.png'));

% =========================================================================
% 7. GUARDAR RESULTADOS
% =========================================================================
save(fullfile(pwd, 'resultados_watertank.mat'), ...
    'p', 'p_rob', 'labels', 'cost_types', 'gains', 'best_vals', 'nfevals', ...
    'hist_all', 'sim_nom', 'met_nom', 'sim_rob', 'met_rob', 'use_simulink');
fprintf('Resultados guardados en resultados_watertank.mat y figuras en %s\n', fig_dir);

% =========================================================================
% FUNCIONES LOCALES
% =========================================================================
function cargar_en_base(ps)
campos = {'A_tank', 'b_tank', 'a_tank', 'H0', 'H_max', ...
          'Vmax', 'N_filt', 'Tsim', 'q_leak_amp'};
for i = 1:numel(campos)
    assignin('base', campos{i}, ps.(campos{i}));
end
end

function [t, ref, H, u] = simular_escenario(pid, ps, usar_slx)
if usar_slx
    cargar_en_base(ps);
    set_param([ps.mdl '/Controller'], 'P', num2str(pid(1), 10));
    set_param([ps.mdl '/Controller'], 'I', num2str(pid(2), 10));
    set_param([ps.mdl '/Controller'], 'D', num2str(pid(3), 10));
    out = sim(ps.mdl, 'StopTime', num2str(ps.Tsim), 'ReturnWorkspaceOutputs', 'on');
    s = out.get('simout');
    t = s.time(:);
    vals = s.signals.values;
    ref = vals(:, 1);
    H = vals(:, 2);
    u = vals(:, 3);
else
    [t, ref, H, u] = sim_watertank_ode(pid, ps);
end
end

function pid_lin = calcular_pid_lineal(ps, H_op)
% Linealizacion en torno a H_op:
% G_lin(s) = (b / A) / (s + a / (2 * A * sqrt(H_op)))
try
    G_lin = tf(ps.b_tank / ps.A_tank, ...
               [1, ps.a_tank / (2 * ps.A_tank * sqrt(H_op))]);
    C_pi = pidtune(G_lin, 'PI');
    pid_lin = [C_pi.Kp, C_pi.Ki, 0.0];
    fprintf('Baseline obtenido con Control System Toolbox (pidtune).\n');
catch
    % Respaldo analitico (asignacion de polos de primer/segundo orden)
    pid_lin = [2.0, 0.20, 0.0];
    fprintf('pidtune no disponible; usando baseline analitico de respaldo.\n');
end
end

function guardar_figura(fig_handle, filepath)
try
    exportgraphics(fig_handle, filepath, 'Resolution', 150);
catch
    saveas(fig_handle, filepath);
end
end
