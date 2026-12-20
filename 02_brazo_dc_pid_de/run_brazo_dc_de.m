%% run_brazo_dc_de.m
% Proyecto Principal (Control Inteligente - Master en Robotica y Automatizacion)
% Sintonizacion optima de un controlador PID para un brazo robotico de 1 GDL
% accionado por motor DC bajo gravedad mediante Differential Evolution (devec3.m).
%
% Compara:
%   1) PID linealizado en theta0 = 0 (pidtune si disponible o respaldo analitico)
%   2) PID optimizado con DE - coste IAE
%   3) PID optimizado con DE - coste ITAE (relativo por tramo)
%   4) PID optimizado con DE - coste MULTI (IAE + esfuerzo u^2 + sobreoscilacion)
%
% Evalua tambien robustez ante +50% de masa en la punta y perturbacion de par.

clear; clc; close all;

% Asegurar ruta actual en el directorio del script
script_dir = fileparts(mfilename('fullpath'));
if ~isempty(script_dir)
    cd(script_dir);
end

% =========================================================================
% CONFIGURACION GENERAL
% =========================================================================
use_simulink = true; % true: usa brazo_dc_de.slx | false: usa ode45 en MATLAB puro
rng(42);             % Semilla fija para reproducibilidad

fig_dir = fullfile(pwd, 'figuras');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

p = brazo_dc_params(true);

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
    crear_modelo_brazo_dc(p, false);
    load_system(p.mdl);

    % Validacion cruzada con el simulador ode45 equivalente
    pid_test = [40, 30, 4];
    [t_slx, ref_slx, th_slx, u_slx] = simular_escenario(pid_test, p, true);
    [t_ode, ~,       th_ode, ~]     = simular_escenario(pid_test, p, false);
    th_ode_interp = interp1(t_ode, th_ode, t_slx, 'linear', 'extrap');
    max_diff_deg = max(abs(th_slx - th_ode_interp)) * 180 / pi;
    fprintf('Validacion Simulink vs ode45 (PID prueba): dif max = %.4f deg\n\n', max_diff_deg);
    if ~isfinite(max_diff_deg) || max_diff_deg > 1.0
        warning('Diferencia apreciable entre Simulink y ode45: %.4f deg', max_diff_deg);
    end
end

% =========================================================================
% 2. CONTROLADOR BASELINE (LINEALIZADO EN theta0 = 0)
% =========================================================================
fprintf('=== Calculando PID linealizado base en theta0 = 0 ===\n');
pid_lin = calcular_pid_lineal(p);
fprintf('PID Lineal base: Kp = %.4f, Ki = %.4f, Kd = %.4f\n\n', ...
    pid_lin(1), pid_lin(2), pid_lin(3));

% =========================================================================
% 3. OPTIMIZACION CON DIFFERENTIAL EVOLUTION (3 FUNCIONES DE COSTE)
% =========================================================================
cost_types = {'IAE', 'ITAE', 'MULTI'};
n_costs = numel(cost_types);

gains = zeros(n_costs + 1, 3);
labels = {'Lineal base', 'DE - IAE', 'DE - ITAE', 'DE - MULTI'};
gains(1, :) = pid_lin;

hist_all = cell(n_costs, 1);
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

    % Reiniciar historial interno y fijar semilla para comparacion justa
    tracklsq_brazo_dc('reset');
    rng(42);

    t_start = tic;
    [x_opt, f_opt, nf] = devec3('tracklsq_brazo_dc', VTR, D, XVmin, XVmax, ...
                                cfg, NP, itermax, F_de, CR, strategy, refresh);
    elapsed = toc(t_start);

    gains(c + 1, :) = x_opt;
    best_vals(c)    = f_opt;
    nfevals(c)      = nf;
    hist_all{c}     = tracklsq_brazo_dc('history');

    fprintf('Resultado %s -> Kp=%.4f, Ki=%.4f, Kd=%.4f | Coste=%.4f | nfeval=%d | t=%.1f s\n\n', ...
        ctype, x_opt(1), x_opt(2), x_opt(3), f_opt, nf, elapsed);
end

% =========================================================================
% 4. EVALUACION NOMINAL Y DE ROBUSTEZ (+50% MASA + PERTURBACION PAR)
% =========================================================================
n_ctrl = numel(labels);
sim_nom = cell(n_ctrl, 1);
met_nom = cell(n_ctrl, 1);

for k = 1:n_ctrl
    [t, ref, th, u] = simular_escenario(gains(k, :), p, use_simulink);
    sim_nom{k} = struct('t', t, 'ref', ref, 'theta', th, 'u', u);
    met_nom{k} = calcular_metricas(t, ref, th, u, p.step_times, p.theta0, p.step_vals(1));
end

% Escenario de robustez: masa +50% y perturbacion de par en t in [6, 7.5] s
p_rob = p;
p_rob.m_arm     = p.m_arm_rob;
p_rob.J_eq      = (1/3) * p_rob.m_arm * p_rob.L_arm^2 + p_rob.J_mot;
p_rob.tau_d_amp = p.tau_d_amp_rob;

sim_rob = cell(n_ctrl, 1);
met_rob = cell(n_ctrl, 1);
for k = 1:n_ctrl
    [t, ref, th, u] = simular_escenario(gains(k, :), p_rob, use_simulink);
    sim_rob{k} = struct('t', t, 'ref', ref, 'theta', th, 'u', u);
    met_rob{k} = calcular_metricas(t, ref, th, u, p_rob.step_times, p_rob.theta0, p_rob.step_vals(1));
end

% Restaurar parametros nominales en workspace base y dejar el mejor DE-MULTI en Simulink
if use_simulink
    cargar_en_base(p);
    pid_best = gains(4, :);
    set_param([p.mdl '/Controller'], 'P', num2str(pid_best(1), 10));
    set_param([p.mdl '/Controller'], 'I', num2str(pid_best(2), 10));
    set_param([p.mdl '/Controller'], 'D', num2str(pid_best(3), 10));
    save_system(p.mdl);
end

% =========================================================================
% 5. TABLA COMPARATIVA POR CONSOLA
% =========================================================================
fprintf('====================================================================================================\n');
fprintf('  COMPARATIVA NOMINAL - BRAZO ROBOTICO DC (0 -> 90 -> 180 -> 45 deg)\n');
fprintf('====================================================================================================\n');
fprintf('%-14s | %7s %7s %7s | %8s %8s %9s %7s %7s %8s\n', ...
    'Controlador', 'Kp', 'Ki', 'Kd', 'IAE', 'ITAE', 'E_u', 'OS(%)', 'Ts(s)', 'ess(deg)');
fprintf('----------------------------------------------------------------------------------------------------\n');
for k = 1:n_ctrl
    m = met_nom{k};
    fprintf('%-14s | %7.3f %7.3f %7.3f | %8.4f %8.4f %9.1f %7.2f %7.2f %8.3f\n', ...
        labels{k}, gains(k,1), gains(k,2), gains(k,3), ...
        m.IAE, m.ITAE, m.E_u, m.OS_pct, m.Ts, m.ess * 180/pi);
end
fprintf('----------------------------------------------------------------------------------------------------\n\n');

fprintf('====================================================================================================\n');
fprintf('  COMPARATIVA DE ROBUSTEZ (+50%% masa = %.2f kg, tau_d = %.2f N*m en [6, 7.5] s)\n', ...
    p_rob.m_arm, p_rob.tau_d_amp);
fprintf('====================================================================================================\n');
fprintf('%-14s | %8s %8s %9s %7s %7s %8s\n', ...
    'Controlador', 'IAE', 'ITAE', 'E_u', 'OS(%)', 'Ts(s)', 'ess(deg)');
fprintf('----------------------------------------------------------------------------------------------------\n');
for k = 1:n_ctrl
    m = met_rob{k};
    fprintf('%-14s | %8.4f %8.4f %9.1f %7.2f %7.2f %8.3f\n', ...
        labels{k}, m.IAE, m.ITAE, m.E_u, m.OS_pct, m.Ts, m.ess * 180/pi);
end
fprintf('----------------------------------------------------------------------------------------------------\n\n');

% =========================================================================
% 6. GENERACION DE FIGURAS
% =========================================================================
colores = [0.45 0.45 0.45;  % Lineal base (gris)
           0.00 0.45 0.74;  % DE - IAE (azul)
           0.85 0.33 0.10;  % DE - ITAE (naranja)
           0.13 0.60 0.25]; % DE - MULTI (verde)
estilos = {'--', '-', '-.', '-'};
anchos  = [1.5, 1.4, 1.4, 2.0];

% --- Figura 1: Respuesta nominal (angulo y tension de control) ---
fig1 = figure('Color', 'w', 'Position', [80 80 960 620]);
subplot(2,1,1); hold on; grid on;
plot(sim_nom{1}.t, sim_nom{1}.ref * 180/pi, 'k:', 'LineWidth', 1.6, 'DisplayName', 'Referencia');
for k = 1:n_ctrl
    plot(sim_nom{k}.t, sim_nom{k}.theta * 180/pi, estilos{k}, ...
        'Color', colores(k,:), 'LineWidth', anchos(k), 'DisplayName', labels{k});
end
ylabel('Angulo \theta [deg]');
title('Respuesta nominal del brazo robotico DC (0^\circ \rightarrow 90^\circ \rightarrow 180^\circ \rightarrow 45^\circ)');
legend('Location', 'best');
ylim([-10 215]);

subplot(2,1,2); hold on; grid on;
for k = 1:n_ctrl
    plot(sim_nom{k}.t, sim_nom{k}.u, estilos{k}, ...
        'Color', colores(k,:), 'LineWidth', anchos(k), 'DisplayName', labels{k});
end
yline( p.Vmax, 'r--', 'LineWidth', 1.0, 'DisplayName', 'Saturacion \pm V_{max}');
yline(-p.Vmax, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlabel('Tiempo [s]');
ylabel('Tension u [V]');
title('Esfuerzo de control con saturacion \pm24 V');
ylim([-p.Vmax-3, p.Vmax+3]);
legend('Location', 'best');
guardar_figura(fig1, fullfile(fig_dir, '01_respuesta_nominal.png'));

% --- Figura 2: Convergencia de DE por generacion ---
fig2 = figure('Color', 'w', 'Position', [100 100 960 360]);
for c = 1:n_costs
    subplot(1, n_costs, c); hold on; grid on;
    h = hist_all{c};
    % Mejor coste al final de cada generacion (bloque de NP evaluaciones)
    n_gen = floor(numel(h.best_cost) / NP);
    if n_gen >= 1
        gens = 0:(n_gen - 1);
        bc_gen = h.best_cost((1:n_gen) * NP);
        plot(gens, bc_gen, '-o', 'Color', colores(c+1,:), ...
            'LineWidth', 1.8, 'MarkerSize', 4, 'MarkerFaceColor', colores(c+1,:));
    else
        plot(1:numel(h.best_cost), h.best_cost, '-', 'Color', colores(c+1,:), 'LineWidth', 1.8);
    end
    xlabel('Generacion');
    ylabel('Mejor coste');
    title(sprintf('Convergencia DE (%s)', cost_types{c}));
end
guardar_figura(fig2, fullfile(fig_dir, '02_convergencia_de.png'));

% --- Figura 3: Prueba de robustez (Lineal vs DE-MULTI) ---
fig3 = figure('Color', 'w', 'Position', [120 120 960 560]);
subplot(2,1,1); hold on; grid on;
patch([p.t_dist_on p.t_dist_off p.t_dist_off p.t_dist_on], ...
      [-15 -15 220 220], [1 0.92 0.85], 'EdgeColor', 'none', ...
      'DisplayName', sprintf('Perturbacion \\tau_d = %.1f N\\cdotm', p_rob.tau_d_amp));
plot(sim_rob{1}.t, sim_rob{1}.ref * 180/pi, 'k:', 'LineWidth', 1.6, 'DisplayName', 'Referencia');
plot(sim_rob{1}.t, sim_rob{1}.theta * 180/pi, '--', 'Color', colores(1,:), ...
    'LineWidth', 1.7, 'DisplayName', 'Lineal base (robusto)');
plot(sim_nom{4}.t, sim_nom{4}.theta * 180/pi, ':', 'Color', [0.13 0.60 0.25], ...
    'LineWidth', 1.5, 'DisplayName', 'DE - MULTI (nominal)');
plot(sim_rob{4}.t, sim_rob{4}.theta * 180/pi, '-', 'Color', colores(4,:), ...
    'LineWidth', 2.0, 'DisplayName', 'DE - MULTI (robusto)');
ylabel('Angulo \theta [deg]');
title(sprintf('Robustez ante +50%% masa (%.2f kg) y perturbacion externa', p_rob.m_arm));
legend('Location', 'best');
ylim([-10 215]);

subplot(2,1,2); hold on; grid on;
patch([p.t_dist_on p.t_dist_off p.t_dist_off p.t_dist_on], ...
      [-30 -30 30 30], [1 0.92 0.85], 'EdgeColor', 'none', 'HandleVisibility', 'off');
plot(sim_rob{1}.t, sim_rob{1}.u, '--', 'Color', colores(1,:), 'LineWidth', 1.6, 'DisplayName', 'Lineal base (robusto)');
plot(sim_rob{4}.t, sim_rob{4}.u, '-',  'Color', colores(4,:), 'LineWidth', 1.9, 'DisplayName', 'DE - MULTI (robusto)');
yline( p.Vmax, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
yline(-p.Vmax, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlabel('Tiempo [s]');
ylabel('Tension u [V]');
ylim([-p.Vmax-3, p.Vmax+3]);
legend('Location', 'best');
guardar_figura(fig3, fullfile(fig_dir, '03_robustez_carga_perturbacion.png'));

% --- Figura 4: Instantaneas 2D de la trayectoria del brazo (DE-MULTI) ---
fig4 = figure('Color', 'w', 'Position', [140 140 680 620]);
hold on; grid on; axis equal;
t_best = sim_nom{4}.t;
th_best = sim_nom{4}.theta;

% Arco de trayectoria del extremo
xe_all = p.L_arm * sin(th_best);
ye_all = -p.L_arm * cos(th_best);
plot(xe_all, ye_all, 'Color', [0.75 0.75 0.75], 'LineWidth', 1.2, 'DisplayName', 'Trayectoria del extremo');

% Referencias objetivo
refs_deg = [0, 90, 180, 45];
for r = refs_deg
    rr = r * pi / 180;
    plot(p.L_arm * sin(rr), -p.L_arm * cos(rr), 'ko', 'MarkerSize', 7, 'LineWidth', 1.2, 'HandleVisibility', 'off');
    text(1.12 * p.L_arm * sin(rr), -1.12 * p.L_arm * cos(rr), sprintf('%d^\\circ', r), ...
        'HorizontalAlignment', 'center', 'FontWeight', 'bold');
end

% Instantaneas clave a lo largo del movimiento
t_snaps = [0.0, 0.35, 0.7, 1.5, 4.3, 4.7, 5.5, 8.3, 8.8, 11.5];
n_snaps = numel(t_snaps);
for k = 1:n_snaps
    th_k = interp1(t_best, th_best, t_snaps(k));
    alpha = 0.25 + 0.75 * (k / n_snaps);
    c_link = [0.05 0.35 0.65] * alpha + [0.85 0.90 0.95] * (1 - alpha);
    plot([0, p.L_arm * sin(th_k)], [0, -p.L_arm * cos(th_k)], '-', ...
        'Color', c_link, 'LineWidth', 2.8, 'HandleVisibility', 'off');
    plot(p.L_arm * sin(th_k), -p.L_arm * cos(th_k), 'o', ...
        'Color', c_link, 'MarkerFaceColor', c_link, 'MarkerSize', 6, 'HandleVisibility', 'off');
end
plot(0, 0, 'ks', 'MarkerSize', 10, 'MarkerFaceColor', [0.2 0.2 0.2], 'DisplayName', 'Articulacion (motor DC)');
xlabel('x [m]');
ylabel('y [m]');
title('Movimiento 2D del brazo robotico (\theta = 0^\circ hacia abajo, DE - MULTI)');
xlim([-0.7 0.7]); ylim([-0.7 0.7]);
legend('Location', 'best');
guardar_figura(fig4, fullfile(fig_dir, '04_trayectoria_brazo_2d.png'));

% =========================================================================
% 7. GUARDAR RESULTADOS
% =========================================================================
save(fullfile(pwd, 'resultados_brazo_dc.mat'), ...
    'p', 'p_rob', 'labels', 'cost_types', 'gains', 'best_vals', 'nfevals', ...
    'hist_all', 'sim_nom', 'met_nom', 'sim_rob', 'met_rob', 'use_simulink');
fprintf('Resultados guardados en resultados_brazo_dc.mat y figuras en %s\n', fig_dir);

% =========================================================================
% FUNCIONES LOCALES
% =========================================================================
function cargar_en_base(ps)
campos = {'Ra', 'La', 'Kt', 'Ke', 'm_arm', 'L_arm', 'l_arm', ...
          'g_acc', 'J_mot', 'J_eq', 'b_visc', 'Vmax', 'N_filt', ...
          'Tsim', 'tau_d_amp'};
for i = 1:numel(campos)
    assignin('base', campos{i}, ps.(campos{i}));
end
end

function [t, ref, theta, u] = simular_escenario(pid, ps, usar_slx)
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
    theta = vals(:, 2);
    u = vals(:, 3);
else
    [t, ref, theta, u] = sim_brazo_dc_ode(pid, ps);
end
end

function pid_lin = calcular_pid_lineal(ps)
% Linealizacion en theta0 = 0 (sin(theta) ~ theta):
% G(s) = Kt / ( (La*s + Ra)*(J_eq*s^2 + b_visc*s + m*g*l) + Ke*Kt*s )
try
    num = ps.Kt;
    den = conv([ps.La, ps.Ra], [ps.J_eq, ps.b_visc, ps.m_arm*ps.g_acc*ps.l_arm]) ...
          + [0, 0, ps.Ke*ps.Kt, 0];
    G_lin = tf(num, den);
    C_pid = pidtune(G_lin, 'PID');
    pid_lin = [C_pid.Kp, C_pid.Ki, C_pid.Kd];
    fprintf('Baseline obtenido con Control System Toolbox (pidtune).\n');
catch
    % Respaldo analitico (no requiere Control System Toolbox)
    pid_lin = [18.0, 12.0, 1.8];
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
