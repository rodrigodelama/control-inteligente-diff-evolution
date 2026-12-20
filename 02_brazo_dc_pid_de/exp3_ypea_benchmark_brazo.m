%% exp3_ypea_benchmark_brazo.m
% Etapa 3 (standalone): Benchmark multi-algoritmo con YPEA v2.2.0 (MIT)
% frente a devec3.m del profesor sobre el brazo robotico DC, con presupuesto
% exacto de 750 evaluaciones (max_nfe = 750) y 5 semillas por algoritmo.
%
% Parte 1 (mono-objetivo, coste suave con TV(u)):
%   devec3 (Prof.), YPEA DE, L-SHADE, PSO, GA, TLBO, CMA-ES
%
% Parte 2 (multi-objetivo Pareto con ypea.NSGAII):
%   Minimiza simultaneamente [IAE, E_u + 15*TV] y extrae punto knee().
%
% Nota: no modifica archivos de Etapa 1 ni guarda cambios en brazo_dc_de.slx.

clear; clc; close all;

script_dir = fileparts(mfilename('fullpath'));
if ~isempty(script_dir)
    cd(script_dir);
end

addpath(fullfile(fileparts(pwd), 'third_party'));
setup_ypea();

fig_dir = fullfile(pwd, 'figuras');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

p = brazo_dc_params(true);

% =========================================================================
% CONFIGURACION DEL BENCHMARK (MISMO PRESUPUESTO NFE PARA TODOS)
% =========================================================================
max_nfe  = 750;
seeds    = 1:5;
n_runs   = numel(seeds);
nfe_grid = 30:15:max_nfe;

alg_names = {'devec3 (Prof.)', 'YPEA DE', 'YPEA L-SHADE', ...
             'YPEA PSO', 'YPEA GA', 'YPEA TLBO', 'YPEA CMA-ES'};
n_algs = numel(alg_names);

prob = ypea.Problem( ...
    'vars', ypea.Real('pid', 'shape', 3, 'lb', p.lb, 'ub', p.ub), ...
    'objective', @(sol) eval_brazo_smooth(sol.pid, p), ...
    'sense', 'min', ...
    'name', 'BrazoDC_PID_Smooth');

cfg_de = struct('p', p, 'mode', 'PID', 'lb', p.lb, 'ub', p.ub);

best_costs = zeros(n_runs, n_algs);
run_times  = zeros(n_runs, n_algs);
best_pids  = cell(n_runs, n_algs);
curves     = nan(n_runs, numel(nfe_grid), n_algs);

% =========================================================================
% PARTE 1: EJECUCION MULTI-SEMILLA
% =========================================================================
fprintf('=== Parte 1: Benchmark YPEA vs devec3 (Brazo DC, %d semillas, max_nfe=%d) ===\n', ...
    n_runs, max_nfe);

for a = 1:n_algs
    fprintf('\n[%d/%d] Ejecutando %s...\n', a, n_algs, alg_names{a});
    for r = 1:n_runs
        sd = seeds(r);
        if a == 1
            % devec3.m del profesor (NP=30, itermax=25 -> exactamente 750 evals)
            tracklsq_brazo_exp2('reset');
            rng(sd);
            t0 = tic;
            [x_opt, f_opt, nf] = devec3('tracklsq_brazo_exp2', 1e-6, 3, ...
                                        p.XVmin, p.XVmax, cfg_de, 30, 25, 0.7, 0.8, 7, 0);
            elapsed = toc(t0);
            h = tracklsq_brazo_exp2('history');
            best_costs(r, a) = f_opt;
            run_times(r, a)  = elapsed;
            best_pids{r, a}  = x_opt(:)';
            for gi = 1:numel(nfe_grid)
                idx = min(nfe_grid(gi), numel(h.best_cost));
                if idx >= 1
                    curves(r, gi, a) = h.best_cost(idx);
                end
            end
            fprintf('  seed %d: coste=%.4f | nfe=%d | t=%.2f s\n', sd, f_opt, nf, elapsed);
        else
            alg = crear_algoritmo_ypea(a, max_nfe);
            res = alg.solve(prob, 'seed', sd);
            best_costs(r, a) = res.best.obj_value;
            run_times(r, a)  = res.run_time;
            best_pids{r, a}  = res.best.solution.pid(:)';
            curves(r, :, a)  = res.history.at_nfe(nfe_grid);
            fprintf('  seed %d: coste=%.4f | nfe=%d | t=%.2f s\n', ...
                sd, res.best.obj_value, res.nfe, res.run_time);
        end
    end
end

% Seleccionar mejor controlador global de cada algoritmo
winner_pid  = zeros(n_algs, 3);
winner_cost = zeros(n_algs, 1);
for a = 1:n_algs
    [f_min, idx_min] = min(best_costs(:, a));
    winner_cost(a)  = f_min;
    winner_pid(a, :) = best_pids{idx_min, a};
end

% Tabla estadistica
fprintf('\n=========================================================================================\n');
fprintf('  ESTADISTICAS BENCHMARK YPEA (Brazo DC, %d ejecuciones, max_nfe = %d)\n', n_runs, max_nfe);
fprintf('=========================================================================================\n');
fprintf('%-16s | %8s %8s %8s %8s | %8s | %6s %6s %6s\n', ...
    'Algoritmo', 'Mejor', 'Media', 'Mediana', 'Std', 't_med(s)', 'Kp*', 'Ki*', 'Kd*');
fprintf('-----------------------------------------------------------------------------------------\n');
for a = 1:n_algs
    v = best_costs(:, a);
    fprintf('%-16s | %8.4f %8.4f %8.4f %8.4f | %8.2f | %6.2f %6.2f %6.2f\n', ...
        alg_names{a}, min(v), mean(v), median(v), std(v), mean(run_times(:, a)), ...
        winner_pid(a,1), winner_pid(a,2), winner_pid(a,3));
end
fprintf('-----------------------------------------------------------------------------------------\n');

% =========================================================================
% VALIDACION EN SIMULINK DE CADA GANADOR (SIN GUARDAR .slx)
% =========================================================================
slx_metrics = cell(n_algs, 1);
if exist(fullfile(pwd, [p.mdl '.slx']), 'file') && license('test', 'Simulink')
    fprintf('\n=== Validacion en Simulink (%s.slx, sin guardar) ===\n', p.mdl);
    fprintf('%-16s | %7s %7s %7s %7s %7s\n', 'Algoritmo', 'IAE_slx', 'E_u_slx', 'TV_slx', 'OS(%)', 'dif(deg)');
    fprintf('----------------------------------------------------------------\n');
    try
        load_system(p.mdl);
        cargar_en_base(p);
        for a = 1:n_algs
            pid = winner_pid(a, :);
            set_param([p.mdl '/Controller'], 'P', num2str(pid(1), 10));
            set_param([p.mdl '/Controller'], 'I', num2str(pid(2), 10));
            set_param([p.mdl '/Controller'], 'D', num2str(pid(3), 10));
            set_param([p.mdl '/Controller'], 'N', num2str(p.N_filt, 10));
            out = sim(p.mdl, 'StopTime', num2str(p.Tsim), 'ReturnWorkspaceOutputs', 'on');
            s = out.get('simout');
            ts = s.time(:);
            vs = s.signals.values;
            m = calcular_metricas(ts, vs(:,1), vs(:,2), vs(:,3), p.step_times, p.theta0, p.step_vals(1));
            t_u = (0:0.02:p.Tsim)';
            u_g = interp1(ts, vs(:,3), t_u, 'linear', 'extrap');
            m.TV = sum(abs(diff(u_g)));
            [t_ode, ~, th_ode] = sim_brazo_dc_ext(pid, p, 'PID');
            th_ode_i = interp1(t_ode, th_ode, ts, 'linear', 'extrap');
            m.max_diff_deg = max(abs(vs(:,2) - th_ode_i)) * 180 / pi;
            slx_metrics{a} = m;
            fprintf('%-16s | %7.3f %7.1f %7.1f %7.2f %7.3f\n', ...
                alg_names{a}, m.IAE, m.E_u, m.TV, m.OS_pct, m.max_diff_deg);
        end
        close_system(p.mdl, 0);
    catch ME
        warning('Validacion Simulink interrumpida: %s', ME.message);
        if bdIsLoaded(p.mdl)
            close_system(p.mdl, 0);
        end
    end
end

% =========================================================================
% PARTE 2: FRENTE DE PARETO MULTI-OBJETIVO CON ypea.NSGAII
% =========================================================================
fprintf('\n=== Parte 2: Frente de Pareto NSGA-II (IAE vs Esfuerzo E_u + 15*TV) ===\n');
prob_mo = ypea.Problem( ...
    'vars', ypea.Real('pid', 'shape', 3, 'lb', p.lb, 'ub', p.ub), ...
    'objective', @(sol) eval_brazo_mo(sol.pid, p), ...
    'n_obj', 2, ...
    'sense', ["min", "min"], ...
    'name', 'BrazoDC_Pareto');

nsga = ypea.NSGAII('pop_size', 36, 'max_nfe', 900, 'display', false);
res_mo = nsga.solve(prob_mo, 'seed', 42);

F_front = res_mo.front.obj_values;
idx_knee = res_mo.front.knee();
[~, idx_min_iae] = min(F_front(:, 1));
[~, idx_min_eff] = min(F_front(:, 2));

pid_knee    = res_mo.front.solutions(idx_knee).pid(:)';
pid_min_iae = res_mo.front.solutions(idx_min_iae).pid(:)';
pid_min_eff = res_mo.front.solutions(idx_min_eff).pid(:)';

fprintf('Soluciones en el frente: %d (t = %.1f s)\n', size(F_front, 1), res_mo.run_time);
fprintf('  Min IAE : Kp=%.2f Ki=%.2f Kd=%.2f | IAE=%.3f, Esfuerzo=%.1f\n', ...
    pid_min_iae(1), pid_min_iae(2), pid_min_iae(3), F_front(idx_min_iae,1), F_front(idx_min_iae,2));
fprintf('  Knee    : Kp=%.2f Ki=%.2f Kd=%.2f | IAE=%.3f, Esfuerzo=%.1f\n', ...
    pid_knee(1), pid_knee(2), pid_knee(3), F_front(idx_knee,1), F_front(idx_knee,2));
fprintf('  Min Esf.: Kp=%.2f Ki=%.2f Kd=%.2f | IAE=%.3f, Esfuerzo=%.1f\n', ...
    pid_min_eff(1), pid_min_eff(2), pid_min_eff(3), F_front(idx_min_eff,1), F_front(idx_min_eff,2));

% Validar punto knee en Simulink si esta disponible
knee_slx = struct();
if exist(fullfile(pwd, [p.mdl '.slx']), 'file') && license('test', 'Simulink')
    try
        load_system(p.mdl);
        cargar_en_base(p);
        set_param([p.mdl '/Controller'], 'P', num2str(pid_knee(1), 10));
        set_param([p.mdl '/Controller'], 'I', num2str(pid_knee(2), 10));
        set_param([p.mdl '/Controller'], 'D', num2str(pid_knee(3), 10));
        set_param([p.mdl '/Controller'], 'N', num2str(p.N_filt, 10));
        out = sim(p.mdl, 'StopTime', num2str(p.Tsim), 'ReturnWorkspaceOutputs', 'on');
        s = out.get('simout');
        ts = s.time(:); vs = s.signals.values;
        knee_slx = calcular_metricas(ts, vs(:,1), vs(:,2), vs(:,3), p.step_times, p.theta0, p.step_vals(1));
        t_u = (0:0.02:p.Tsim)'; u_g = interp1(ts, vs(:,3), t_u, 'linear', 'extrap');
        knee_slx.TV = sum(abs(diff(u_g)));
        fprintf('  Knee validado en Simulink: IAE=%.3f, E_u=%.1f, TV=%.1f, OS=%.2f%%\n', ...
            knee_slx.IAE, knee_slx.E_u, knee_slx.TV, knee_slx.OS_pct);
        close_system(p.mdl, 0);
    catch
        if bdIsLoaded(p.mdl), close_system(p.mdl, 0); end
    end
end

% =========================================================================
% FIGURAS
% =========================================================================
col_map = [0.20 0.20 0.20;  % devec3
           0.00 0.45 0.74;  % YPEA DE
           0.85 0.33 0.10;  % L-SHADE
           0.93 0.69 0.13;  % PSO
           0.49 0.18 0.56;  % GA
           0.13 0.60 0.25;  % TLBO
           0.30 0.75 0.93]; % CMA-ES

% Figura 1: Convergencia mediana vs NFE
fig1 = figure('Color', 'w', 'Position', [80 80 900 500]);
hold on; grid on;
for a = 1:n_algs
    med_c = median(curves(:, :, a), 1, 'omitnan');
    q25_c = quantile_manual(curves(:, :, a), 0.25);
    q75_c = quantile_manual(curves(:, :, a), 0.75);
    valid = isfinite(med_c);
    if any(valid)
        xv = nfe_grid(valid);
        patch([xv, fliplr(xv)], [q25_c(valid), fliplr(q75_c(valid))], ...
            col_map(a,:), 'FaceAlpha', 0.08, 'EdgeColor', 'none', 'HandleVisibility', 'off');
        plot(xv, med_c(valid), '-', 'Color', col_map(a,:), ...
            'LineWidth', 2.0, 'DisplayName', alg_names{a});
    end
end
xlabel('Evaluaciones de la funcion objetivo (NFE)');
ylabel('Mejor coste (mediana e IQR, 5 semillas)');
title('Benchmark YPEA v2 vs devec3.m — Brazo robotico DC (coste suave)');
legend('Location', 'northeast');
guardar_figura(fig1, fullfile(fig_dir, 'exp3_01_ypea_convergencia_nfe.png'));

% Figura 2: Boxplot estadistico manual (sin Statistics Toolbox)
fig2 = figure('Color', 'w', 'Position', [100 100 920 480]);
dibujar_boxplot_manual(best_costs, alg_names, col_map);
ylabel('Mejor coste final (max_nfe = 750)');
title('Distribucion estadistica por algoritmo — Brazo robotico DC (5 semillas)');
grid on;
guardar_figura(fig2, fullfile(fig_dir, 'exp3_02_ypea_boxplot_estadistico.png'));

% Figura 3: Frente de Pareto NSGA-II
fig3 = figure('Color', 'w', 'Position', [120 120 820 520]);
hold on; grid on;
plot(F_front(:, 1), F_front(:, 2), 'o-', 'Color', [0.00 0.45 0.74], ...
    'MarkerFaceColor', [0.30 0.75 0.93], 'MarkerSize', 6, 'LineWidth', 1.2, ...
    'DisplayName', 'Frente de Pareto (NSGA-II)');
plot(F_front(idx_knee, 1), F_front(idx_knee, 2), 'p', 'MarkerSize', 14, ...
    'MarkerFaceColor', [0.85 0.33 0.10], 'MarkerEdgeColor', 'k', ...
    'DisplayName', sprintf('Knee [%.1f, %.1f, %.1f]', pid_knee(1), pid_knee(2), pid_knee(3)));
plot(F_front(idx_min_iae, 1), F_front(idx_min_iae, 2), 's', 'MarkerSize', 9, ...
    'MarkerFaceColor', [0.13 0.60 0.25], 'MarkerEdgeColor', 'k', ...
    'DisplayName', 'Min IAE');
plot(F_front(idx_min_eff, 1), F_front(idx_min_eff, 2), 'd', 'MarkerSize', 9, ...
    'MarkerFaceColor', [0.49 0.18 0.56], 'MarkerEdgeColor', 'k', ...
    'DisplayName', 'Min Esfuerzo');
xlabel('Error integral IAE [rad\cdots]');
ylabel('Esfuerzo combinado E_u + 15\cdotTV');
title('Frente de Pareto NSGA-II: Precision vs Esfuerzo/Suavidad (Brazo DC)');
legend('Location', 'northeast');
guardar_figura(fig3, fullfile(fig_dir, 'exp3_03_ypea_pareto_nsga2.png'));

% =========================================================================
% GUARDAR RESULTADOS
% =========================================================================
save(fullfile(pwd, 'resultados_exp3_ypea_brazo.mat'), ...
    'p', 'max_nfe', 'seeds', 'nfe_grid', 'alg_names', 'best_costs', ...
    'run_times', 'best_pids', 'curves', 'winner_pid', 'winner_cost', ...
    'slx_metrics', 'F_front', 'idx_knee', 'pid_knee', 'pid_min_iae', ...
    'pid_min_eff', 'knee_slx');
fprintf('\nResultados guardados en resultados_exp3_ypea_brazo.mat\n');

% =========================================================================
% FUNCIONES LOCALES
% =========================================================================
function alg = crear_algoritmo_ypea(idx, max_nfe)
switch idx
    case 2
        alg = ypea.DE('DE/rand/1/bin', 'pop_size', 30, 'max_nfe', max_nfe, ...
            'beta_min', 0.5, 'beta_max', 0.9, 'crossover_prob', 0.8, 'display', false);
    case 3
        alg = ypea.LSHADE('pop_size', 30, 'max_nfe', max_nfe, 'display', false);
    case 4
        alg = ypea.PSO('pop_size', 30, 'max_nfe', max_nfe, 'display', false);
    case 5
        alg = ypea.GA('pop_size', 30, 'max_nfe', max_nfe, 'display', false);
    case 6
        alg = ypea.TLBO('pop_size', 20, 'max_nfe', max_nfe, 'display', false);
    case 7
        alg = ypea.CMAES('max_nfe', max_nfe, 'display', false);
    otherwise
        error('Indice de algoritmo invalido: %d', idx);
end
end

function F = eval_brazo_smooth(pid, p)
cfg = struct('p', p, 'mode', 'PID', 'lb', p.lb, 'ub', p.ub);
if any(~isfinite(pid)) || any(pid < cfg.lb) || any(pid > cfg.ub)
    F = 1e9; return;
end
try
    [t, ref, theta, u, TV] = sim_brazo_dc_ext(pid, p, 'PID');
    if isempty(t) || t(end) < 0.99 * p.Tsim || any(~isfinite(theta)) || ...
            any(~isfinite(u)) || ~isfinite(TV) || max(abs(theta)) > 50
        F = 1e9; return;
    end
    IAE = trapz(t, abs(ref - theta));
    E_u = trapz(t, u.^2);
    OS_frac = calc_os_max(t, theta, p.step_times, p.step_vals, p.theta0);
    F = IAE + 0.0015 * E_u + 0.008 * TV + 8.0 * OS_frac;
    if ~isfinite(F), F = 1e9; end
catch
    F = 1e9;
end
end

function f = eval_brazo_mo(pid, p)
if any(~isfinite(pid)) || any(pid < p.lb) || any(pid > p.ub)
    f = [1e9, 1e9]; return;
end
try
    [t, ref, theta, u, TV] = sim_brazo_dc_ext(pid, p, 'PID');
    if isempty(t) || t(end) < 0.99 * p.Tsim || any(~isfinite(theta)) || ...
            any(~isfinite(u)) || ~isfinite(TV) || max(abs(theta)) > 50
        f = [1e9, 1e9]; return;
    end
    IAE = trapz(t, abs(ref - theta));
    eff = trapz(t, u.^2) + 15.0 * TV;
    if ~isfinite(IAE) || ~isfinite(eff)
        f = [1e9, 1e9];
    else
        f = [IAE, eff];
    end
catch
    f = [1e9, 1e9];
end
end

function os_max = calc_os_max(t, y, step_times, step_vals, y0)
os_max = 0.0;
n_seg = numel(step_times);
for j = 1:n_seg
    t_ini = step_times(j);
    if j < n_seg, t_fin = step_times(j+1); else, t_fin = t(end); end
    if j == 1, y_prev = y0; else, y_prev = step_vals(j-1); end
    y_ref = step_vals(j);
    amp = y_ref - y_prev;
    idx = (t >= t_ini) & (t <= t_fin);
    if any(idx) && abs(amp) > 1e-6
        ys = y(idx);
        if amp > 0
            os_j = max(0.0, (max(ys) - y_ref) / amp);
        else
            os_j = max(0.0, (y_ref - min(ys)) / abs(amp));
        end
        if os_j > os_max, os_max = os_j; end
    end
end
end

function q = quantile_manual(M, prob)
ncol = size(M, 2);
q = nan(1, ncol);
for c = 1:ncol
    v = sort(M(isfinite(M(:, c)), c));
    if isempty(v), continue; end
    if numel(v) == 1
        q(c) = v(1);
    else
        pos = 1 + prob * (numel(v) - 1);
        lo = floor(pos); hi = ceil(pos);
        q(c) = v(lo) + (pos - lo) * (v(hi) - v(lo));
    end
end
end

function dibujar_boxplot_manual(data, labels, colors)
hold on;
n_groups = size(data, 2);
w = 0.28;
for g = 1:n_groups
    v = sort(data(isfinite(data(:, g)), g));
    if isempty(v), continue; end
    q1 = interp1(linspace(0, 1, numel(v)), v, 0.25);
    q2 = median(v);
    q3 = interp1(linspace(0, 1, numel(v)), v, 0.75);
    vmin = v(1); vmax = v(end);
    patch([g-w, g+w, g+w, g-w], [q1, q1, q3, q3], colors(g,:), ...
        'FaceAlpha', 0.45, 'EdgeColor', colors(g,:), 'LineWidth', 1.4);
    plot([g-w, g+w], [q2, q2], 'k-', 'LineWidth', 2.0);
    plot([g, g], [vmin, q1], 'k-', 'LineWidth', 1.2);
    plot([g, g], [q3, vmax], 'k-', 'LineWidth', 1.2);
    plot([g-0.12, g+0.12], [vmin, vmin], 'k-', 'LineWidth', 1.2);
    plot([g-0.12, g+0.12], [vmax, vmax], 'k-', 'LineWidth', 1.2);
    plot(g + 0.06 * linspace(-1, 1, numel(v)), v, 'o', ...
        'Color', colors(g,:), 'MarkerFaceColor', 'w', 'MarkerSize', 4.5);
end
xlim([0.4, n_groups + 0.6]);
xticks(1:n_groups);
xticklabels(labels);
xtickangle(18);
end

function cargar_en_base(ps)
campos = {'Ra', 'La', 'Kt', 'Ke', 'm_arm', 'L_arm', 'l_arm', ...
          'g_acc', 'J_mot', 'J_eq', 'b_visc', 'Vmax', 'N_filt', ...
          'Tsim', 'tau_d_amp'};
for i = 1:numel(campos)
    assignin('base', campos{i}, ps.(campos{i}));
end
end

function guardar_figura(fig_handle, filepath)
try
    exportgraphics(fig_handle, filepath, 'Resolution', 150);
catch
    saveas(fig_handle, filepath);
end
end
