%% exp2_refinamiento_control_brazo.m
% Etapa 2 (standalone): Refinamiento de ingenieria sobre el brazo robotico DC.
% Parte de los hallazgos de la Etapa 1 (resultados_brazo_dc.mat) sin modificar
% ningun archivo previo ni el modelo Simulink brazo_dc_de.slx.
%
% Mejoras evaluadas con devec3.m y funcion de coste con variacion total TV(u):
%   1) Act 1 DE-MULTI (referencia sin penalizacion TV)
%   2) PID + TV (3D): reduce el ringing de tension post-escalon
%   3) PID + N  (4D): optimiza tambien el filtro derivativo N
%   4) PID + GravityFF (4D): compensacion gravitatoria k_ff * sin(theta)
%      (teorico nominal: k_ff* = (Ra/Kt)*m*g*l = 7.848 V)
%
% Valida ademas PID de Etapa 1, PID+TV y PID+N dentro de brazo_dc_de.slx.

clear; clc; close all;

script_dir = fileparts(mfilename('fullpath'));
if ~isempty(script_dir)
    cd(script_dir);
end

fig_dir = fullfile(pwd, 'figuras');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

p = brazo_dc_params(true);

% Cargar ganancias de Etapa 1 DE-MULTI si existen
pid_act1 = [37.849, 123.546, 4.590];
mat_act1 = fullfile(pwd, 'resultados_brazo_dc.mat');
if exist(mat_act1, 'file')
    d1 = load(mat_act1, 'gains');
    if isfield(d1, 'gains') && size(d1.gains, 1) >= 4
        pid_act1 = d1.gains(4, :);
        fprintf('Referencia Etapa 1 DE-MULTI cargada: [%.3f, %.3f, %.3f]\n', ...
            pid_act1(1), pid_act1(2), pid_act1(3));
    end
else
    fprintf('Usando referencia Etapa 1 DE-MULTI por defecto: [%.3f, %.3f, %.3f]\n', ...
        pid_act1(1), pid_act1(2), pid_act1(3));
end

% Hiperparametros comunes de devec3
VTR      = 1e-6;
NP       = 30;
itermax  = 35;
F_de     = 0.7;
CR       = 0.8;
strategy = 7;
refresh  = 10;

% =========================================================================
% 1. OPTIMIZACION DE LAS 3 MEJORAS CON DE (devec3.m sobre ode45 rapido)
% =========================================================================
configs = { ...
    struct('label', 'PID + TV (3D)',       'mode', 'PID',     'D', 3, ...
           'XVmin', [0, 0, 0],     'XVmax', [80, 100, 12], ...
           'lb',    [0, 0, 0],     'ub',    [150, 150, 25]), ...
    struct('label', 'PID + N (4D)',        'mode', 'PID_N',   'D', 4, ...
           'XVmin', [0, 0, 0, 4],  'XVmax', [80, 100, 12, 35], ...
           'lb',    [0, 0, 0, 2],  'ub',    [150, 150, 25, 40]), ...
    struct('label', 'PID + GravFF (4D)',   'mode', 'PID_GFF', 'D', 4, ...
           'XVmin', [0, 0, 0, 0],  'XVmax', [80, 80, 12, 12], ...
           'lb',    [0, 0, 0, 0],  'ub',    [150, 150, 25, 15]) ...
};

n_new = numel(configs);
x_opt_all = cell(n_new, 1);
f_opt_all = zeros(n_new, 1);
hist_all  = cell(n_new, 1);

for i = 1:n_new
    c = configs{i};
    fprintf('\n=== Optimizando %s ===\n', c.label);
    cfg = struct('p', p, 'mode', c.mode, 'lb', c.lb, 'ub', c.ub);
    tracklsq_brazo_exp2('reset');
    rng(42);
    t0 = tic;
    [x_best, f_best, nf] = devec3('tracklsq_brazo_exp2', VTR, c.D, c.XVmin, c.XVmax, ...
                                  cfg, NP, itermax, F_de, CR, strategy, refresh);
    elapsed = toc(t0);
    x_opt_all{i} = x_best;
    f_opt_all(i) = f_best;
    hist_all{i}  = tracklsq_brazo_exp2('history');
    fprintf('-> %s | x = %s | Coste = %.4f | nfeval = %d | t = %.1f s\n', ...
        c.label, mat2str(round(x_best, 3)), f_best, nf, elapsed);
end

kff_teo = (p.Ra / p.Kt) * p.m_arm * p.g_acc * p.l_arm;
fprintf('\nFeedforward gravitatorio teorico: k_ff* = %.3f V | Descubierto por DE: %.3f V\n', ...
    kff_teo, x_opt_all{3}(4));

% =========================================================================
% 2. EVALUACION NOMINAL Y DE ROBUSTEZ (+50% MASA + PERTURBACION)
% =========================================================================
labels = {'Act 1 DE-MULTI', 'PID + TV (3D)', 'PID + N (4D)', 'PID + GravFF (4D)'};
xs     = {pid_act1, x_opt_all{1}, x_opt_all{2}, x_opt_all{3}};
modes  = {'PID', 'PID', 'PID_N', 'PID_GFF'};

p_rob = p;
p_rob.m_arm     = p.m_arm_rob;
p_rob.J_eq      = (1/3) * p_rob.m_arm * p_rob.L_arm^2 + p_rob.J_mot;
p_rob.tau_d_amp = p.tau_d_amp_rob;

n_ctrl  = numel(labels);
sim_nom = cell(n_ctrl, 1);
met_nom = cell(n_ctrl, 1);
sim_rob = cell(n_ctrl, 1);
met_rob = cell(n_ctrl, 1);

for k = 1:n_ctrl
    [t, ref, th, u, tv] = sim_brazo_dc_ext(xs{k}, p, modes{k});
    m = calcular_metricas(t, ref, th, u, p.step_times, p.theta0, p.step_vals(1));
    m.TV = tv;
    sim_nom{k} = struct('t', t, 'ref', ref, 'theta', th, 'u', u, 'TV', tv);
    met_nom{k} = m;

    [tr, refr, thr, ur, tvr] = sim_brazo_dc_ext(xs{k}, p_rob, modes{k});
    mr = calcular_metricas(tr, refr, thr, ur, p_rob.step_times, p_rob.theta0, p_rob.step_vals(1));
    mr.TV = tvr;
    sim_rob{k} = struct('t', tr, 'ref', refr, 'theta', thr, 'u', ur, 'TV', tvr);
    met_rob{k} = mr;
end

% =========================================================================
% 3. VALIDACION EN SIMULINK (brazo_dc_de.slx SIN GUARDAR CAMBIOS)
% =========================================================================
slx_val = struct();
if exist(fullfile(pwd, [p.mdl '.slx']), 'file') && license('test', 'Simulink')
    fprintf('\n=== Validando PID / PID+TV / PID+N en Simulink (%s.slx, sin guardar) ===\n', p.mdl);
    try
        load_system(p.mdl);
        cargar_en_base(p);
        idx_slx = [1, 2, 3];
        for j = 1:numel(idx_slx)
            idx = idx_slx(j);
            xk = xs{idx};
            n_val = p.N_filt;
            if strcmp(modes{idx}, 'PID_N')
                n_val = xk(4);
            end
            set_param([p.mdl '/Controller'], 'P', num2str(xk(1), 10));
            set_param([p.mdl '/Controller'], 'I', num2str(xk(2), 10));
            set_param([p.mdl '/Controller'], 'D', num2str(xk(3), 10));
            set_param([p.mdl '/Controller'], 'N', num2str(n_val, 10));
            out = sim(p.mdl, 'StopTime', num2str(p.Tsim), 'ReturnWorkspaceOutputs', 'on');
            s = out.get('simout');
            ts = s.time(:);
            vs = s.signals.values;
            th_ode_i = interp1(sim_nom{idx}.t, sim_nom{idx}.theta, ts, 'linear', 'extrap');
            diff_deg = max(abs(vs(:, 2) - th_ode_i)) * 180 / pi;
            slx_val.(matlab.lang.makeValidName(labels{idx})) = struct( ...
                'max_diff_deg', diff_deg, ...
                'IAE_slx', trapz(ts, abs(vs(:,1) - vs(:,2))), ...
                'E_u_slx', trapz(ts, vs(:,3).^2));
            fprintf('  %-16s -> dif max Simulink vs ode45 = %.3f deg | IAE_slx = %.4f\n', ...
                labels{idx}, diff_deg, slx_val.(matlab.lang.makeValidName(labels{idx})).IAE_slx);
        end
        close_system(p.mdl, 0); % Cerrar sin modificar el .slx de Etapa 1
    catch ME
        warning('Validacion Simulink omitida: %s', ME.message);
        if bdIsLoaded(p.mdl)
            close_system(p.mdl, 0);
        end
    end
else
    fprintf('\nValidacion Simulink omitida (no se encontro %s.slx o licencia).\n', p.mdl);
end

% =========================================================================
% 4. TABLAS COMPARATIVAS
% =========================================================================
fprintf('\n=========================================================================================================\n');
fprintf('  ETAPA 2 NOMINAL - REFINAMIENTO BRAZO ROBOTICO DC (0 -> 90 -> 180 -> 45 deg)\n');
fprintf('=========================================================================================================\n');
fprintf('%-18s | %6s %6s %6s %7s | %7s %7s %7s %6s %6s %7s\n', ...
    'Controlador', 'Kp', 'Ki', 'Kd', 'Extra', 'IAE', 'E_u', 'TV(V)', 'OS(%)', 'Ts(s)', 'ess(rad)');
fprintf('---------------------------------------------------------------------------------------------------------\n');
for k = 1:n_ctrl
    xk = xs{k};
    if numel(xk) == 4
        extra_str = sprintf('%7.3f', xk(4));
    else
        extra_str = '      -';
    end
    m = met_nom{k};
    fprintf('%-18s | %6.2f %6.2f %6.2f %s | %7.3f %7.1f %7.1f %6.2f %6.2f %7.4f\n', ...
        labels{k}, xk(1), xk(2), xk(3), extra_str, ...
        m.IAE, m.E_u, m.TV, m.OS_pct, m.Ts, m.ess);
end
fprintf('---------------------------------------------------------------------------------------------------------\n');

fprintf('\n=========================================================================================================\n');
fprintf('  ETAPA 2 ROBUSTEZ (+50%% masa = %.2f kg, tau_d = %.2f N*m en [6, 7.5] s)\n', ...
    p_rob.m_arm, p_rob.tau_d_amp);
fprintf('=========================================================================================================\n');
fprintf('%-18s | %7s %7s %7s %6s %6s %7s\n', ...
    'Controlador', 'IAE', 'E_u', 'TV(V)', 'OS(%)', 'Ts(s)', 'ess(rad)');
fprintf('---------------------------------------------------------------------------------------------------------\n');
for k = 1:n_ctrl
    m = met_rob{k};
    fprintf('%-18s | %7.3f %7.1f %7.1f %6.2f %6.2f %7.4f\n', ...
        labels{k}, m.IAE, m.E_u, m.TV, m.OS_pct, m.Ts, m.ess);
end
fprintf('---------------------------------------------------------------------------------------------------------\n\n');

% =========================================================================
% 5. FIGURAS
% =========================================================================
colores = [0.45 0.45 0.45;  % Act 1 DE-MULTI
           0.00 0.45 0.74;  % PID + TV
           0.85 0.33 0.10;  % PID + N
           0.13 0.60 0.25]; % PID + GravFF
estilos = {'--', '-', '-.', '-'};
anchos  = [1.5, 1.7, 1.6, 2.0];

% Figura 1: Suavizado de tension y feedforward gravitatorio
fig1 = figure('Color', 'w', 'Position', [80 80 980 620]);
subplot(2,1,1); hold on; grid on;
plot(sim_nom{1}.t, sim_nom{1}.ref * 180/pi, 'k:', 'LineWidth', 1.6, 'DisplayName', 'Referencia');
for k = 1:n_ctrl
    plot(sim_nom{k}.t, sim_nom{k}.theta * 180/pi, estilos{k}, ...
        'Color', colores(k,:), 'LineWidth', anchos(k), 'DisplayName', labels{k});
end
ylabel('Angulo \theta [deg]');
title('Etapa 2: Seguimiento angular (Act 1 vs TV(u), filtro N y feedforward gravitatorio)');
legend('Location', 'best');
ylim([-10 215]);

subplot(2,1,2); hold on; grid on;
for k = 1:n_ctrl
    plot(sim_nom{k}.t, sim_nom{k}.u, estilos{k}, ...
        'Color', colores(k,:), 'LineWidth', anchos(k), ...
        'DisplayName', sprintf('%s (TV=%.0f V)', labels{k}, met_nom{k}.TV));
end
yline( p.Vmax, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
yline(-p.Vmax, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlabel('Tiempo [s]');
ylabel('Tension u [V]');
title('Reduccion del ringing de tension post-escalon (\pm24 V)');
ylim([-p.Vmax-3, p.Vmax+3]);
legend('Location', 'best');
guardar_figura(fig1, fullfile(fig_dir, 'exp2_01_suavizado_y_feedforward.png'));

% Figura 2: Robustez refinada
fig2 = figure('Color', 'w', 'Position', [100 100 980 580]);
subplot(2,1,1); hold on; grid on;
patch([p.t_dist_on p.t_dist_off p.t_dist_off p.t_dist_on], ...
      [-15 -15 220 220], [1 0.92 0.85], 'EdgeColor', 'none', ...
      'DisplayName', sprintf('Perturbacion \\tau_d = %.1f N\\cdotm', p_rob.tau_d_amp));
plot(sim_rob{1}.t, sim_rob{1}.ref * 180/pi, 'k:', 'LineWidth', 1.6, 'DisplayName', 'Referencia');
for k = [1, 2, 4]
    plot(sim_rob{k}.t, sim_rob{k}.theta * 180/pi, estilos{k}, ...
        'Color', colores(k,:), 'LineWidth', anchos(k), 'DisplayName', [labels{k} ' (rob)']);
end
ylabel('Angulo \theta [deg]');
title(sprintf('Robustez refinada: +50%% masa (%.2f kg) y perturbacion externa', p_rob.m_arm));
legend('Location', 'best');
ylim([-10 215]);

subplot(2,1,2); hold on; grid on;
patch([p.t_dist_on p.t_dist_off p.t_dist_off p.t_dist_on], ...
      [-30 -30 30 30], [1 0.92 0.85], 'EdgeColor', 'none', 'HandleVisibility', 'off');
for k = [1, 2, 4]
    plot(sim_rob{k}.t, sim_rob{k}.u, estilos{k}, ...
        'Color', colores(k,:), 'LineWidth', anchos(k), 'DisplayName', [labels{k} ' (rob)']);
end
yline( p.Vmax, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
yline(-p.Vmax, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlabel('Tiempo [s]');
ylabel('Tension u [V]');
ylim([-p.Vmax-3, p.Vmax+3]);
legend('Location', 'best');
guardar_figura(fig2, fullfile(fig_dir, 'exp2_02_robustez_refinada.png'));

% =========================================================================
% 6. GUARDAR RESULTADOS
% =========================================================================
save(fullfile(pwd, 'resultados_exp2_brazo.mat'), ...
    'p', 'p_rob', 'labels', 'modes', 'xs', 'f_opt_all', 'hist_all', ...
    'sim_nom', 'met_nom', 'sim_rob', 'met_rob', 'slx_val', 'kff_teo');
fprintf('Resultados guardados en resultados_exp2_brazo.mat\n');

% --- Funciones locales ---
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
