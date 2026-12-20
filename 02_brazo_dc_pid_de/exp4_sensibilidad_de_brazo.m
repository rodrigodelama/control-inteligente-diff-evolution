%% exp4_sensibilidad_de_brazo.m
% Etapa 4 (standalone): Laboratorio de hiperparametros y estrategias de devec3.m
% sobre el brazo robotico DC (coste suave PID_TV, simulacion ode45 rapida).
%
% Parte 1: Barrido en malla F x CR (4x4, 3 semillas por celda).
% Parte 2: Comparativa de estrategias binomiales de devec3 (6 a 10, 3 semillas).
%
% Nota: no modifica archivos de Etapa 1 ni el modelo Simulink brazo_dc_de.slx.

clear; clc; close all;

script_dir = fileparts(mfilename('fullpath'));
if ~isempty(script_dir)
    cd(script_dir);
end

fig_dir = fullfile(pwd, 'figuras');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

p = brazo_dc_params(false);
cfg = struct('p', p, 'mode', 'PID', 'lb', p.lb, 'ub', p.ub);

% =========================================================================
% PARTE 1: BARRIDO F x CR
% =========================================================================
F_vals  = [0.3, 0.5, 0.7, 0.9];
CR_vals = [0.2, 0.5, 0.8, 0.95];
seeds_g = 1:3;
NP_g    = 25;
iter_g  = 20;

mean_cost_grid = zeros(numel(F_vals), numel(CR_vals));
std_cost_grid  = zeros(numel(F_vals), numel(CR_vals));

fprintf('=== Parte 1: Barrido F x CR (%dx%d, %d semillas, NP=%d, iter=%d) ===\n', ...
    numel(F_vals), numel(CR_vals), numel(seeds_g), NP_g, iter_g);

for i = 1:numel(F_vals)
    for j = 1:numel(CR_vals)
        vals = zeros(numel(seeds_g), 1);
        for s = 1:numel(seeds_g)
            tracklsq_brazo_exp2('reset');
            rng(seeds_g(s));
            [~, f_best] = devec3('tracklsq_brazo_exp2', 1e-6, 3, p.XVmin, p.XVmax, ...
                                 cfg, NP_g, iter_g, F_vals(i), CR_vals(j), 7, 0);
            vals(s) = f_best;
        end
        mean_cost_grid(i, j) = mean(vals);
        std_cost_grid(i, j)  = std(vals);
        fprintf('  F=%.2f, CR=%.2f -> media=%.4f (std=%.4f)\n', ...
            F_vals(i), CR_vals(j), mean_cost_grid(i, j), std_cost_grid(i, j));
    end
end

% =========================================================================
% PARTE 2: COMPARATIVA DE ESTRATEGIAS BINOMIALES (6 a 10)
% =========================================================================
strat_ids   = [6, 7, 8, 9, 10];
strat_names = {'DE/best/1/bin (6)', 'DE/rand/1/bin (7)', ...
               'DE/rand-to-best/1/bin (8)', 'DE/best/2/bin (9)', 'DE/rand/2/bin (10)'};
col_s = [0.85 0.33 0.10; 0.00 0.45 0.74; 0.13 0.60 0.25; 0.49 0.18 0.56; 0.93 0.69 0.13];

NP_s    = 30;
iter_s  = 25;
seeds_s = 1:3;
nfe_s   = NP_s:NP_s:(NP_s * iter_s);

strat_best   = zeros(numel(seeds_s), numel(strat_ids));
strat_curves = nan(numel(seeds_s), numel(nfe_s), numel(strat_ids));

fprintf('\n=== Parte 2: Estrategias binomiales devec3 (%d semillas, NP=%d, iter=%d) ===\n', ...
    numel(seeds_s), NP_s, iter_s);
fprintf('%-26s | %8s %8s %8s\n', 'Estrategia', 'Mejor', 'Media', 'Std');
fprintf('------------------------------------------------------------\n');

for k = 1:numel(strat_ids)
    for s = 1:numel(seeds_s)
        tracklsq_brazo_exp2('reset');
        rng(seeds_s(s));
        [~, f_best] = devec3('tracklsq_brazo_exp2', 1e-6, 3, p.XVmin, p.XVmax, ...
                             cfg, NP_s, iter_s, 0.7, 0.8, strat_ids(k), 0);
        h = tracklsq_brazo_exp2('history');
        strat_best(s, k) = f_best;
        for gi = 1:numel(nfe_s)
            idx = min(nfe_s(gi), numel(h.best_cost));
            if idx >= 1
                strat_curves(s, gi, k) = h.best_cost(idx);
            end
        end
    end
    fprintf('%-26s | %8.4f %8.4f %8.4f\n', strat_names{k}, ...
        min(strat_best(:, k)), mean(strat_best(:, k)), std(strat_best(:, k)));
end
fprintf('------------------------------------------------------------\n');

% =========================================================================
% FIGURAS
% =========================================================================
% Figura 1: Heatmap F x CR
fig1 = figure('Color', 'w', 'Position', [80 80 740 560]);
imagesc(mean_cost_grid);
cb = colorbar;
cb.Label.String = 'Coste suave medio (3 semillas)';
colormap(flipud(parula));
xticks(1:numel(CR_vals)); xticklabels(arrayfun(@(v) sprintf('%.2f', v), CR_vals, 'UniformOutput', false));
yticks(1:numel(F_vals));  yticklabels(arrayfun(@(v) sprintf('%.2f', v), F_vals, 'UniformOutput', false));
xlabel('Probabilidad de cruce CR');
ylabel('Factor de escala F');
title('Sensibilidad de devec3.m en el brazo DC: malla F \times CR');

c_mid = median(mean_cost_grid(:));
for i = 1:numel(F_vals)
    for j = 1:numel(CR_vals)
        txt = sprintf('%.3f\n(±%.3f)', mean_cost_grid(i,j), std_cost_grid(i,j));
        if mean_cost_grid(i,j) > c_mid
            tcolor = 'w';
        else
            tcolor = 'k';
        end
        text(j, i, txt, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
            'FontWeight', 'bold', 'FontSize', 9, 'Color', tcolor);
    end
end
guardar_figura(fig1, fullfile(fig_dir, 'exp4_01_heatmap_F_CR.png'));

% Figura 2: Curvas medias por estrategia de devec3
fig2 = figure('Color', 'w', 'Position', [100 100 880 480]);
hold on; grid on;
for k = 1:numel(strat_ids)
    mc = mean(strat_curves(:, :, k), 1, 'omitnan');
    plot(nfe_s, mc, '-o', 'Color', col_s(k,:), 'LineWidth', 1.9, ...
        'MarkerSize', 4, 'DisplayName', strat_names{k});
end
xlabel('Evaluaciones de la funcion objetivo (NFE)');
ylabel('Mejor coste medio (3 semillas)');
title('Comparativa de estrategias binomiales en devec3.m (Brazo DC)');
legend('Location', 'northeast');
guardar_figura(fig2, fullfile(fig_dir, 'exp4_02_estrategias_devec3.png'));

% =========================================================================
% GUARDAR RESULTADOS
% =========================================================================
save(fullfile(pwd, 'resultados_exp4_sensibilidad_brazo.mat'), ...
    'p', 'F_vals', 'CR_vals', 'seeds_g', 'mean_cost_grid', 'std_cost_grid', ...
    'strat_ids', 'strat_names', 'seeds_s', 'nfe_s', 'strat_best', 'strat_curves');
fprintf('Resultados guardados en resultados_exp4_sensibilidad_brazo.mat\n');

function guardar_figura(fig_handle, filepath)
try
    exportgraphics(fig_handle, filepath, 'Resolution', 150);
catch
    saveas(fig_handle, filepath);
end
end
