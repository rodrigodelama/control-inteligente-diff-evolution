%% comparar_estrategias_de.m
% Comparativa de estrategias de mutacion/cruce de devec3.m sobre el sistema
% no lineal Water-Tank utilizando la funcion de coste MULTI.
%
% Estrategias evaluadas:
%   6 -> DE/best/1/bin
%   7 -> DE/rand/1/bin
%   8 -> DE/rand-to-best/1/bin

clear; clc; close all;

script_dir = fileparts(mfilename('fullpath'));
if ~isempty(script_dir)
    cd(script_dir);
end

use_simulink = false; % false (ode45) para comparacion rapida; cambiar a true para Simulink
p = watertank_params(true);

if use_simulink
    crear_modelo_watertank(p, false);
    load_system(p.mdl);
end

fig_dir = fullfile(pwd, 'figuras');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

estrategias = [6, 7, 8];
nombres_est = {'DE/best/1/bin (6)', 'DE/rand/1/bin (7)', 'DE/rand-to-best/1/bin (8)'};
colores_est = [0.85 0.33 0.10; 0.00 0.45 0.74; 0.13 0.60 0.25];

VTR     = 1e-6;
D       = 3;
NP      = 30;
itermax = 25;
F_de    = 0.7;
CR      = 0.8;
refresh = 5;

cfg = struct('p', p, 'cost_type', 'MULTI', 'use_simulink', use_simulink, ...
             'lb', p.lb, 'ub', p.ub);

fig = figure('Color', 'w', 'Position', [100 100 840 460]);
hold on; grid on;

fprintf('====================================================================================\n');
fprintf('  COMPARATIVA DE ESTRATEGIAS DE - WATER-TANK (coste MULTI, use_simulink = %d)\n', use_simulink);
fprintf('====================================================================================\n');
fprintf('%-26s | %7s %7s %7s | %8s %7s %6s\n', ...
    'Estrategia', 'Kp', 'Ki', 'Kd', 'Coste', 'nfeval', 't(s)');
fprintf('------------------------------------------------------------------------------------\n');

for s = 1:numel(estrategias)
    tracklsq_watertank('reset');
    rng(42);
    t0 = tic;
    [x_opt, f_opt, nf] = devec3('tracklsq_watertank', VTR, D, p.XVmin, p.XVmax, ...
                                cfg, NP, itermax, F_de, CR, estrategias(s), refresh);
    elapsed = toc(t0);
    h = tracklsq_watertank('history');

    fprintf('%-26s | %7.3f %7.3f %7.3f | %8.4f %7d %6.1f\n', ...
        nombres_est{s}, x_opt(1), x_opt(2), x_opt(3), f_opt, nf, elapsed);

    n_gen = floor(numel(h.best_cost) / NP);
    if n_gen >= 1
        gens = 0:(n_gen - 1);
        bc_gen = h.best_cost((1:n_gen) * NP);
        plot(gens, bc_gen, '-o', 'Color', colores_est(s,:), ...
            'LineWidth', 1.8, 'MarkerSize', 4, 'DisplayName', nombres_est{s});
    end
end
fprintf('------------------------------------------------------------------------------------\n');

xlabel('Generacion');
ylabel('Mejor coste MULTI');
title('Comparativa de convergencia por estrategia de Differential Evolution (watertank)');
legend('Location', 'best');

out_path = fullfile(fig_dir, '04_comparativa_estrategias_de.png');
try
    exportgraphics(fig, out_path, 'Resolution', 150);
catch
    saveas(fig, out_path);
end
fprintf('Figura guardada en: %s\n', out_path);
