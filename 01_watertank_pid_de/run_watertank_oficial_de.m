%% run_watertank_oficial_de.m
% Script bonus: ejecuta devec3 directamente sobre una copia editable del
% modelo oficial "watertank" de MathWorks (requiere Simulink Control Design).
%
% Si no dispones de Simulink Control Design, utiliza run_watertank_de.m,
% que construye el mismo sistema no lineal con bloques estandar de Simulink.

clear; clc; close all;

script_dir = fileparts(mfilename('fullpath'));
if ~isempty(script_dir)
    cd(script_dir);
end

if exist('watertank', 'file') ~= 4 && exist('watertank', 'file') ~= 2
    fprintf('El modelo oficial "watertank" de MathWorks no esta disponible en esta instalacion.\n');
    fprintf('(Requiere Simulink Control Design).\n');
    fprintf('Ejecuta en su lugar: run_watertank_de\n');
    return;
end

copy_name = 'watertank_oficial_copy';
copy_path = fullfile(pwd, [copy_name '.slx']);

if bdIsLoaded(copy_name)
    close_system(copy_name, 0);
end
if exist(copy_path, 'file')
    delete(copy_path);
end

% Cargar modelo oficial y guardar copia local editable
load_system('watertank');
save_system('watertank', copy_path);
close_system('watertank', 0);
load_system(copy_name);

% Anadir bloques To Workspace para leer referencia y nivel del tanque
try
    add_block('simulink/Sinks/To Workspace', [copy_name '/TW_H'], ...
        'Position', [520, 175, 600, 205], ...
        'VariableName', 'tw_H', ...
        'SaveFormat', 'Structure With Time', ...
        'MaxDataPoints', 'inf');
    add_line(copy_name, 'Water-Tank System/1', 'TW_H/1', 'autorouting', 'on');

    add_block('simulink/Sinks/To Workspace', [copy_name '/TW_Href'], ...
        'Position', [180, 175, 260, 205], ...
        'VariableName', 'tw_Href', ...
        'SaveFormat', 'Structure With Time', ...
        'MaxDataPoints', 'inf');
    add_line(copy_name, 'Desired Water Level/1', 'TW_Href/1', 'autorouting', 'on');
catch ME
    warning('No se pudieron anadir los bloques To Workspace automaticamente: %s', ME.message);
    fprintf('Alternativa recomendada: ejecuta run_watertank_de.m\n');
    return;
end

% Configurar tiempo de simulacion y salida unica
Tsim = 50;
set_param(copy_name, 'StopTime', num2str(Tsim), 'ReturnWorkspaceOutputs', 'on');
save_system(copy_name, copy_path);

% Parametros de DE para optimizar el bloque PI [P, I] (D=0) del modelo oficial
VTR      = 1e-6;
D        = 2;
XVmin    = [0.1, 0.0];
XVmax    = [10.0, 2.0];
NP       = 20;
itermax  = 15;
F_de     = 0.7;
CR       = 0.8;
strategy = 7;
refresh  = 5;

y_cfg = struct('mdl', copy_name, 'Tsim', Tsim);

% Evaluar controlador original
out0 = sim(copy_name, 'StopTime', num2str(Tsim), 'ReturnWorkspaceOutputs', 'on');
sH0 = out0.get('tw_H');
sR0 = out0.get('tw_Href');
IAE0 = trapz(sH0.time, abs(sR0.signals.values - sH0.signals.values));
fprintf('PI original de MathWorks -> IAE = %.4f\n', IAE0);

% Optimizar con devec3 usando una funcion local envolvente no posible como string
% en versiones antiguas; por eso generamos un wrapper temporal en el mismo directorio.
wrapper_file = fullfile(pwd, 'coste_watertank_oficial_tmp.m');
fid = fopen(wrapper_file, 'w');
fprintf(fid, 'function F = coste_watertank_oficial_tmp(pi_vec, cfg)\n');
fprintf(fid, 'if any(~isfinite(pi_vec)) || any(pi_vec < [0, 0]) || any(pi_vec > [20, 5])\n');
fprintf(fid, '    F = 1e9; return;\n');
fprintf(fid, 'end\n');
fprintf(fid, 'try\n');
fprintf(fid, '    set_param([cfg.mdl ''/PID Controller''], ''P'', num2str(pi_vec(1), 10));\n');
fprintf(fid, '    set_param([cfg.mdl ''/PID Controller''], ''I'', num2str(pi_vec(2), 10));\n');
fprintf(fid, '    out = sim(cfg.mdl, ''StopTime'', num2str(cfg.Tsim), ''ReturnWorkspaceOutputs'', ''on'');\n');
fprintf(fid, '    sH = out.get(''tw_H'');\n');
fprintf(fid, '    sR = out.get(''tw_Href'');\n');
fprintf(fid, '    t = sH.time(:);\n');
fprintf(fid, '    H = sH.signals.values(:);\n');
fprintf(fid, '    R = interp1(sR.time(:), sR.signals.values(:), t, ''previous'', ''extrap'');\n');
fprintf(fid, '    if isempty(t) || t(end) < 0.99*cfg.Tsim || any(~isfinite(H))\n');
fprintf(fid, '        F = 1e9; return;\n');
fprintf(fid, '    end\n');
fprintf(fid, '    F = trapz(t, abs(R - H));\n');
fprintf(fid, 'catch\n');
fprintf(fid, '    F = 1e9;\n');
fprintf(fid, 'end\n');
fprintf(fid, 'end\n');
fclose(fid);
rehash;

cleanup_obj = onCleanup(@() borrar_si_existe(wrapper_file));

rng(42);
[x_opt, f_opt, nf] = devec3('coste_watertank_oficial_tmp', VTR, D, XVmin, XVmax, ...
                            y_cfg, NP, itermax, F_de, CR, strategy, refresh);

fprintf('PI optimizado con DE -> Kp = %.4f, Ki = %.4f | IAE = %.4f (nfeval=%d)\n', ...
    x_opt(1), x_opt(2), f_opt, nf);

% Aplicar y comparar graficamente
set_param([copy_name '/PID Controller'], 'P', num2str(x_opt(1), 10));
set_param([copy_name '/PID Controller'], 'I', num2str(x_opt(2), 10));
save_system(copy_name, copy_path);
out1 = sim(copy_name, 'StopTime', num2str(Tsim), 'ReturnWorkspaceOutputs', 'on');
sH1 = out1.get('tw_H');

figure('Color', 'w'); hold on; grid on;
plot(sR0.time, sR0.signals.values, 'k:', 'LineWidth', 1.6, 'DisplayName', 'Referencia');
plot(sH0.time, sH0.signals.values, '--', 'LineWidth', 1.5, 'DisplayName', sprintf('PI MathWorks (IAE=%.2f)', IAE0));
plot(sH1.time, sH1.signals.values, '-', 'LineWidth', 2.0, 'DisplayName', sprintf('PI + DE (IAE=%.2f)', f_opt));
xlabel('Tiempo [s]');
ylabel('Nivel H [m]');
title('Modelo oficial watertank de MathWorks: PI original vs DE');
legend('Location', 'best');

function borrar_si_existe(fpath)
if exist(fpath, 'file')
    delete(fpath);
end
end
