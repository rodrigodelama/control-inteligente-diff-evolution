function F = tracklsq_brazo_dc(pid, cfg)
% TRACKLSQ_BRAZO_DC Funcion de coste para devec3 sobre el brazo robotico DC.
%
% Soporta tres modos de llamada:
%   tracklsq_brazo_dc('reset')       -> Reinicia el historial interno
%   h = tracklsq_brazo_dc('history') -> Devuelve historial de evaluaciones
%   F = tracklsq_brazo_dc(pid, cfg)  -> Evalua candidato [Kp, Ki, Kd]
%
% Tipos de funcion de coste (cfg.cost_type):
%   'IAE'   : Integral del valor absoluto del error
%   'ITAE'  : Integral del tiempo relativo por valor absoluto del error
%   'MULTI' : IAE + peso*energia(u) + penalizacion por sobreoscilacion

persistent hist_cost hist_x
if isempty(hist_cost)
    hist_cost = [];
    hist_x    = zeros(0, 3);
end

% --- Modos de control para registrar convergencia sin tocar devec3.m ---
if nargin == 1 && (ischar(pid) || isstring(pid))
    cmd = lower(char(pid));
    switch cmd
        case 'reset'
            hist_cost = [];
            hist_x    = zeros(0, 3);
            F = [];
            return;
        case 'history'
            h.cost   = hist_cost;
            h.x      = hist_x;
            h.nfeval = numel(hist_cost);
            if isempty(hist_cost)
                h.best_cost = [];
            else
                bc = zeros(size(hist_cost));
                bc(1) = hist_cost(1);
                for k = 2:numel(hist_cost)
                    bc(k) = min(bc(k-1), hist_cost(k));
                end
                h.best_cost = bc;
            end
            F = h;
            return;
        otherwise
            error('tracklsq_brazo_dc: comando desconocido "%s".', cmd);
    end
end

% --- Validacion de cotas duras ---
PENALIZACION = 1e9;
if any(~isfinite(pid)) || any(pid < cfg.lb) || any(pid > cfg.ub)
    F = PENALIZACION;
    hist_cost(end+1, 1) = F; %#ok<AGROW>
    hist_x(end+1, :)    = pid(1:3); %#ok<AGROW>
    return;
end

Kp = pid(1);
Ki = pid(2);
Kd = pid(3);

% --- Simulacion (Simulink o MATLAB ode45 equivalente) ---
try
    if cfg.use_simulink
        mdl = cfg.p.mdl;
        set_param([mdl '/Controller'], 'P', num2str(Kp, 10));
        set_param([mdl '/Controller'], 'I', num2str(Ki, 10));
        set_param([mdl '/Controller'], 'D', num2str(Kd, 10));
        out = sim(mdl, 'StopTime', num2str(cfg.p.Tsim), ...
            'ReturnWorkspaceOutputs', 'on');
        s = out.get('simout');
        t    = s.time(:);
        vals = s.signals.values;
        ref   = vals(:, 1);
        theta = vals(:, 2);
        u     = vals(:, 3);
    else
        [t, ref, theta, u] = sim_brazo_dc_ode(pid, cfg.p);
    end
catch
    F = PENALIZACION;
    hist_cost(end+1, 1) = F; %#ok<AGROW>
    hist_x(end+1, :)    = pid(1:3); %#ok<AGROW>
    return;
end

% --- Verificacion de validez numerica y terminacion completa ---
if isempty(t) || t(end) < 0.99 * cfg.p.Tsim || ...
        any(~isfinite(theta)) || any(~isfinite(u)) || max(abs(theta)) > 50
    F = PENALIZACION;
    hist_cost(end+1, 1) = F; %#ok<AGROW>
    hist_x(end+1, :)    = pid(1:3); %#ok<AGROW>
    return;
end

% --- Calculo de la funcion de coste ---
e = ref - theta;
IAE = trapz(t, abs(e));

switch upper(cfg.cost_type)
    case 'IAE'
        F = IAE;

    case 'ITAE'
        t_seg = tiempo_relativo_escalon(t, cfg.p.step_times);
        F = trapz(t, t_seg .* abs(e));

    case 'MULTI'
        E_u = trapz(t, u.^2);
        OS_frac = max_sobreoscilacion_tramos(t, theta, cfg.p.step_times, ...
                                             cfg.p.step_vals, cfg.p.theta0);
        F = IAE + 0.0015 * E_u + 8.0 * OS_frac;

    otherwise
        error('tracklsq_brazo_dc: tipo de coste desconocido "%s".', cfg.cost_type);
end

if ~isfinite(F)
    F = PENALIZACION;
end

hist_cost(end+1, 1) = F; %#ok<AGROW>
hist_x(end+1, :)    = pid(1:3); %#ok<AGROW>
end

function t_seg = tiempo_relativo_escalon(t, step_times)
t_seg = zeros(size(t));
for k = 1:numel(t)
    t0 = step_times(1);
    for j = 1:numel(step_times)
        if t(k) >= step_times(j)
            t0 = step_times(j);
        end
    end
    t_seg(k) = t(k) - t0;
end
end

function os_max = max_sobreoscilacion_tramos(t, y, step_times, step_vals, y0)
os_max = 0.0;
n_seg = numel(step_times);
for j = 1:n_seg
    t_ini = step_times(j);
    if j < n_seg
        t_fin = step_times(j+1);
    else
        t_fin = t(end);
    end
    if j == 1
        y_prev = y0;
    else
        y_prev = step_vals(j-1);
    end
    y_ref = step_vals(j);
    amp = y_ref - y_prev;
    idx = (t >= t_ini) & (t <= t_fin);
    if any(idx) && abs(amp) > 1e-6
        y_seg = y(idx);
        if amp > 0
            os_j = max(0.0, (max(y_seg) - y_ref) / amp);
        else
            os_j = max(0.0, (y_ref - min(y_seg)) / abs(amp));
        end
        if os_j > os_max
            os_max = os_j;
        end
    end
end
end
