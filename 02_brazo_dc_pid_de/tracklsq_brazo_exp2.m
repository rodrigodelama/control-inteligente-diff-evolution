function F = tracklsq_brazo_exp2(x, cfg)
% TRACKLSQ_BRAZO_EXP2 Funcion de coste suavizada (con TV(u)) para devec3
% sobre el brazo robotico DC en los experimentos independientes 2 y 4.
%
% Soporta tres modos de llamada:
%   tracklsq_brazo_exp2('reset')       -> Reinicia historial interno
%   h = tracklsq_brazo_exp2('history') -> Devuelve historial de evaluaciones
%   F = tracklsq_brazo_exp2(x, cfg)    -> Evalua vector candidato x
%
% Coste (con penalizacion de esfuerzo y variacion total TV):
%   F = IAE + 0.0015*E_u + 0.008*TV + 8.0*OS_max

persistent hist_cost hist_x
if isempty(hist_cost)
    hist_cost = [];
    hist_x    = {};
end

if nargin == 1 && (ischar(x) || isstring(x))
    cmd = lower(char(x));
    switch cmd
        case 'reset'
            hist_cost = [];
            hist_x    = {};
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
            error('tracklsq_brazo_exp2: comando desconocido "%s".', cmd);
    end
end

PENALIZACION = 1e9;
if any(~isfinite(x)) || any(x < cfg.lb) || any(x > cfg.ub)
    F = PENALIZACION;
    hist_cost(end+1, 1) = F; %#ok<AGROW>
    hist_x{end+1, 1}    = x; %#ok<AGROW>
    return;
end

try
    [t, ref, theta, u, TV] = sim_brazo_dc_ext(x, cfg.p, cfg.mode);
catch
    F = PENALIZACION;
    hist_cost(end+1, 1) = F; %#ok<AGROW>
    hist_x{end+1, 1}    = x; %#ok<AGROW>
    return;
end

if isempty(t) || t(end) < 0.99 * cfg.p.Tsim || ...
        any(~isfinite(theta)) || any(~isfinite(u)) || ~isfinite(TV) || ...
        max(abs(theta)) > 50
    F = PENALIZACION;
    hist_cost(end+1, 1) = F; %#ok<AGROW>
    hist_x{end+1, 1}    = x; %#ok<AGROW>
    return;
end

e = ref - theta;
IAE = trapz(t, abs(e));
E_u = trapz(t, u.^2);
OS_frac = max_sobreoscilacion_tramos(t, theta, cfg.p.step_times, ...
                                     cfg.p.step_vals, cfg.p.theta0);

F = IAE + 0.0015 * E_u + 0.008 * TV + 8.0 * OS_frac;
if ~isfinite(F)
    F = PENALIZACION;
end

hist_cost(end+1, 1) = F; %#ok<AGROW>
hist_x{end+1, 1}    = x; %#ok<AGROW>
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
