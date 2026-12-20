function F = tracklsq_watertank_exp2(x, cfg)
% TRACKLSQ_WATERTANK_EXP2 Funcion de coste suavizada (con TV(u) bajo rizado
% de sensor de 1 cm) para devec3 sobre el tanque no lineal en Etapas 2 y 3.
%
% Soporta tres modos de llamada:
%   tracklsq_watertank_exp2('reset')       -> Reinicia historial interno
%   h = tracklsq_watertank_exp2('history') -> Devuelve historial de evaluaciones
%   F = tracklsq_watertank_exp2(x, cfg)    -> Evalua candidato x
%
% Modos (cfg.mode):
%   'PID_TV' -> x = [Kp, Ki, Kd] (3D)
%   'PI_TV'  -> x = [Kp, Ki]     (2D, fuerza Kd = 0)
%
% Coste: F = IAE + 0.08*E_u + 0.12*TV + 80.0*OS_max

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
            error('tracklsq_watertank_exp2: comando desconocido "%s".', cmd);
    end
end

PENALIZACION = 1e9;
if any(~isfinite(x)) || any(x < cfg.lb) || any(x > cfg.ub)
    F = PENALIZACION;
    hist_cost(end+1, 1) = F; %#ok<AGROW>
    hist_x{end+1, 1}    = x; %#ok<AGROW>
    return;
end

switch upper(char(cfg.mode))
    case 'PID_TV'
        pid = [x(1), x(2), x(3)];
    case 'PI_TV'
        pid = [x(1), x(2), 0.0];
    otherwise
        error('tracklsq_watertank_exp2: modo desconocido "%s".', char(cfg.mode));
end

ripple_amp = 0.01;
if isfield(cfg, 'ripple_amp')
    ripple_amp = cfg.ripple_amp;
end

try
    [t, ref, H, u, TV] = sim_watertank_ext(pid, cfg.p, ripple_amp);
catch
    F = PENALIZACION;
    hist_cost(end+1, 1) = F; %#ok<AGROW>
    hist_x{end+1, 1}    = x; %#ok<AGROW>
    return;
end

if isempty(t) || t(end) < 0.99 * cfg.p.Tsim || ...
        any(~isfinite(H)) || any(~isfinite(u)) || ~isfinite(TV) || max(abs(H)) > 100
    F = PENALIZACION;
    hist_cost(end+1, 1) = F; %#ok<AGROW>
    hist_x{end+1, 1}    = x; %#ok<AGROW>
    return;
end

IAE = trapz(t, abs(ref - H));
E_u = trapz(t, u.^2);
OS_frac = max_sobreoscilacion_tramos(t, H, cfg.p.step_times, cfg.p.step_vals, cfg.p.H0);

F = IAE + 0.08 * E_u + 0.12 * TV + 80.0 * OS_frac;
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
