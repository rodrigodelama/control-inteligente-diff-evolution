function m = calcular_metricas(t, ref, y, u, step_times, y0_first, ref_first)
% CALCULAR_METRICAS Calcula indices de desempeno temporal y energetico.
%
% Entradas:
%   t          - Vector de tiempo [s]
%   ref        - Senal de referencia
%   y          - Salida controlada
%   u          - Accion de control aplicada (saturada)
%   step_times - Instantes de inicio de cada escalon (p. ej. [0 60 120])
%   y0_first   - Valor inicial antes del primer escalon
%   ref_first  - Valor objetivo del primer escalon

t   = t(:);
ref = ref(:);
y   = y(:);
u   = u(:);

e = ref - y;

% Indices integrales de error y esfuerzo de control
m.IAE = trapz(t, abs(e));
m.ISE = trapz(t, e.^2);
m.E_u = trapz(t, u.^2);

% ITAE relativo al inicio de cada escalon
t_seg = zeros(size(t));
if nargin < 5 || isempty(step_times)
    t_seg = t;
else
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
m.ITAE = trapz(t, t_seg .* abs(e));

% Metricas sobre el primer escalon
if nargin >= 7 && ~isempty(step_times)
    if numel(step_times) >= 2
        idx1 = t >= step_times(1) & t <= step_times(2);
    else
        idx1 = t >= step_times(1);
    end
    t1 = t(idx1);
    y1 = y(idx1);
    amp = ref_first - y0_first;
    if abs(amp) > 1e-9
        if amp > 0
            os_frac = max(0, (max(y1) - ref_first) / amp);
        else
            os_frac = max(0, (ref_first - min(y1)) / abs(amp));
        end
        m.OS_pct = 100 * os_frac;

        band = 0.02 * abs(amp);
        out_idx = find(abs(y1 - ref_first) > band, 1, 'last');
        if isempty(out_idx)
            m.Ts = 0.0;
        elseif out_idx == numel(t1)
            m.Ts = t1(end) - step_times(1);
        else
            m.Ts = t1(out_idx + 1) - step_times(1);
        end
    else
        m.OS_pct = 0.0;
        m.Ts = 0.0;
    end
else
    m.OS_pct = NaN;
    m.Ts = NaN;
end

% Error en regimen permanente final
m.ess = abs(e(end));
end
