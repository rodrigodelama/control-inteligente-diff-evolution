# Control Inteligente — Sintonización de PID con Differential Evolution

[![Open in MATLAB Online](https://www.mathworks.com/images/responsive/global/open-in-matlab-online.svg)](https://matlab.mathworks.com/open/github/v1?repo=rodrigodelama/control-inteligente-diff-evolution)

Repositorio del proyecto de la asignatura **Control Inteligente** (Máster en Robótica y Automatización). Contiene dos implementaciones completas e independientes en **MATLAB + Simulink** utilizando el algoritmo [`devec3.m`](examples/PID3_Diff_Evol/devec3.m) proporcionado por el profesor **sin modificarlo**.

---

## Estructura del repositorio

```text
control-inteligente-diff-evolution/
├── 02_brazo_dc_pid_de/     # [PRINCIPAL] Brazo robótico 1 GDL con motor DC bajo gravedad
├── 01_watertank_pid_de/    # [RESPALDO]  Tanque de agua no lineal (MathWorks watertank)
├── third_party/ypea/       # [LIBRERÍA]  YPEA v2.2.0 core (MIT) + setup_ypea.m
└── examples/               # Archivos originales del profesor y memoria de ejemplo (intactos)
```

---

## Comparativa de ambos proyectos

| Característica | [`02_brazo_dc_pid_de/`](02_brazo_dc_pid_de/README.md) *(Recomendado)* | [`01_watertank_pid_de/`](01_watertank_pid_de/README.md) *(Respaldo)* |
| :--- | :--- | :--- |
| **Planta física** | Motor DC + brazo rígido 1 GDL bajo gravedad | Tanque de agua con descarga $\sqrt{H}$ (`watertank`) |
| **No linealidad** | $\sin\theta$ + saturación $\pm 24\text{ V}$ + equilibrio inestable en $180^\circ$ | $\sqrt{H}$ + saturación $[0, 5]\text{ V}$ |
| **Orden / Estados** | 3.er orden (corriente $i$, velocidad $\omega$, ángulo $\theta$) | 1.er orden (altura $H$) |
| **Baselines** | PID linealizado en $\theta_0 = 0$ | PI por defecto de MathWorks + PI linealizado en $H = 10\text{ m}$ |
| **Costes DE** | `IAE`, `ITAE`, `MULTI` ($IAE + w_u E_u + w_{os} OS$) | `IAE`, `ITAE`, `MULTI` ($IAE + w_u E_u + w_{os} OS$) |
| **Prueba de robustez** | $+50\,\%$ de masa en la punta + par externo $\tau_d$ | Fuga externa + válvula de salida $+25\,\%$ |
| **Simulación dual** | Simulink (`.slx` autogenerado) y `ode45` puro | Simulink (`.slx` autogenerado) y `ode45` puro |
| **Extra** | Instantáneas 2D del brazo + nota de equivalencia Simscape | Script bonus sobre el modelo oficial `watertank` |

---

## Progresión experimental (scripts aislados para la memoria LaTeX)

Cada etapa vive en scripts independientes para preservar los resultados previos y contar la evolución de ingeniería paso a paso:

1. **Etapa 1 — Línea base y primer DE** *(ya ejecutada y guardada en `.mat`/`.png`)*:
   - `run_brazo_dc_de.m` / `run_watertank_de.m` (con `devec3.m` intacto).
2. **Etapa 2 — Refinamiento tras diagnóstico de las gráficas**:
   - `02_brazo_dc_pid_de/exp2_refinamiento_control_brazo.m`: penalización de variación total `TV(u)` para reducir el *ringing* de tensión, optimización 4D del filtro derivativo `N` y feedforward gravitatorio $k_{\text{ff}}\sin\theta$.
   - `01_watertank_pid_de/exp2_refinamiento_watertank.m`: baseline lineal justo (`wc = 0.4 rad/s`), diagnóstico de *chattering* bajo rizado de sensor de 1 cm y comparativa `PID + TV` vs `PI + TV` (2D).
3. **Etapa 3 — Benchmark multi-algoritmo con YPEA v2.2.0 + Frente de Pareto NSGA-II**:
   - `02_brazo_dc_pid_de/exp3_ypea_benchmark_brazo.m` y `01_watertank_pid_de/exp3_ypea_benchmark_watertank.m`: comparan `devec3.m` del profesor frente a `ypea.DE`, `ypea.LSHADE`, `ypea.PSO`, `ypea.GA`, `ypea.TLBO` y `ypea.CMAES` bajo el mismo presupuesto (`max_nfe = 750`, 5 semillas), validando los ganadores en Simulink (sin modificar los `.slx`), y trazan el frente de Pareto con `ypea.NSGAII`.
4. **Etapa 4 — Laboratorio de sensibilidad de `devec3.m`**:
   - `02_brazo_dc_pid_de/exp4_sensibilidad_de_brazo.m`: barrido `F × CR` (mapa de calor) y comparativa de estrategias binomiales `6..10`.

---

## Inicio rápido en MATLAB

### Opción principal — Brazo robótico DC
```matlab
cd 02_brazo_dc_pid_de
run_brazo_dc_de                  % Etapa 1: modelo .slx, DE base y figuras 01-04
exp2_refinamiento_control_brazo  % Etapa 2: TV(u), filtro N y feedforward gravitatorio
exp3_ypea_benchmark_brazo        % Etapa 3: benchmark YPEA v2 (7 alg.) + NSGA-II Pareto
exp4_sensibilidad_de_brazo       % Etapa 4: heatmap F x CR y estrategias 6..10
```

### Opción de respaldo — Tanque de agua (`watertank`)
```matlab
cd 01_watertank_pid_de
run_watertank_de                 % Etapa 1: modelo .slx, DE base y figuras 01-03
exp2_refinamiento_watertank      % Etapa 2: chattering, baseline justo y PI vs PID
exp3_ypea_benchmark_watertank    % Etapa 3: benchmark YPEA v2 (7 alg.) + NSGA-II Pareto
run_watertank_oficial_de         % Opcional: requiere Simulink Control Design
```

> **Consejo:** los scripts `exp2_*`, `exp3_*` y `exp4_*` optimizan sobre `ode45` (muy rápido en MATLAB Online) y validan automáticamente los controladores ganadores dentro del `.slx` original **sin guardarlo ni sobrescribir resultados previos**.
>
> **Nota (MATLAB Online):** el botón *Open in MATLAB Online* funciona con repositorios públicos. Mientras el repositorio sea privado, clónalo desde MATLAB Online en *Home → New → Project → From Git*.

---

## Requisitos y créditos

- **MATLAB + Simulink base** (sin dependencias obligatorias de toolboxes adicionales; YPEA v2.2.0 core viene incluido en `third_party/ypea/` bajo licencia MIT).
- *Control System Toolbox* (opcional): si está instalado se usa `pidtune` para los baselines linealizados; en caso contrario se usa un respaldo analítico.
- *Simulink Control Design* (opcional): únicamente para `01_watertank_pid_de/run_watertank_oficial_de.m`.
- **YPEA**: Mostapha Kalami Heris, *YPEA: Yarpiz Evolutionary Algorithms for MATLAB*, v2.2.0, 2026 (MIT). DOI: `10.5281/zenodo.24840979`.
