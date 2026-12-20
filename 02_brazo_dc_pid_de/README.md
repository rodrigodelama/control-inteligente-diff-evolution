# Control PID de un brazo robótico de 1 GDL con motor DC usando Differential Evolution

[![Open in MATLAB Online](https://www.mathworks.com/images/responsive/global/open-in-matlab-online.svg)](https://matlab.mathworks.com/open/github/v1?repo=rodrigodelama/control-inteligente-diff-evolution&file=02_brazo_dc_pid_de/run_brazo_dc_de.m)

Proyecto principal para la asignatura **Control Inteligente** (Máster en Robótica y Automatización). Optimiza las ganancias de un controlador PID paralelo con filtro derivativo y anti-windup mediante el algoritmo `devec3.m` (Storn & Price) proporcionado por el profesor, **sin modificarlo**.

---

## 1. Modelo físico no lineal

El sistema representa una articulación robótica de 1 grado de libertad (eslabón rígido de longitud $L = 0.50\text{ m}$ y masa $m = 0.8\text{ kg}$ bajo gravedad) accionada por un motor DC con saturación de tensión:

- **Ecuación eléctrica (armadura):**
  $$L_a \frac{di}{dt} = u - R_a i - K_e \omega, \qquad u \in [-24,\; 24]\text{ V}$$

- **Ecuación mecánica (brazo bajo gravedad):**
  $$J_{\text{eq}} \frac{d^2\theta}{dt^2} + b\dot{\theta} + m g l \sin(\theta) = K_t i - \tau_d$$

donde $\theta = 0$ corresponde al brazo colgando hacia abajo, $\theta = 90^\circ$ ($\pi/2$) al par gravitatorio máximo y $\theta = 180^\circ$ ($\pi$) al equilibrio invertido inestable.

### Parámetros nominales ([brazo_dc_params.m](brazo_dc_params.m))

| Parámetro | Valor | Descripción |
| :--- | :--- | :--- |
| $R_a$ | `2.0` Ω | Resistencia de armadura |
| $L_a$ | `0.05` H | Inductancia de armadura |
| $K_t$, $K_e$ | `0.5` | Constantes de par y FEM |
| $m_{\text{arm}}$ | `0.8` kg (`1.2` kg en robustez) | Masa del brazo / carga |
| $L_{\text{arm}}$, $l_{\text{arm}}$ | `0.50` m, `0.25` m | Longitud total y al CdM |
| $J_{\text{eq}}$ | `0.080` kg·m² | Inercia total rotor + eslabón |
| $b_{\text{visc}}$ | `0.15` N·m·s/rad | Fricción viscosa |
| $V_{\max}$ | `24.0` V | Saturación de tensión |

---

## 2. Estructura de archivos

| Archivo | Descripción |
| :--- | :--- |
| `devec3.m` | Copia **exacta e intacta** de `examples/PID3_Diff_Evol/devec3.m`. |
| `brazo_dc_params.m` | Parámetros físicos, referencias, cotas DE y escenario de robustez. |
| `crear_modelo_brazo_dc.m` | Genera programáticamente `brazo_dc_de.slx` con bloques estándar de Simulink. |
| `sim_brazo_dc_ode.m` | Simulador equivalente en MATLAB puro (`ode45`) para ejecución rápida o sin Simulink. |
| `calcular_metricas.m` | Calcula `IAE`, `ITAE`, `ISE`, energía `E_u`, sobreoscilación `OS%`, `Ts` y `ess`. |
| `tracklsq_brazo_dc.m` | Función de coste compatible con `devec3` con registro de convergencia (`'reset'`/`'history'`). |
| `run_brazo_dc_de.m` | **Etapa 1**: valida Simulink vs `ode45`, optimiza 3 costes, prueba robustez y exporta `01`–`04`. |
| `comparar_estrategias_de.m` | Comparativa básica de estrategias `6`, `7` y `8` de `devec3`. |
| `sim_brazo_dc_ext.m` | Simulador `ode45` extendido para `PID`, `PID_N` (4D), `PID_GFF` (4D) y `TV(u)`. |
| `tracklsq_brazo_exp2.m` | Función de coste suavizada (`IAE + 0.0015·E_u + 0.008·TV + 8·OS`) para `devec3`. |
| `exp2_refinamiento_control_brazo.m` | **Etapa 2** (aislado): reduce *ringing* con `TV(u)`, optimiza `N` y feedforward gravitatorio $k_{\text{ff}}\sin\theta$. |
| `exp3_ypea_benchmark_brazo.m` | **Etapa 3** (aislado): benchmark YPEA v2 (`devec3`, `DE`, `L-SHADE`, `PSO`, `GA`, `TLBO`, `CMA-ES`) + Pareto `NSGA-II`. |
| `exp4_sensibilidad_de_brazo.m` | **Etapa 4** (aislado): mapa de calor `F × CR` y comparativa de estrategias binomiales `6..10`. |

---

## 3. Cómo ejecutarlo en MATLAB

```matlab
cd 02_brazo_dc_pid_de
run_brazo_dc_de                  % Etapa 1 (resultados ya generados)
exp2_refinamiento_control_brazo  % Etapa 2: TV(u), filtro N y feedforward gravitatorio
exp3_ypea_benchmark_brazo        % Etapa 3: YPEA v2 (7 algoritmos, 5 semillas) + NSGA-II
exp4_sensibilidad_de_brazo       % Etapa 4: sensibilidad F x CR y estrategias 6..10
```

- **Aislamiento total**: los scripts `exp2_*`, `exp3_*` y `exp4_*` guardan resultados y figuras propios (`resultados_exp*.mat` y `figuras/exp*`) sin modificar `resultados_brazo_dc.mat` ni `brazo_dc_de.slx`.
- **Sin dependencias extra**: solo requiere MATLAB y Simulink base (YPEA v2.2.0 MIT incluido en `../third_party/ypea/`).
- **Figuras generadas** en `figuras/`:
  - Etapa 1: `01_respuesta_nominal.png`, `02_convergencia_de.png`, `03_robustez_carga_perturbacion.png`, `04_trayectoria_brazo_2d.png`.
  - Etapa 2: `exp2_01_suavizado_y_feedforward.png`, `exp2_02_robustez_refinada.png`.
  - Etapa 3: `exp3_01_ypea_convergencia_nfe.png`, `exp3_02_ypea_boxplot_estadistico.png`, `exp3_03_ypea_pareto_nsga2.png`.
  - Etapa 4: `exp4_01_heatmap_F_CR.png`, `exp4_02_estrategias_devec3.png`.

---

## 4. Equivalencia en Simscape

El subsistema `Planta_Brazo_DC` está construido con bloques estándar de Simulink para no depender de licencias de Simscape, pero su equivalencia física directa en Simscape (estilo `examples/MassSpringDamperPID/sscMassSpringDamper2.slx`) consiste en conectar:

1. **Parte eléctrica**: `Controlled Voltage Source` → `Resistor` ($R_a$) → `Inductor` ($L_a$) → `Rotational Electromechanical Converter` ($K_t = K_e$) → `Electrical Reference`.
2. **Parte mecánica**: `Rotational Electromechanical Converter` → `Inertia` ($J_{\text{eq}}$) + `Rotational Damper` ($b$) + fuente de par gravitatorio ($-mgl\sin\theta$) → `Ideal Rotational Motion Sensor` → `Mechanical Rotational Reference`.
