# Control PID del tanque de agua no lineal (`watertank`) con Differential Evolution

[![Open in MATLAB Online](https://www.mathworks.com/images/responsive/global/open-in-matlab-online.svg)](https://matlab.mathworks.com/open/github/v1?repo=rodrigodelama/control-inteligente-diff-evolution&file=01_watertank_pid_de/run_watertank_de.m)

Proyecto de respaldo para la asignatura **Control Inteligente** (Máster en Robótica y Automatización), basado en el modelo clásico [`watertank` de MathWorks](https://es.mathworks.com/help/slcontrol/ug/watertank-simulink-model.html). Utiliza el algoritmo `devec3.m` del profesor **sin modificarlo**.

---

## 1. Modelo físico no lineal

El agua entra al tanque con un caudal proporcional a la tensión aplicada a la bomba ($V$) y sale por el fondo con caudal proporcional a la raíz cuadrada de la altura ($H$):

$$A \frac{dH}{dt} = b V - a \sqrt{H} - q_{\text{fuga}}, \qquad V \in [0,\; 5]\text{ V}$$

### Parámetros oficiales ([watertank_params.m](watertank_params.m))

| Parámetro | Valor | Descripción |
| :--- | :--- | :--- |
| $A_{\text{tank}}$ | `20.0` m² | Área transversal del tanque |
| $b_{\text{tank}}$ | `5.0` m³/(s·V) | Constante de caudal de entrada |
| $a_{\text{tank}}$ | `2.0` m²·⁵/s (`2.5` en robustez) | Constante de caudal de salida |
| $H_0$ | `1.0` m | Altura inicial del nivel de agua |
| $V_{\max}$ | `5.0` V | Saturación de la bomba |
| PI MathWorks | `Kp = 1.59934`, `Ki = 0.079967` | Ganancias originales de referencia |

---

## 2. Estructura de archivos

| Archivo | Descripción |
| :--- | :--- |
| `devec3.m` | Copia **exacta e intacta** de `examples/PID3_Diff_Evol/devec3.m`. |
| `watertank_params.m` | Parámetros físicos oficiales de MathWorks, referencias y cotas DE. |
| `crear_modelo_watertank.m` | Genera `watertank_de.slx` con bloques estándar de Simulink (sin dependencias extra). |
| `sim_watertank_ode.m` | Simulador equivalente en MATLAB puro (`ode45`). |
| `calcular_metricas.m` | Calcula `IAE`, `ITAE`, `ISE`, energía `E_u`, `OS%`, `Ts` y `ess`. |
| `tracklsq_watertank.m` | Función de coste compatible con `devec3` con registro de convergencia. |
| `run_watertank_de.m` | **Etapa 1**: valida Simulink vs `ode45`, compara 5 controladores, prueba fuga y exporta `01`–`03`. |
| `comparar_estrategias_de.m` | Comparativa básica de estrategias `6`, `7` y `8` de `devec3`. |
| `run_watertank_oficial_de.m` | Script opcional sobre el modelo oficial `watertank` (si *Simulink Control Design* está instalado). |
| `sim_watertank_ext.m` | Simulador `ode45` extendido con rizado de sensor opcional y cálculo de `TV(u)`. |
| `tracklsq_watertank_exp2.m` | Función de coste suavizada (`IAE + 0.08·E_u + 0.12·TV + 80·OS`) para `PID_TV` (3D) y `PI_TV` (2D). |
| `exp2_refinamiento_watertank.m` | **Etapa 2** (aislado): diagnostica y elimina el *chattering* de la bomba, baseline justo (`wc = 0.4`) y `PI` vs `PID`. |
| `exp3_ypea_benchmark_watertank.m` | **Etapa 3** (aislado): benchmark YPEA v2 (`devec3`, `DE`, `L-SHADE`, `PSO`, `GA`, `TLBO`, `CMA-ES`) + Pareto `NSGA-II`. |

---

## 3. Cómo ejecutarlo en MATLAB

```matlab
cd 01_watertank_pid_de
run_watertank_de               % Etapa 1 (resultados ya generados)
exp2_refinamiento_watertank    % Etapa 2: eliminacion de chattering y PI vs PID
exp3_ypea_benchmark_watertank  % Etapa 3: YPEA v2 (7 algoritmos, 5 semillas) + NSGA-II
```

Opcionalmente:
```matlab
run_watertank_oficial_de       % Solo si tienes Simulink Control Design
```

- **Aislamiento total**: `exp2_*` y `exp3_*` guardan resultados propios (`resultados_exp*.mat` y `figuras/exp*`) sin modificar `resultados_watertank.mat` ni `watertank_de.slx`.
- **Figuras generadas** en `figuras/`:
  - Etapa 1: `01_respuesta_nominal.png`, `02_convergencia_de.png`, `03_robustez_fuga.png`.
  - Etapa 2: `exp2_01_eliminacion_chattering.png`, `exp2_02_robustez_refinada.png`.
  - Etapa 3: `exp3_01_ypea_convergencia_nfe.png`, `exp3_02_ypea_boxplot_estadistico.png`, `exp3_03_ypea_pareto_nsga2.png`.
