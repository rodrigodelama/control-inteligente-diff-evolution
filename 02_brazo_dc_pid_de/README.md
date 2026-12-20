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
| `run_brazo_dc_de.m` | Script principal: valida Simulink vs `ode45`, optimiza 3 costes, prueba robustez y exporta 4 figuras. |
| `comparar_estrategias_de.m` | Compara `DE/best/1/bin` (6), `DE/rand/1/bin` (7) y `DE/rand-to-best/1/bin` (8). |

---

## 3. Cómo ejecutarlo en MATLAB

```matlab
cd 02_brazo_dc_pid_de
run_brazo_dc_de
```

Opcionalmente, para comparar estrategias de Differential Evolution:

```matlab
comparar_estrategias_de
```

- **Modo dual**: en `run_brazo_dc_de.m` puedes cambiar `use_simulink = true;` (por defecto, ejecuta `brazo_dc_de.slx`) a `false` (usa `sim_brazo_dc_ode.m` mucho más rápido).
- **Sin dependencias extra**: solo requiere MATLAB y Simulink base. Si *Control System Toolbox* está instalado usa `pidtune` para el PID linealizado base; si no, usa un respaldo analítico equivalente.
- **Figuras generadas** en `figuras/`:
  - `01_respuesta_nominal.png`: seguimiento angular y señal de control con saturación ±24 V.
  - `02_convergencia_de.png`: evolución del mejor coste por generación (`IAE`, `ITAE`, `MULTI`).
  - `03_robustez_carga_perturbacion.png`: prueba con +50 % de carga y perturbación externa $\tau_d = 0.6$ N·m en $t \in [6, 7.5]$ s.
  - `04_trayectoria_brazo_2d.png`: instantáneas 2D del brazo a lo largo de $0^\circ \to 90^\circ \to 180^\circ \to 45^\circ$.
  - `05_comparativa_estrategias_de.png`: convergencia entre estrategias de DE.

---

## 4. Equivalencia en Simscape

El subsistema `Planta_Brazo_DC` está construido con bloques estándar de Simulink para no depender de licencias de Simscape, pero su equivalencia física directa en Simscape (estilo `examples/MassSpringDamperPID/sscMassSpringDamper2.slx`) consiste en conectar:

1. **Parte eléctrica**: `Controlled Voltage Source` → `Resistor` ($R_a$) → `Inductor` ($L_a$) → `Rotational Electromechanical Converter` ($K_t = K_e$) → `Electrical Reference`.
2. **Parte mecánica**: `Rotational Electromechanical Converter` → `Inertia` ($J_{\text{eq}}$) + `Rotational Damper` ($b$) + fuente de par gravitatorio ($-mgl\sin\theta$) → `Ideal Rotational Motion Sensor` → `Mechanical Rotational Reference`.
