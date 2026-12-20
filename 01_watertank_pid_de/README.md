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
| `run_watertank_de.m` | Script principal: valida Simulink vs `ode45`, compara 5 controladores, prueba fuga y exporta figuras. |
| `comparar_estrategias_de.m` | Compara `DE/best/1/bin` (6), `DE/rand/1/bin` (7) y `DE/rand-to-best/1/bin` (8). |
| `run_watertank_oficial_de.m` | Script opcional que opera sobre una copia del modelo oficial `watertank` (si *Simulink Control Design* está instalado). |

---

## 3. Cómo ejecutarlo en MATLAB

```matlab
cd 01_watertank_pid_de
run_watertank_de
```

Opcionalmente:
```matlab
comparar_estrategias_de     % Compara estrategias de DE
run_watertank_oficial_de    % Solo si tienes Simulink Control Design
```

- **Figuras generadas** en `figuras/`:
  - `01_respuesta_nominal.png`: seguimiento del nivel $H(t)$ en $1 \to 10 \to 18 \to 5\text{ m}$ y tensión de bomba $V(t)$.
  - `02_convergencia_de.png`: evolución del mejor coste por generación (`IAE`, `ITAE`, `MULTI`).
  - `03_robustez_fuga.png`: prueba ante fuga externa ($q = 2\text{ m}^3/\text{s}$ en $t \in [90, 110]$ s) y válvula de salida un 25 % más abierta.
  - `04_comparativa_estrategias_de.png`: convergencia entre estrategias de DE.
