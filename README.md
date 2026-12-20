# Control Inteligente — Sintonización de PID con Differential Evolution

[![Open in MATLAB Online](https://www.mathworks.com/images/responsive/global/open-in-matlab-online.svg)](https://matlab.mathworks.com/open/github/v1?repo=rodrigodelama/control-inteligente-diff-evolution)

Repositorio del proyecto de la asignatura **Control Inteligente** (Máster en Robótica y Automatización). Contiene dos implementaciones completas e independientes en **MATLAB + Simulink** utilizando el algoritmo [`devec3.m`](examples/PID3_Diff_Evol/devec3.m) proporcionado por el profesor **sin modificarlo**.

---

## Estructura del repositorio

```text
control-inteligente-diff-evolution/
├── 02_brazo_dc_pid_de/     # [PRINCIPAL] Brazo robótico 1 GDL con motor DC bajo gravedad
├── 01_watertank_pid_de/    # [RESPALDO]  Tanque de agua no lineal (MathWorks watertank)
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

## Inicio rápido en MATLAB

### Opción principal — Brazo robótico DC
```matlab
cd 02_brazo_dc_pid_de
run_brazo_dc_de           % Genera modelo .slx, optimiza, valida y exporta figuras
comparar_estrategias_de   % Compara DE/best/1/bin, DE/rand/1/bin y DE/rand-to-best/1/bin
```

### Opción de respaldo — Tanque de agua (`watertank`)
```matlab
cd 01_watertank_pid_de
run_watertank_de          % Genera modelo .slx, optimiza, valida y exporta figuras
comparar_estrategias_de   % Compara estrategias de mutación/cruce
run_watertank_oficial_de  % Opcional: requiere Simulink Control Design
```

> **Consejo:** ambos scripts principales incluyen la bandera `use_simulink = true;` al inicio. Si quieres ejecutar pruebas rápidas en MATLAB puro sin invocar Simulink en cada iteración de DE, cámbiala a `use_simulink = false;`.
>
> **Nota (MATLAB Online):** el botón *Open in MATLAB Online* funciona con repositorios públicos. Mientras el repositorio sea privado, clónalo desde MATLAB Online en *Home → New → Project → From Git*.

---

## Requisitos

- **MATLAB + Simulink base** (sin dependencias obligatorias de toolboxes adicionales).
- *Control System Toolbox* (opcional): si está instalado se usa `pidtune` para el controlador linealizado base; en caso contrario se usa automáticamente un respaldo analítico.
- *Simulink Control Design* (opcional): únicamente para `01_watertank_pid_de/run_watertank_oficial_de.m`.
