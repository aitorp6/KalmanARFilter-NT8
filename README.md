# KalmanARFilter para NinjaTrader 8

Indicador para **NinjaTrader 8** basado en un **Filtro de Kalman en espacio de estados** con modelo autorregresivo integrado configurable de orden $N$ — **$\text{ARI}(N, 1)$**.

Muestra directamente sobre el gráfico de precio:
- El **precio filtrado** en velas históricas (`Filtered`).
- Las **bandas de confianza históricas** derivadas de la matriz de covarianzas $\mathbf{P}_{t|t}$ (`UpperBand` / `LowerBand`) con relleno semitransparente.
- Una **predicción a $H$ velas futuras** proyectada en el margen derecho del gráfico junto con su **cono de confianza sombreado** (renderizado con SharpDX).

---

## Modelo matemático

Sea $y_t$ el precio observado en la vela $t$, $p_t$ el precio latente filtrado y $d_t = p_t - p_{t-1}$ su primera diferencia. El indicador modela $d_t$ como un proceso $\text{AR}(N)$ con deriva opcional $c$:

$$d_t = c + \sum_{i=1}^{N} \phi_i d_{t-i} + w_t, \qquad w_t \sim \mathcal{N}(0, Q_t)$$

$$p_t = p_{t-1} + d_t$$

### Espacio de estados
- **Vector de estado**: $\mathbf{x}_t = [p_t, d_t, d_{t-1}, \dots, d_{t-N+1}]^\top \in \mathbb{R}^{N+1}$
- **Ecuación de transición**: $\mathbf{x}_t = \mathbf{F}_t \mathbf{x}_{t-1} + \mathbf{u}_t + \mathbf{G} w_t$
- **Ecuación de observación**: $y_t = \mathbf{H} \mathbf{x}_t + v_t$, con $\mathbf{H} = [1, 0, \dots, 0]$ y $v_t \sim \mathcal{N}(0, R_t)$

### Características técnicas
- **Estimación online $\text{AR}(N)$**: en cada nueva vela se recalibran $\phi_1 \dots \phi_N$ (y $c$) mediante OLS con regularización **Ridge escala-invariante** sobre una ventana móvil de $W$ velas (resuelto por descomposición de Cholesky, estrictamente causal hasta $t-1$).
- **Guardia de estacionariedad**: limita $\sum |\phi_i| \le \text{MaxArSum}$ para evitar divergencias en la predicción multi-paso.
- **Ruidos $Q_t$ y $R_t$ adaptativos**: escalados automáticamente a partir de la varianza residual de la ventana móvil mediante multiplicadores configurables.
- **Estabilidad numérica**: actualización de covarianza en **forma estabilizada de Joseph** y soporte seguro tanto en `OnBarClose` como en `OnEachTick` / `OnPriceChange` sin doble actualización intravela.
- **Predicción multi-paso ($h = 1 \dots H$)**: propagación en lazo abierto de $\hat{\mathbf{x}}_{t+h|t}$ y $\mathbf{P}_{t+h|t}$ renderizada con `SharpDX.Direct2D1`.

---

## Parámetros configurables

| Grupo | Parámetro | Por defecto | Descripción |
| :--- | :--- | :---: | :--- |
| **1. AR(N) Model** | `ArOrder` ($N$) | `3` | Orden del modelo autorregresivo (1–20) |
| | `EstimationWindow` | `60` | Velas de la ventana móvil para OLS-Ridge |
| | `IncludeIntercept` | `true` | Incluye término constante de deriva $c$ |
| | `RidgeLambda` | `0.05` | Regularización Ridge escala-invariante |
| | `MaxArSum` | `0.95` | Límite de estabilidad $\sum \|\phi_i\|$ |
| **2. Kalman & Confidence** | `ProcessNoiseMultiplier` | `0.25` | Multiplicador adaptativo para $Q$ |
| | `MeasurementNoiseMultiplier` | `1.0` | Multiplicador adaptativo para $R$ |
| | `ConfidenceMultiplier` | `1.96` | Sigmas de confianza ($1.96 \approx 95\%$) |
| | `IncludeObservationNoiseInBands` | `false` | `false`: $\sqrt{P_{0,0}}$ (estado); `true`: $\sqrt{P_{0,0}+R}$ (precio observado) |
| **3. Forecast** | `ForecastHorizon` ($H$) | `8` | Número de velas futuras proyectadas |
| **4. Visuals** | Colores y opacidades | — | Configuración visual del relleno histórico y del cono futuro |

---

## Instalación en NinjaTrader 8

1. Copia el archivo `KalmanARFilter.cs` en tu carpeta de indicadores de NinjaTrader 8:
   ```
   Documents\NinjaTrader 8\bin\Custom\Indicators\KalmanARFilter.cs
   ```
2. Abre el **NinjaScript Editor** en NinjaTrader 8 y pulsa **F5** para compilar.
3. En cualquier gráfico, abre **Indicators** (`Ctrl+I`) y añade **KalmanARFilter**.

> **Consejo visual**: para ver correctamente el cono de predicción de $H$ velas a la derecha de la última vela, aumenta el margen derecho en *Chart Properties → Right side margin* (por ejemplo, `80–120` px).

---

## Licencia

Distribuido bajo licencia [MIT](LICENSE).
