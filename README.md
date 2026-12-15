# KalmanARFilter for NinjaTrader 8

A **NinjaTrader 8** indicator implementing a **State-Space Kalman Filter** driven by a configurable order-N integrated autoregressive model — **ARI(N, 1)**.

It renders directly on the price panel:
- The **filtered price** across historical bars (`Filtered`).
- **Historical confidence bands** derived from the state covariance matrix $`P_{t \mid t}`$ (`UpperBand` / `LowerBand`) with semi-transparent fill.
- An **H-bar future forecast** projected into the right chart margin along with its **shaded confidence cone** (SharpDX `OnRender`).

---

## Mathematical Model

Let $`y_t`$ be the observed price at bar $`t`$, $`p_t`$ the latent filtered price, and $`d_t = p_t - p_{t-1}`$ its first difference. The filter models $`d_t`$ as an AR(N) process with optional drift $`c`$:

```math
d_t = c + \sum_{i=1}^{N} \phi_i d_{t-i} + w_t, \qquad w_t \sim \mathcal{N}(0, Q_t)
```

```math
p_t = p_{t-1} + d_t
```

### State-Space Formulation

```math
\begin{aligned}
\mathbf{x}_t &= [p_t, d_t, d_{t-1}, \dots, d_{t-N+1}]^\top \in \mathbb{R}^{N+1} \\
\mathbf{x}_t &= \mathbf{F}_t \mathbf{x}_{t-1} + \mathbf{u}_t + \mathbf{G} w_t \\
y_t &= \mathbf{H} \mathbf{x}_t + v_t, \qquad \mathbf{H} = [1, 0, \dots, 0], \quad v_t \sim \mathcal{N}(0, R_t)
\end{aligned}
```

### Technical Highlights
- **Online AR(N) estimation**: on every new bar, $`\phi_1 \dots \phi_N`$ (and $`c`$) are re-estimated via **scale-invariant Ridge OLS** over a rolling window of $`W`$ bars (solved with Cholesky decomposition, strictly causal up to $`t - 1`$).
- **Stationarity guard**: enforces $`\sum \lvert \phi_i \rvert \le \text{MaxArSum}`$ to prevent divergence during multi-step forecasting.
- **Adaptive $`Q_t`$ and $`R_t`$**: automatically scaled from the rolling-window residual variance via configurable multipliers.
- **Numerical stability**: covariance updates use the **Joseph stabilized form**, and intra-bar updates cleanly recompute from the previous bar's committed state (safe for `OnBarClose`, `OnEachTick`, and `OnPriceChange`).
- **Multi-step forecast ($`h = 1 \dots H`$)**: open-loop propagation of $`\hat{\mathbf{x}}_{t+h \mid t}`$ and $`\mathbf{P}_{t+h \mid t}`$ rendered with `SharpDX.Direct2D1`.

---

## Parameters

| Group | Parameter | Default | Description |
| :--- | :--- | :---: | :--- |
| **1. AR(N) Model** | `ArOrder` (N) | `3` | Autoregressive order (1–20) |
| | `EstimationWindow` | `60` | Rolling window (bars) for Ridge OLS |
| | `IncludeIntercept` | `true` | Includes constant drift term $`c`$ |
| | `RidgeLambda` | `0.05` | Scale-invariant Ridge regularization factor |
| | `MaxArSum` | `0.95` | Stability bound on $`\sum \lvert \phi_i \rvert`$ |
| **2. Kalman & Confidence** | `ProcessNoiseMultiplier` | `0.25` | Adaptive multiplier for process noise $`Q`$ |
| | `MeasurementNoiseMultiplier` | `1.0` | Adaptive multiplier for observation noise $`R`$ |
| | `ConfidenceMultiplier` | `1.96` | Standard deviation multiplier ($`1.96 \approx 95\%`$) |
| | `IncludeObservationNoiseInBands` | `false` | `false`: $`\sqrt{P_{0,0}}`$ (state); `true`: $`\sqrt{P_{0,0}+R}`$ (observed price) |
| **3. Forecast** | `ForecastHorizon` (H) | `8` | Future bars projected into the right margin |
| **4. Visuals** | Colors & opacities | — | Customization for historical fill, forecast line, and cone |

---

## Installation in NinjaTrader 8

1. Copy `KalmanARFilter.cs` into your NinjaTrader 8 custom indicators folder:
   ```text
   Documents\NinjaTrader 8\bin\Custom\Indicators\KalmanARFilter.cs
   ```
2. Open the **NinjaScript Editor** in NinjaTrader 8 and press **F5** to compile.
3. On any chart, open **Indicators** (`Ctrl+I`) and add **KalmanARFilter**.

> **Chart tip**: to clearly see the forecast cone to the right of the last bar, increase the chart's **Right side margin** (*Chart Properties → Right side margin*, e.g. `80–120` px).

---

## License

Distributed under the [MIT License](LICENSE).
