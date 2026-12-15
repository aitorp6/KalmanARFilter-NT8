#region Using declarations
using System;
using System.ComponentModel;
using System.ComponentModel.DataAnnotations;
using System.Windows.Media;
using System.Xml.Serialization;
using NinjaTrader.Gui;
using NinjaTrader.Gui.Chart;
using NinjaTrader.NinjaScript;
using SharpDX;
using SharpDX.Direct2D1;
using D2D = SharpDX.Direct2D1;
using MediaBrush = System.Windows.Media.Brush;
using MediaBrushes = System.Windows.Media.Brushes;
#endregion

namespace NinjaTrader.NinjaScript.Indicators
{
    /// <summary>
    /// ARI(N,1) State-Space Kalman Filter Indicator for NinjaTrader 8.
    /// - Models price differences d_t = p_t - p_{t-1} as an AR(N) process with optional drift c,
    ///   and integrates p_t = p_{t-1} + d_t inside the state-space transition matrix F.
    /// - Estimates AR(N) coefficients online via a rolling-window Ridge-regularized OLS solver (Cholesky).
    /// - Adapts process noise Q and observation noise R from rolling residual variance.
    /// - Renders historical filtered price, covariance-based confidence bands (plots + SharpDX shading),
    ///   and an H-bar future forecast + shaded confidence cone into the right chart margin.
    /// </summary>
    public class KalmanARFilter : Indicator
    {
        #region Private state
        private int stateDim; // N + 1: [p_t, d_t, d_{t-1}, ..., d_{t-N+1}]

        // Committed state at end of bar (CurrentBar - 1)
        private double[] prevState;
        private double[,] prevCov;

        // Current bar state at CurrentBar (recomputed cleanly on intra-bar ticks)
        private double[] currState;
        private double[,] currCov;

        // AR(N) parameters estimated up to previous bar
        private double[] arPhi;
        private double arIntercept;
        private double currentQ;
        private double currentR;

        // Pre-allocated scratch buffers for Kalman predict/update (zero GC pressure per tick)
        private double[,] matF;
        private double[] vecU;
        private double[] predState;
        private double[,] predCov;
        private double[,] tempMat;
        private double[] kalmanGain;
        private double[,] matA;
        private double[,] matAP;

        // Multi-step forecast buffers (index 0 = current bar, 1..H = future bars)
        private readonly object forecastLock = new object();
        private double[] forecastMean;
        private double[] forecastUpper;
        private double[] forecastLower;
        private int forecastAnchorBar = -1;
        private bool forecastValid;

        private int lastProcessedBar = -1;
        private bool filterInitialized;

        // SharpDX resources
        private D2D.Brush dxBandFillBrush;
        private D2D.Brush dxForecastLineBrush;
        private D2D.Brush dxForecastFillBrush;
        private D2D.Brush dxForecastEdgeBrush;
        private StrokeStyle dxDashedStroke;
        #endregion

        #region Lifecycle
        protected override void OnStateChange()
        {
            if (State == State.SetDefaults)
            {
                Description = "Filtro de Kalman basado en modelo autorregresivo integrado ARI(N,1) con bandas de confianza por covarianza y predicción futura.";
                Name = "KalmanARFilter";
                Calculate = Calculate.OnBarClose;
                IsOverlay = true;
                DisplayInDataBox = true;
                DrawOnPricePanel = true;
                DrawHorizontalGridLines = true;
                DrawVerticalGridLines = true;
                PaintPriceMarkers = true;
                ScaleJustification = ScaleJustification.Right;
                IsSuspendedWhileInactive = true;

                // 1. Model parameters
                ArOrder = 3;
                EstimationWindow = 60;
                IncludeIntercept = true;
                RidgeLambda = 0.05;
                MaxArSum = 0.95;

                // 2. Kalman noise & confidence
                ProcessNoiseMultiplier = 0.25;
                MeasurementNoiseMultiplier = 1.0;
                ConfidenceMultiplier = 1.96;
                IncludeObservationNoiseInBands = false;

                // 3. Forecast
                ForecastHorizon = 8;

                // 4. Visuals
                ShowBandFill = true;
                BandFillBrush = MediaBrushes.DeepSkyBlue;
                BandFillOpacity = 15;

                ShowForecast = true;
                ForecastLineBrush = MediaBrushes.Gold;
                ForecastFillBrush = MediaBrushes.Gold;
                ForecastFillOpacity = 22;

                AddPlot(new Stroke(MediaBrushes.DeepSkyBlue, 2f), PlotStyle.Line, "Filtered");
                AddPlot(new Stroke(MediaBrushes.SkyBlue, DashStyleHelper.Dash, 1f), PlotStyle.Line, "UpperBand");
                AddPlot(new Stroke(MediaBrushes.SkyBlue, DashStyleHelper.Dash, 1f), PlotStyle.Line, "LowerBand");
            }
            else if (State == State.DataLoaded)
            {
                AllocateBuffers();
            }
            else if (State == State.Terminated)
            {
                DisposeDxResources();
            }
        }

        private void AllocateBuffers()
        {
            int n = Math.Max(1, ArOrder);
            stateDim = n + 1;

            prevState = new double[stateDim];
            prevCov = new double[stateDim, stateDim];
            currState = new double[stateDim];
            currCov = new double[stateDim, stateDim];

            arPhi = new double[n];
            arIntercept = 0.0;
            currentQ = 0.0;
            currentR = 0.0;

            matF = new double[stateDim, stateDim];
            vecU = new double[stateDim];
            predState = new double[stateDim];
            predCov = new double[stateDim, stateDim];
            tempMat = new double[stateDim, stateDim];
            kalmanGain = new double[stateDim];
            matA = new double[stateDim, stateDim];
            matAP = new double[stateDim, stateDim];

            int h = Math.Max(1, ForecastHorizon);
            lock (forecastLock)
            {
                forecastMean = new double[h + 1];
                forecastUpper = new double[h + 1];
                forecastLower = new double[h + 1];
                forecastAnchorBar = -1;
                forecastValid = false;
            }

            lastProcessedBar = -1;
            filterInitialized = false;
        }
        #endregion

        #region Bar update & Kalman filter
        protected override void OnBarUpdate()
        {
            if (CurrentBar < 0)
                return;

            double y = Input[0];
            if (double.IsNaN(y) || double.IsInfinity(y))
                return;

            double minVar = Math.Max(TickSize * TickSize * 0.01, 1e-12);

            // First bar initialization
            if (!filterInitialized)
            {
                Array.Clear(prevState, 0, stateDim);
                Array.Clear(prevCov, 0, stateDim * stateDim);
                Array.Clear(currState, 0, stateDim);
                Array.Clear(currCov, 0, stateDim * stateDim);

                currState[0] = y;
                prevState[0] = y;

                double initVar = Math.Max(TickSize * TickSize * 16.0, minVar);
                for (int i = 0; i < stateDim; i++)
                {
                    currCov[i, i] = initVar;
                    prevCov[i, i] = initVar;
                }

                currentQ = ProcessNoiseMultiplier * initVar;
                currentR = MeasurementNoiseMultiplier * initVar;

                filterInitialized = true;
                lastProcessedBar = CurrentBar;

                WritePlots(currState[0], currCov[0, 0], currentR);
                UpdateForecast(CurrentBar);
                return;
            }

            // New bar detected: commit previous bar state and re-estimate AR(N) causally up to t-1
            if (CurrentBar > lastProcessedBar)
            {
                Array.Copy(currState, prevState, stateDim);
                Array.Copy(currCov, prevCov, stateDim * stateDim);

                EstimateArAndNoise(minVar);
                BuildTransitionMatrices();

                lastProcessedBar = CurrentBar;
            }

            // Always run Predict + Update from prevState/prevCov so intra-bar ticks never double-step
            KalmanPredictAndUpdate(y, minVar);

            WritePlots(currState[0], currCov[0, 0], currentR);

            // Compute H-step forecast on the latest bar (and whenever realtime/last historical bar updates)
            if (CurrentBar >= Bars.Count - 2 || State == State.Realtime)
            {
                UpdateForecast(CurrentBar);
            }
        }

        private void WritePlots(double filteredPrice, double p00, double rVar)
        {
            double bandVar = IncludeObservationNoiseInBands ? (p00 + rVar) : p00;
            double sigma = Math.Sqrt(Math.Max(bandVar, 0.0));
            double halfWidth = ConfidenceMultiplier * sigma;

            Values[0][0] = filteredPrice;
            Values[1][0] = filteredPrice + halfWidth;
            Values[2][0] = filteredPrice - halfWidth;
        }

        /// <summary>
        /// Estimates AR(N) coefficients (phi_1..phi_N, optional intercept c) and adaptive Q, R
        /// using a rolling window of observed price differences strictly up to bar (CurrentBar - 1).
        /// </summary>
        private void EstimateArAndNoise(double minVar)
        {
            int n = ArOrder;
            int availableDiffs = CurrentBar - 1; // diffs available from Input[1]..Input[CurrentBar]

            // Warm-up fallback: random walk in price (phi = 0, c = 0) with sample diff variance
            if (availableDiffs < n + 4)
            {
                Array.Clear(arPhi, 0, n);
                arIntercept = 0.0;

                double sumSq = 0.0;
                int cnt = Math.Min(availableDiffs, EstimationWindow);
                for (int k = 1; k <= cnt; k++)
                {
                    double d = Input[k] - Input[k + 1];
                    sumSq += d * d;
                }

                double baseVar = cnt > 0 ? Math.Max(sumSq / cnt, minVar) : Math.Max(TickSize * TickSize * 4.0, minVar);
                currentQ = Math.Max(ProcessNoiseMultiplier * baseVar, minVar * 0.01);
                currentR = Math.Max(MeasurementNoiseMultiplier * baseVar, minVar * 0.01);
                return;
            }

            // Number of regression samples M in rolling window
            int maxSamples = availableDiffs - n;
            int m = Math.Min(EstimationWindow, maxSamples);
            if (m < n + 2)
                m = maxSamples;

            int pCols = IncludeIntercept ? (n + 1) : n;
            double[,] xtx = new double[pCols, pCols];
            double[] xty = new double[pCols];
            double[] row = new double[pCols];

            // Each sample s corresponds to target d_{t-1-s} = Input[1+s] - Input[2+s]
            // Predictors: d_{t-1-s-1}, ..., d_{t-1-s-n}
            for (int s = 0; s < m; s++)
            {
                int targetAgo = 1 + s;
                double target = Input[targetAgo] - Input[targetAgo + 1];

                for (int j = 0; j < n; j++)
                    row[j] = Input[targetAgo + 1 + j] - Input[targetAgo + 2 + j];

                if (IncludeIntercept)
                    row[n] = 1.0;

                for (int i = 0; i < pCols; i++)
                {
                    double ri = row[i];
                    xty[i] += ri * target;
                    for (int j = i; j < pCols; j++)
                        xtx[i, j] += ri * row[j];
                }
            }

            // Mirror upper triangle to lower triangle
            for (int i = 0; i < pCols; i++)
                for (int j = 0; j < i; j++)
                    xtx[i, j] = xtx[j, i];

            // Scale-invariant Ridge penalty on AR coefficients (and gentle ridge on intercept)
            double tracePhi = 0.0;
            for (int i = 0; i < n; i++)
                tracePhi += xtx[i, i];

            double avgDiag = Math.Max(tracePhi / n, minVar * m);
            double ridgePhi = RidgeLambda * avgDiag;

            for (int i = 0; i < n; i++)
                xtx[i, i] += ridgePhi;

            if (IncludeIntercept)
                xtx[n, n] += Math.Max(RidgeLambda * 0.05 * m, 1e-8);

            double[] theta = new double[pCols];
            bool solved = SolveCholesky(xtx, xty, theta, pCols);

            if (solved)
            {
                for (int i = 0; i < n; i++)
                    arPhi[i] = double.IsNaN(theta[i]) || double.IsInfinity(theta[i]) ? 0.0 : theta[i];

                arIntercept = (IncludeIntercept && !double.IsNaN(theta[n]) && !double.IsInfinity(theta[n]))
                    ? theta[n]
                    : 0.0;

                // Enforce stationarity guard: sum(|phi_i|) <= MaxArSum guarantees roots inside unit circle
                double absSum = 0.0;
                for (int i = 0; i < n; i++)
                    absSum += Math.Abs(arPhi[i]);

                if (absSum > MaxArSum && absSum > 1e-12)
                {
                    double scale = MaxArSum / absSum;
                    for (int i = 0; i < n; i++)
                        arPhi[i] *= scale;
                }
            }
            else
            {
                Array.Clear(arPhi, 0, n);
                arIntercept = 0.0;
            }

            // Compute residual variance over the window for adaptive Q and R
            double sse = 0.0;
            for (int s = 0; s < m; s++)
            {
                int targetAgo = 1 + s;
                double target = Input[targetAgo] - Input[targetAgo + 1];
                double pred = arIntercept;
                for (int j = 0; j < n; j++)
                    pred += arPhi[j] * (Input[targetAgo + 1 + j] - Input[targetAgo + 2 + j]);

                double err = target - pred;
                sse += err * err;
            }

            int dof = Math.Max(m - pCols, 1);
            double resVar = Math.Max(sse / dof, minVar);

            currentQ = Math.Max(ProcessNoiseMultiplier * resVar, minVar * 0.01);
            currentR = Math.Max(MeasurementNoiseMultiplier * resVar, minVar * 0.01);
        }

        private void BuildTransitionMatrices()
        {
            int n = ArOrder;
            Array.Clear(matF, 0, stateDim * stateDim);
            Array.Clear(vecU, 0, stateDim);

            // Row 0: p_t = p_{t-1} + c + sum(phi_i * d_{t-i})
            matF[0, 0] = 1.0;
            for (int j = 0; j < n; j++)
                matF[0, 1 + j] = arPhi[j];

            // Row 1: d_t = c + sum(phi_i * d_{t-i})
            for (int j = 0; j < n; j++)
                matF[1, 1 + j] = arPhi[j];

            // Rows 2..N: shift lags d_{t-1} <- d_{t-1}, ...
            for (int i = 2; i < stateDim; i++)
                matF[i, i - 1] = 1.0;

            // Drift vector u = [c, c, 0, ..., 0]^T
            vecU[0] = arIntercept;
            vecU[1] = arIntercept;
        }

        private void KalmanPredictAndUpdate(double y, double minVar)
        {
            int dim = stateDim;

            // 1. Predict state: predState = F * prevState + u
            for (int i = 0; i < dim; i++)
            {
                double sum = vecU[i];
                for (int j = 0; j < dim; j++)
                    sum += matF[i, j] * prevState[j];
                predState[i] = sum;
            }

            // 2. Predict covariance: predCov = F * prevCov * F^T + Q
            // tempMat = F * prevCov
            for (int i = 0; i < dim; i++)
            {
                for (int j = 0; j < dim; j++)
                {
                    double sum = 0.0;
                    for (int k = 0; k < dim; k++)
                        sum += matF[i, k] * prevCov[k, j];
                    tempMat[i, j] = sum;
                }
            }

            // predCov = tempMat * F^T
            for (int i = 0; i < dim; i++)
            {
                for (int j = 0; j < dim; j++)
                {
                    double sum = 0.0;
                    for (int k = 0; k < dim; k++)
                        sum += tempMat[i, k] * matF[j, k];
                    predCov[i, j] = sum;
                }
            }

            // Add Q = currentQ * G * G^T where G = [1, 1, 0, ..., 0]^T
            predCov[0, 0] += currentQ;
            predCov[0, 1] += currentQ;
            predCov[1, 0] += currentQ;
            predCov[1, 1] += currentQ;

            // 3. Innovation & Gain (H = [1, 0, ..., 0])
            double innov = y - predState[0];
            double sVar = Math.Max(predCov[0, 0] + currentR, minVar * 1e-4);
            double invS = 1.0 / sVar;

            for (int i = 0; i < dim; i++)
                kalmanGain[i] = predCov[i, 0] * invS;

            // 4. Update state: currState = predState + K * innov
            for (int i = 0; i < dim; i++)
                currState[i] = predState[i] + kalmanGain[i] * innov;

            // 5. Update covariance in Joseph stabilized form:
            // A = I - K * H (only column 0 of K*H is non-zero)
            for (int i = 0; i < dim; i++)
            {
                for (int j = 0; j < dim; j++)
                    matA[i, j] = (i == j ? 1.0 : 0.0) - (j == 0 ? kalmanGain[i] : 0.0);
            }

            // matAP = A * predCov
            for (int i = 0; i < dim; i++)
            {
                for (int j = 0; j < dim; j++)
                {
                    double sum = 0.0;
                    for (int k = 0; k < dim; k++)
                        sum += matA[i, k] * predCov[k, j];
                    matAP[i, j] = sum;
                }
            }

            // currCov = matAP * A^T + R * K * K^T
            for (int i = 0; i < dim; i++)
            {
                for (int j = 0; j < dim; j++)
                {
                    double sum = 0.0;
                    for (int k = 0; k < dim; k++)
                        sum += matAP[i, k] * matA[j, k];
                    currCov[i, j] = sum + currentR * kalmanGain[i] * kalmanGain[j];
                }
            }

            // Enforce exact symmetry and non-negative diagonal
            for (int i = 0; i < dim; i++)
            {
                if (currCov[i, i] < 0.0)
                    currCov[i, i] = 0.0;

                for (int j = i + 1; j < dim; j++)
                {
                    double avg = 0.5 * (currCov[i, j] + currCov[j, i]);
                    currCov[i, j] = avg;
                    currCov[j, i] = avg;
                }
            }
        }

        private void UpdateForecast(int anchorBar)
        {
            int hMax = Math.Max(1, ForecastHorizon);
            int dim = stateDim;

            double[] fState = new double[dim];
            double[] fNext = new double[dim];
            double[,] fCov = new double[dim, dim];
            double[,] fTemp = new double[dim, dim];
            double[,] fNextCov = new double[dim, dim];

            Array.Copy(currState, fState, dim);
            Array.Copy(currCov, fCov, dim * dim);

            double[] meanBuf = new double[hMax + 1];
            double[] upperBuf = new double[hMax + 1];
            double[] lowerBuf = new double[hMax + 1];

            // Step 0: anchor at current filtered bar
            double var0 = IncludeObservationNoiseInBands ? (fCov[0, 0] + currentR) : fCov[0, 0];
            double hw0 = ConfidenceMultiplier * Math.Sqrt(Math.Max(var0, 0.0));
            meanBuf[0] = fState[0];
            upperBuf[0] = fState[0] + hw0;
            lowerBuf[0] = fState[0] - hw0;

            // Steps 1..H: open-loop Kalman prediction (no new observations)
            for (int h = 1; h <= hMax; h++)
            {
                // fNext = F * fState + u
                for (int i = 0; i < dim; i++)
                {
                    double sum = vecU[i];
                    for (int j = 0; j < dim; j++)
                        sum += matF[i, j] * fState[j];
                    fNext[i] = sum;
                }

                // fTemp = F * fCov
                for (int i = 0; i < dim; i++)
                {
                    for (int j = 0; j < dim; j++)
                    {
                        double sum = 0.0;
                        for (int k = 0; k < dim; k++)
                            sum += matF[i, k] * fCov[k, j];
                        fTemp[i, j] = sum;
                    }
                }

                // fNextCov = fTemp * F^T + Q
                for (int i = 0; i < dim; i++)
                {
                    for (int j = 0; j < dim; j++)
                    {
                        double sum = 0.0;
                        for (int k = 0; k < dim; k++)
                            sum += fTemp[i, k] * matF[j, k];
                        fNextCov[i, j] = sum;
                    }
                }

                fNextCov[0, 0] += currentQ;
                fNextCov[0, 1] += currentQ;
                fNextCov[1, 0] += currentQ;
                fNextCov[1, 1] += currentQ;

                Array.Copy(fNext, fState, dim);
                Array.Copy(fNextCov, fCov, dim * dim);

                double varH = IncludeObservationNoiseInBands ? (fCov[0, 0] + currentR) : fCov[0, 0];
                double hwH = ConfidenceMultiplier * Math.Sqrt(Math.Max(varH, 0.0));

                meanBuf[h] = fState[0];
                upperBuf[h] = fState[0] + hwH;
                lowerBuf[h] = fState[0] - hwH;
            }

            lock (forecastLock)
            {
                forecastMean = meanBuf;
                forecastUpper = upperBuf;
                forecastLower = lowerBuf;
                forecastAnchorBar = anchorBar;
                forecastValid = true;
            }
        }

        /// <summary>
        /// Solves A * x = b for symmetric positive-definite A using Cholesky decomposition (L * L^T = A).
        /// </summary>
        private static bool SolveCholesky(double[,] a, double[] b, double[] x, int n)
        {
            double[,] l = new double[n, n];

            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j <= i; j++)
                {
                    double sum = a[i, j];
                    for (int k = 0; k < j; k++)
                        sum -= l[i, k] * l[j, k];

                    if (i == j)
                    {
                        if (sum <= 1e-18 || double.IsNaN(sum))
                            return false;
                        l[i, j] = Math.Sqrt(sum);
                    }
                    else
                    {
                        l[i, j] = sum / l[j, j];
                    }
                }
            }

            // Forward substitution: L * y = b
            double[] y = new double[n];
            for (int i = 0; i < n; i++)
            {
                double sum = b[i];
                for (int k = 0; k < i; k++)
                    sum -= l[i, k] * y[k];
                y[i] = sum / l[i, i];
            }

            // Backward substitution: L^T * x = y
            for (int i = n - 1; i >= 0; i--)
            {
                double sum = y[i];
                for (int k = i + 1; k < n; k++)
                    sum -= l[k, i] * x[k];
                x[i] = sum / l[i, i];
            }

            return true;
        }
        #endregion

        #region SharpDX Rendering
        public override void OnRenderTargetChanged()
        {
            DisposeDxResources();

            if (RenderTarget == null)
                return;

            dxBandFillBrush = BandFillBrush.ToDxBrush(RenderTarget);
            dxBandFillBrush.Opacity = Math.Max(0f, Math.Min(1f, BandFillOpacity / 100f));

            dxForecastLineBrush = ForecastLineBrush.ToDxBrush(RenderTarget);

            dxForecastFillBrush = ForecastFillBrush.ToDxBrush(RenderTarget);
            dxForecastFillBrush.Opacity = Math.Max(0f, Math.Min(1f, ForecastFillOpacity / 100f));

            dxForecastEdgeBrush = ForecastLineBrush.ToDxBrush(RenderTarget);
            dxForecastEdgeBrush.Opacity = 0.75f;

            dxDashedStroke = new StrokeStyle(
                RenderTarget.Factory,
                new StrokeStyleProperties
                {
                    DashStyle = D2D.DashStyle.Dash,
                    DashCap = CapStyle.Round,
                    StartCap = CapStyle.Round,
                    EndCap = CapStyle.Round
                });
        }

        private void DisposeDxResources()
        {
            if (dxBandFillBrush != null) { dxBandFillBrush.Dispose(); dxBandFillBrush = null; }
            if (dxForecastLineBrush != null) { dxForecastLineBrush.Dispose(); dxForecastLineBrush = null; }
            if (dxForecastFillBrush != null) { dxForecastFillBrush.Dispose(); dxForecastFillBrush = null; }
            if (dxForecastEdgeBrush != null) { dxForecastEdgeBrush.Dispose(); dxForecastEdgeBrush = null; }
            if (dxDashedStroke != null) { dxDashedStroke.Dispose(); dxDashedStroke = null; }
        }

        protected override void OnRender(ChartControl chartControl, ChartScale chartScale)
        {
            if (ChartBars == null || chartControl == null || chartScale == null || RenderTarget == null)
            {
                base.OnRender(chartControl, chartScale);
                return;
            }

            RectangleF clipRect = new RectangleF(ChartPanel.X, ChartPanel.Y, ChartPanel.W, ChartPanel.H);
            RenderTarget.PushAxisAlignedClip(clipRect, AntialiasMode.PerPrimitive);

            try
            {
                // 1. Historical confidence band shaded fill (behind plots)
                if (ShowBandFill && dxBandFillBrush != null && BandFillOpacity > 0)
                    RenderHistoricalBandFill(chartControl, chartScale);
            }
            finally
            {
                RenderTarget.PopAxisAlignedClip();
            }

            // 2. Standard NinjaTrader plots (Filtered, UpperBand, LowerBand)
            base.OnRender(chartControl, chartScale);

            // 3. Future forecast line + shaded confidence cone in right margin
            if (ShowForecast && dxForecastLineBrush != null)
            {
                RenderTarget.PushAxisAlignedClip(clipRect, AntialiasMode.PerPrimitive);
                try
                {
                    RenderForecastCone(chartControl, chartScale);
                }
                finally
                {
                    RenderTarget.PopAxisAlignedClip();
                }
            }
        }

        private void RenderHistoricalBandFill(ChartControl chartControl, ChartScale chartScale)
        {
            int fromIdx = Math.Max(0, ChartBars.FromIndex);
            int toIdx = Math.Min(ChartBars.ToIndex, Values[1].Count - 1);
            if (toIdx <= fromIdx)
                return;

            // Find first valid bar in visible range
            while (fromIdx <= toIdx && (!Values[1].IsValidDataPointAt(fromIdx) || !Values[2].IsValidDataPointAt(fromIdx)))
                fromIdx++;

            if (toIdx <= fromIdx)
                return;

            using (D2D.PathGeometry geo = new D2D.PathGeometry(RenderTarget.Factory))
            {
                using (GeometrySink sink = geo.Open())
                {
                    float startX = chartControl.GetXByBarIndex(ChartBars, fromIdx);
                    float startY = chartScale.GetYByValue(Values[1].GetValueAt(fromIdx));
                    sink.BeginFigure(new Vector2(startX, startY), FigureBegin.Filled);

                    // Upper edge left -> right
                    for (int idx = fromIdx + 1; idx <= toIdx; idx++)
                    {
                        if (!Values[1].IsValidDataPointAt(idx))
                            continue;
                        float x = chartControl.GetXByBarIndex(ChartBars, idx);
                        float y = chartScale.GetYByValue(Values[1].GetValueAt(idx));
                        sink.AddLine(new Vector2(x, y));
                    }

                    // Lower edge right -> left
                    for (int idx = toIdx; idx >= fromIdx; idx--)
                    {
                        if (!Values[2].IsValidDataPointAt(idx))
                            continue;
                        float x = chartControl.GetXByBarIndex(ChartBars, idx);
                        float y = chartScale.GetYByValue(Values[2].GetValueAt(idx));
                        sink.AddLine(new Vector2(x, y));
                    }

                    sink.EndFigure(FigureEnd.Closed);
                    sink.Close();
                }

                RenderTarget.FillGeometry(geo, dxBandFillBrush);
            }
        }

        private void RenderForecastCone(ChartControl chartControl, ChartScale chartScale)
        {
            double[] mean;
            double[] upper;
            double[] lower;
            int anchorBar;

            lock (forecastLock)
            {
                if (!forecastValid || forecastMean == null || forecastMean.Length < 2 || forecastAnchorBar < 0)
                    return;

                mean = (double[])forecastMean.Clone();
                upper = (double[])forecastUpper.Clone();
                lower = (double[])forecastLower.Clone();
                anchorBar = forecastAnchorBar;
            }

            // Only draw if anchor bar is near or inside the visible range
            if (anchorBar < ChartBars.FromIndex - mean.Length || anchorBar > ChartBars.ToIndex + 1)
                return;

            float x0 = chartControl.GetXByBarIndex(ChartBars, anchorBar);
            float barSpacing = anchorBar > 0
                ? (x0 - chartControl.GetXByBarIndex(ChartBars, anchorBar - 1))
                : (float)chartControl.Properties.BarDistance;

            if (barSpacing <= 0.5f)
                barSpacing = (float)Math.Max(chartControl.Properties.BarDistance, 4.0);

            int steps = mean.Length - 1;
            Vector2[] meanPts = new Vector2[steps + 1];
            Vector2[] upperPts = new Vector2[steps + 1];
            Vector2[] lowerPts = new Vector2[steps + 1];

            for (int h = 0; h <= steps; h++)
            {
                float x = x0 + h * barSpacing;
                meanPts[h] = new Vector2(x, chartScale.GetYByValue(mean[h]));
                upperPts[h] = new Vector2(x, chartScale.GetYByValue(upper[h]));
                lowerPts[h] = new Vector2(x, chartScale.GetYByValue(lower[h]));
            }

            // 1. Shaded confidence cone
            if (dxForecastFillBrush != null && ForecastFillOpacity > 0)
            {
                using (D2D.PathGeometry cone = new D2D.PathGeometry(RenderTarget.Factory))
                {
                    using (GeometrySink sink = cone.Open())
                    {
                        sink.BeginFigure(upperPts[0], FigureBegin.Filled);
                        for (int h = 1; h <= steps; h++)
                            sink.AddLine(upperPts[h]);
                        for (int h = steps; h >= 0; h--)
                            sink.AddLine(lowerPts[h]);
                        sink.EndFigure(FigureEnd.Closed);
                        sink.Close();
                    }

                    RenderTarget.FillGeometry(cone, dxForecastFillBrush);
                }
            }

            // 2. Upper & lower dashed confidence boundaries
            for (int h = 0; h < steps; h++)
            {
                RenderTarget.DrawLine(upperPts[h], upperPts[h + 1], dxForecastEdgeBrush, 1.2f, dxDashedStroke);
                RenderTarget.DrawLine(lowerPts[h], lowerPts[h + 1], dxForecastEdgeBrush, 1.2f, dxDashedStroke);
            }

            // 3. Forecast center line + subtle horizon markers
            for (int h = 0; h < steps; h++)
                RenderTarget.DrawLine(meanPts[h], meanPts[h + 1], dxForecastLineBrush, 2.0f, dxDashedStroke);

            for (int h = 1; h <= steps; h++)
                RenderTarget.FillEllipse(new Ellipse(meanPts[h], 2.2f, 2.2f), dxForecastLineBrush);
        }
        #endregion

        #region Properties
        [NinjaScriptProperty]
        [Range(1, 20)]
        [Display(Name = "AR Order (N)", Description = "Orden N del modelo autorregresivo sobre las diferencias de precio ARI(N,1).", Order = 1, GroupName = "1. AR(N) Model")]
        public int ArOrder { get; set; }

        [NinjaScriptProperty]
        [Range(10, 500)]
        [Display(Name = "Estimation Window", Description = "Número de velas de la ventana móvil para estimar los coeficientes AR(N) por OLS-Ridge.", Order = 2, GroupName = "1. AR(N) Model")]
        public int EstimationWindow { get; set; }

        [NinjaScriptProperty]
        [Display(Name = "Include Intercept (Drift)", Description = "Incluye término constante de deriva c en la ecuación AR(N).", Order = 3, GroupName = "1. AR(N) Model")]
        public bool IncludeIntercept { get; set; }

        [NinjaScriptProperty]
        [Range(0.0001, 10.0)]
        [Display(Name = "Ridge Lambda", Description = "Factor de regularización Ridge (escala-invariante) para estabilizar la estimación OLS.", Order = 4, GroupName = "1. AR(N) Model")]
        public double RidgeLambda { get; set; }

        [NinjaScriptProperty]
        [Range(0.1, 0.99)]
        [Display(Name = "Max AR Stability Sum", Description = "Límite máximo de suma(|phi_i|) para garantizar estacionariedad en la predicción multi-paso.", Order = 5, GroupName = "1. AR(N) Model")]
        public double MaxArSum { get; set; }

        [NinjaScriptProperty]
        [Range(0.001, 100.0)]
        [Display(Name = "Process Noise Multiplier (Q)", Description = "Multiplicador sobre la varianza residual adaptativa para el ruido de proceso Q.", Order = 1, GroupName = "2. Kalman & Confidence")]
        public double ProcessNoiseMultiplier { get; set; }

        [NinjaScriptProperty]
        [Range(0.001, 100.0)]
        [Display(Name = "Measurement Noise Multiplier (R)", Description = "Multiplicador sobre la varianza residual adaptativa para el ruido de medición R.", Order = 2, GroupName = "2. Kalman & Confidence")]
        public double MeasurementNoiseMultiplier { get; set; }

        [NinjaScriptProperty]
        [Range(0.1, 5.0)]
        [Display(Name = "Confidence Multiplier (k)", Description = "Multiplicador de desviación estándar para las bandas (1.96 ≈ 95%, 2.0 ≈ 95.4%).", Order = 3, GroupName = "2. Kalman & Confidence")]
        public double ConfidenceMultiplier { get; set; }

        [NinjaScriptProperty]
        [Display(Name = "Include Obs Noise (R) in Bands", Description = "False: covarianza pura del estado sqrt(P00). True: intervalo de predicción del precio observado sqrt(P00 + R).", Order = 4, GroupName = "2. Kalman & Confidence")]
        public bool IncludeObservationNoiseInBands { get; set; }

        [NinjaScriptProperty]
        [Range(1, 50)]
        [Display(Name = "Forecast Horizon (H)", Description = "Número de velas futuras proyectadas hacia el margen derecho del gráfico.", Order = 1, GroupName = "3. Forecast")]
        public int ForecastHorizon { get; set; }

        [Display(Name = "Show Historical Band Fill", Order = 1, GroupName = "4. Visuals")]
        public bool ShowBandFill { get; set; }

        [XmlIgnore]
        [Display(Name = "Historical Band Fill Color", Order = 2, GroupName = "4. Visuals")]
        public MediaBrush BandFillBrush { get; set; }

        [Browsable(false)]
        public string BandFillBrushSerializable
        {
            get { return Serialize.BrushToString(BandFillBrush); }
            set { BandFillBrush = Serialize.StringToBrush(value); }
        }

        [Range(0, 100)]
        [Display(Name = "Historical Band Fill Opacity (%)", Order = 3, GroupName = "4. Visuals")]
        public int BandFillOpacity { get; set; }

        [Display(Name = "Show Future Forecast", Order = 4, GroupName = "4. Visuals")]
        public bool ShowForecast { get; set; }

        [XmlIgnore]
        [Display(Name = "Forecast Line Color", Order = 5, GroupName = "4. Visuals")]
        public MediaBrush ForecastLineBrush { get; set; }

        [Browsable(false)]
        public string ForecastLineBrushSerializable
        {
            get { return Serialize.BrushToString(ForecastLineBrush); }
            set { ForecastLineBrush = Serialize.StringToBrush(value); }
        }

        [XmlIgnore]
        [Display(Name = "Forecast Cone Fill Color", Order = 6, GroupName = "4. Visuals")]
        public MediaBrush ForecastFillBrush { get; set; }

        [Browsable(false)]
        public string ForecastFillBrushSerializable
        {
            get { return Serialize.BrushToString(ForecastFillBrush); }
            set { ForecastFillBrush = Serialize.StringToBrush(value); }
        }

        [Range(0, 100)]
        [Display(Name = "Forecast Cone Fill Opacity (%)", Order = 7, GroupName = "4. Visuals")]
        public int ForecastFillOpacity { get; set; }

        [Browsable(false)]
        [XmlIgnore]
        public Series<double> Filtered
        {
            get { return Values[0]; }
        }

        [Browsable(false)]
        [XmlIgnore]
        public Series<double> UpperBand
        {
            get { return Values[1]; }
        }

        [Browsable(false)]
        [XmlIgnore]
        public Series<double> LowerBand
        {
            get { return Values[2]; }
        }
        #endregion
    }
}
