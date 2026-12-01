# RIEKF-Based Active SLAM for 3D Exploration

MATLAB code for **Invariant EKF Based Active SLAM for 3D Exploration with Frontier-Guided Uncertainty-Aware Action Selection**.

This README describes the MATLAB experiments reported in the paper: Monte Carlo exploration, trajectory visualization, NEES comparisons, and local action-evaluation timing.

## 1. Main Monte Carlo experiments

Edit the configuration near the beginning of `active.m`, then run:

```matlab
active
```

The paper configuration uses:

```matlab
idfList = [44 34 53];
methodsToRun = {'RIEKF_active', 'RIEKF_active_det', ...
    'RIEKF_util', 'EKF_util', 'EKF_active', 'RIEKF_circle'};
indexSigmaList = [2 4];
numMonteCarloRuns = 100;
monteCarloBaseMultiplier = 100;
noiseSourceMode = 'generate';
noiseSeedBase = 20261029;
skipCompletedCases = true;
useParallel = true;
```

### Main settings


| Setting                    | Meaning                                                                                       |
| -------------------------- | --------------------------------------------------------------------------------------------- |
| `idfList`                  | Environment IDs to run, as listed below.                                                      |
| `methodsToRun`             | Method groups to run, as listed below.                                                        |
| `indexSigmaList`           | Noise levels, as described below.                                                             |
| `numMonteCarloRuns`        | Number of runs per environment, noise level, and method.                                      |
| `monteCarloBaseMultiplier` | Converts MC ordinals into saved case IDs.                                                     |
| `noiseSeedBase`            | Base seed for deterministic Gaussian noise generation.                                        |
| `skipCompletedCases`       | If `true`, skip cases whose result files already exist.                                       |
| `useParallel`              | Enable or disable parallel execution. Parallel execution requires Parallel Computing Toolbox. |
| `parallelWorkers`          | Number of workers. if `[]`, use the MATLAB default.                                           |



| Entry in `methodsToRun` | Corresponding methods in the paper |
| ----------------------- | ---------------------------------- |
| `'RIEKF_active'`        | RIEKF-tr **and** RIEKF-glb         |
| `'RIEKF_active_det'`    | RIEKF-det                          |
| `'RIEKF_util'`          | RIEKF-util                         |
| `'RIEKF_circle'`        | RIEKF-s&l                          |
| `'EKF_active'`          | EKF-tr **and** EKF-glb             |
| `'EKF_util'`            | EKF-util                           |



| Entry in `idfList` | Corresponding name in the paper |
| ------------------ | ------------------------------- |
| 44                 | Cor                             |
| 34                 | RC                              |
| 53                 | NUF                             |



| Entry in `indexSigmaList` | Corresponding noise level in the paper | Standard deviations                                                                                     |
| ------------------------- | -------------------------------------- | ------------------------------------------------------------------------------------------------------- |
| 2                         | (i)                                    | 0.01 rad for rotational odometry noise; 0.01 m for translational odometry and feature-observation noise |
| 4                         | (ii)                                   | 0.03 rad and 0.03 m, respectively                                                                       |


Thus, the full configuration runs eight methods, giving 4,800 individual runs. 

For a small initial run, set:

```matlab
idfList = 44;
indexSigmaList = 2;
numMonteCarloRuns = 3;
```

Keep `batchMode = true` near the beginning of all three simulation functions (`func_RIEKF_active.m`, `func_EKF_active.m`, and `func_RIEKF_circle.m`) during batch experiments. This disables trajectory rendering.

### Run indices and output

The saved case ID is:

```matlab
index = 100 * index_sigma + mcRun;
```

For MC runs 1–100, the IDs are `201:300` at noise level (i) and `401:500` at noise level (ii). Increasing or reducing the number of runs does not change the multiplier.

To select a particular subset instead of starting from run 1, set, for example:

```matlab
indexSigmaList = [2 4];
monteCarloIndicesPerSigma = {251:300, 451:500}; % MC runs 51–100
```

Leave `indexListOverride = []`. Leave `monteCarloIndicesPerSigma = []` when using `numMonteCarloRuns`.

Results are saved in `2result/` and `4result/`. For example:

```text
2result/201RIEKF_active2044.mat
```

is RIEKF-tr, Cor, noise level (i), MC run 1 (`op=2`, `explore=0`). Batch settings and execution summaries are saved in `batch_logs/`.

Existing result files are identified by their filenames, not by a comparison of all parameter settings. With `skipCompletedCases = false`, matching cases are rerun and their result files are overwritten.

When changing the noise seed or other experiment settings, save the new results separately to avoid mixing different configurations.

## 2. Export Monte Carlo tables

After generating the selected results, run:

```matlab
export_MC_table;
```

The explicit configuration in `export_MC_table.m` controls the environment order, noise levels, method order, MC selection, and enabled metrics. For example:

```matlab
export_MC_table(struct('mcRuns', 51:100));
```

The Excel workbook includes `Summary`, `Stats`, `RunData`, and `Settings` sheets. The paper metrics use all selected runs for observed-feature count, coverage, and mean per-step planning time; errors, NEES, steps, and translational length use each method's own successful runs. Additional all-run error columns are also provided. Metrics and their output order can be changed through `cfg.metrics`.

A run is successful when it ends with `endReason = 'noFrontier'`, reaches at least 95% coverage, and does not exceed the 1,000-step limit.

## 3. NEES plots

Run the Monte Carlo experiments first. `compare_NEES.m` reads saved result files.

```matlab
compare_NEES(4, 2, 53);         % NUF, noise (ii)
```

The full interface is:

```matlab
[stats, fig, cfg] = compare_NEES( ...
    index_sigma, op, id_f, seriesStepGap, saveCompareFigures, options);
```

For example:

```matlab
options = struct('mcRuns', 51:100, ...
                 'population', 'success', ...
                 'minContributorFraction', 0.5);
compare_NEES(2, 2, 44, 10, true, options);
```


| Parameter                        | Meaning                                                                                                                           |
| -------------------------------- | --------------------------------------------------------------------------------------------------------------------------------- |
| `index_sigma`, `id_f`            | Noise preset and environment ID.                                                                                                  |
| `op`                             | Set to `2` for the exploration experiments.                                                                                       |
| `seriesStepGap`                  | Plot one sample every this many steps. Default is `10`. This is subsampling, not smoothing.                                       |
| `saveCompareFigures`             | Save outputs if `true`.                                                                                                           |
| `options.mcRuns`                 | MC ordinals to include. All requested result files must exist.                                                                    |
| `options.population`             | `'success'` for each method's successful runs, or `'all'`.                                                                        |
| `options.minContributorFraction` | Minimum fraction of the selected population contributing at a step. Default is `0.5`. Set to `0` to remove the fractional cutoff. |
| `options.minContributors`        | Absolute minimum number of valid runs. Default is `1`.                                                                            |


The comparison includes RIEKF-tr, EKF-tr, RIEKF-util, EKF-util, RIEKF-glb, and EKF-glb, in that legend order. It plots normalized robot-pose and feature-position NEES, averaging valid samples separately at each step. Saved figures and statistics are written to `fig_NEES/`.

## 4. Individual runs and trajectory visualization

### Detailed example: RIEKF-tr

1. Open `func_RIEKF_active.m` and change the active assignment near the top to:
  ```matlab
   batchMode = false;
  ```
2. From the code directory, prepare paths and the figure-output folder:
  ```matlab
   addpath('cmpt_units', 'env', 'planner', 'SLAM', 'noise');
   if ~exist('fig', 'dir'), mkdir('fig'); end
  ```
3. Configure and run one case:
  ```matlab
   mcRun = 1;
   index_sigma = 2;            % 2: noise (i); 4: noise (ii)
   index = 100 * index_sigma + mcRun;
   id_f = 44;                  % 44: Cor; 34: RC; 53: NUF
   op = 2;                     % exploration experiments
   op = 2;
   opts = struct('seedBase', 20261029);

   func_RIEKF_active(index, index_sigma, 0, id_f, op, opts);
  ```

The arguments are the saved case ID, noise preset ID, action-selection flag, environment ID, execution setting, and noise options. For the `func_*_active` functions, `explore=0` enables local uncertainty evaluation; `explore=1` selects actions by proximity to the current sub-goal. The environment and MC run can be changed independently.

The RIEKF-tr function renders the final trajectory by default. MATLAB figures are saved under `fig/`, and the numerical result is saved under the corresponding noise-level result directory. An individual run overwrites an existing result with the same filename.

For live trajectory updates, set these visualization fields in the simulation function:

```matlab
vizCfg.drawOnlyFinal = false;
vizCfg.realtime = true;
```

Live rendering adds overhead, so use batch mode for timing comparisons.

### Commands for the other paper methods

Use the same variables defined above. Set `batchMode = false` in the function being called: `func_RIEKF_active.m` for the RIEKF tr/det/util/glb methods, `func_EKF_active.m` for the EKF methods, and `func_RIEKF_circle.m` for s&l.

```matlab
% RIEKF-det
func_RIEKF_active(index, index_sigma, 0, id_f, op, opts, 'det');

% RIEKF-util
func_RIEKF_active(index, index_sigma, 1, id_f, op, opts, 'trace', 'util');

% RIEKF-s&l (this function does not take an explore argument)
func_RIEKF_circle(index, index_sigma, id_f, op, opts);

% RIEKF-glb
func_RIEKF_active(index, index_sigma, 1, id_f, op, opts);

% EKF-tr
func_EKF_active(index, index_sigma, 0, id_f, op, opts);

% EKF-util
func_EKF_active(index, index_sigma, 1, id_f, op, opts, 'trace', 'util');

% EKF-glb
func_EKF_active(index, index_sigma, 1, id_f, op, opts);
```

Use the same `index`, `index_sigma`, and `opts.seedBase` across methods to retain the same noise-generation configuration. Restore `batchMode = true` before running `active.m` again.

### Plot an environment and its features

```matlab
plotEnv(44);
```

## 5. Action-evaluation time versus feature count

Run this experiment independently of the exploration MC experiments:

```matlab
active_M
```

`active_M.m` calls `func_feature_timing_core.m`, saves the timing results, and plots the mean local action-evaluation time against feature count. No separate preprocessing or plotting script is required.

The comparison uses RIEKF-trace, RIEKF-det, EKF-trace, and EKF-det, with all generated features observable. It measures candidate-action covariance prediction and uncertainty evaluation time.

Edit the following settings near the beginning of `active_M.m` if needed:


| Setting                                              | Meaning                                                                 |
| ---------------------------------------------------- | ----------------------------------------------------------------------- |
| `featureCounts`                                      | Feature counts to evaluate. Current setting is `1:30:301`.              |
| `numExperiments`                                     | Repetitions per feature count. Current setting is `10`.                 |
| `methodsToRun`                                       | Methods to compare.                                                     |
| `benchmarkId`                                        | Benchmark identifier used in the output directory and random-map seeds. |
| `useParallel`, `parallelWorkers`                     | Parallel execution settings.                                            |
| `opts.xyRange`, `opts.zRange`                        | Bounds for generated features.                                          |
| `opts.sigma_head`, `opts.sigma_odem`, `opts.sigma_r` | Noise standard deviations for this benchmark.                           |


Keep `opts.numSteps = 4` for the implemented initialization, warm-up, and timed-step sequence. The local evaluator uses nine candidate actions. At each feature count and repetition, all four variants use the same generated feature map.

Results are saved in `result_M/bench_003/` for `benchmarkId = 3`. Rerunning the same compatible configuration fills missing entries and replots the saved results. Changing `benchmarkId` creates a separate benchmark directory and changes the random-map seeds. Planning times depend on the machine and execution settings.