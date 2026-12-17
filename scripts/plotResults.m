%PLOTRESULTS Write the results tables and figures from saved runs.
%
% Reads what scripts/generateResults.m saved in results/ (runs.csv and
% <scenario>/runs/<source>_seed<k>.mat) and writes, without simulating:
%
%   results/results.csv, results.tex  mean and std over the seeds per scenario
%                                     and source; the .tex file is a booktabs
%                                     tabular for a two-column table*, in
%                                     Portuguese, with a decimal comma
%   results/<scenario>/<source>_summary.{pdf,png}       trajectories and h
%   results/<scenario>/<source>_qp.{pdf,png}            QP diagnostics
%   results/<scenario>/comparison_t<time>.{pdf,png}     the frame sources side
%       by side at the key times, true FoV included (viz.animateComparison)
%   results/<scenario>/barrier_inputs.{pdf,png}         policy and true h,
%       and optionally the inputs, one column per detail source
%       (viz.plotBarrierAndInputs)
%
% The comparison and barrier figures are for the paper: Portuguese text and
% 8 pt fonts, exported at their printed size in the IEEE two-column layout
% (FrameSize and DetailSize, width and height in cm: a column is 8.9 cm, the
% page 18.1 cm), so they are included at \columnwidth or \textwidth without
% scaling. The summary and QP figures stay in English. Figures come from
% figureSeed. PDFs are vector graphics for the paper; PNGs
% are for quick viewing. Takes about a minute.

run('startup.m');

% --- Settings ---
figureSeed = 1;
sources = ["oracle", "latest", "filter", "filter-conservative"];
sourceLabels = ["(i) Oráculo", "(ii) Leitura mais recente", "(iii) EKF", ...
    "(iv) EKF, η = 0"];

% Per scenario. FrameSources and KeyTimes: the side-by-side frames, at
% fractions of the run (1 = the final frame, which shows the full
% trajectories). DetailSources and ShowInputs: the barrier figure, with or
% without the inputs below. EstimationSource: the boundary-EKF source whose
% runs get the per-beam-type estimation table and the boundary-profile
% figure ("" for none). Summary and QP figures are written for every source
% with a saved run.
plots = struct('Name', {}, 'FrameSources', {}, 'KeyTimes', {}, 'FrameSize', {}, ...
    'DetailSources', {}, 'ShowInputs', {}, 'DetailSize', {}, 'EstimationSource', {});
plots(end + 1) = struct('Name', "boxInFrontOfWall", 'FrameSources', sources, ...
    'KeyTimes', [0.25, 0.5, 0.75], 'FrameSize', [18, 6.2], ...
    'DetailSources', ["latest", "filter"], 'ShowInputs', false, 'DetailSize', [8.8, 4.8], ...
    'EstimationSource', "");
plots(end + 1) = struct('Name', "clutteredField", 'FrameSources', "filter", ...
    'KeyTimes', 1, 'FrameSize', [8.8, 7.6], ...
    'DetailSources', "filter", 'ShowInputs', true, 'DetailSize', [8.8, 8], ...
    'EstimationSource', "filter");

outputRoot = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'results');

% Tables: seed statistics from the per-run rows.
runs = readtable(fullfile(outputRoot, 'runs.csv'), 'TextType', 'string');
summary = summarizeSeeds(runs);
writetable(summary, fullfile(outputRoot, 'results.csv'));
writeLatexTable(summary, fullfile(outputRoot, 'results.tex'), numel(unique(runs.Seed)));
disp(summary);

for plotIndex = 1:numel(plots)
    setting = plots(plotIndex);
    scenarioFolder = fullfile(outputRoot, setting.Name);
    fprintf('Plotting %s ...\n', setting.Name);

    % Load the figure seed's run of every source that was simulated.
    results = cell(1, numel(sources));
    distanceMargin = NaN;
    for sourceIndex = 1:numel(sources)
        runPath = fullfile(scenarioFolder, 'runs', ...
            sprintf('%s_seed%d.mat', sources(sourceIndex), figureSeed));
        if ~isfile(runPath)
            continue
        end
        saved = load(runPath, 'result', 'distanceMargin');
        results{sourceIndex} = saved.result;
        distanceMargin = saved.distanceMargin;

        stem = fullfile(scenarioFolder, sources(sourceIndex));
        handles = viz.plotSimulationSummary(saved.result, 'Visible', false);
        saveFigure(handles.Figure, stem + "_summary", [24, 10.5]);
        close(handles.Figure);
        handles = viz.plotControlDiagnostics(saved.result, 'Visible', false);
        saveFigure(handles.Figure, stem + "_qp", [15, 13]);
        close(handles.Figure);
    end

    % Side-by-side frames at the key times, with the true visible polygon.
    [~, frameIndices] = ismember(setting.FrameSources, sources);
    comparison = viz.animateComparison(results(frameIndices), ...
        sourceLabels(frameIndices), 'Language', "pt", 'Visible', false, 'AutoPlay', false);
    time = results{frameIndices(1)}.Time;
    for fraction = setting.KeyTimes
        [~, frame] = min(abs(time - (time(1) + fraction * (time(end) - time(1)))));
        comparison.UpdateFrame(frame);
        saveFigure(comparison.Figure, fullfile(scenarioFolder, ...
            sprintf('comparison_t%05.2f', time(frame))), setting.FrameSize, 8);
    end
    close(comparison.Figure);

    % Policy and true h (and the inputs), one column per detail source.
    [~, detailIndices] = ismember(setting.DetailSources, sources);
    handles = viz.plotBarrierAndInputs(results(detailIndices), ...
        sourceLabels(detailIndices), 'DistanceMargin', distanceMargin, ...
        'ShowInputs', setting.ShowInputs, 'Language', "pt", 'Visible', false);
    saveFigure(handles.Figure, fullfile(scenarioFolder, 'barrier_inputs'), ...
        setting.DetailSize, 8);
    close(handles.Figure);

    % FoV estimation: per-beam-type table over every seed, and the boundary
    % profile at the figure seed's sample with the most returning beams
    % among those with at least one disoccluded or newly explored beam.
    if setting.EstimationSource == ""
        continue
    end
    seedFiles = dir(fullfile(scenarioFolder, 'runs', setting.EstimationSource + "_seed*.mat"));
    estimationRuns = cell(1, numel(seedFiles));
    for k = 1:numel(seedFiles)
        saved = load(fullfile(seedFiles(k).folder, seedFiles(k).name), 'result');
        estimationRuns{k} = saved.result;
    end
    report = metrics.filterConsistency(estimationRuns);
    metrics.printFilterConsistency(report);
    writeEstimationTable(report, fullfile(scenarioFolder, 'estimation.tex'), ...
        numel(estimationRuns));

    [~, estimationIndex] = ismember(setting.EstimationSource, sources);
    result = results{estimationIndex};
    hypothesisCount = cellfun(@(belief) sum(belief.Labels == "disoccluded" ...
        | belief.Labels == "new"), result.Beliefs);
    hypothesisCount(1) = 0;   % the first scan has no prediction
    returnCount = cellfun(@(cast) sum(cast.IsOccluded), result.RawCasts);
    [~, frame] = max(returnCount .* (hypothesisCount > 0));
    handles = viz.plotBoundaryProfile(result, frame, 'Language', "pt", 'Visible', false);
    saveFigure(handles.Figure, fullfile(scenarioFolder, 'profile'), [8.8, 7], 8);
    close(handles.Figure);
    fprintf('Boundary profile at t = %.2f s (sample %d, %d returns, %d hypothesis beams)\n', ...
        result.Time(frame), frame, returnCount(frame), hypothesisCount(frame));
end
fprintf('Results written to %s\n', outputRoot);

function summary = summarizeSeeds(runs)
%SUMMARIZESEEDS Mean and std over seeds per scenario and source, in run order.

metricNames = ["VisiblePercent", "HiddenTime", "MinTrueBarrier", "TrueMarginTime", ...
    "InfeasibleSteps", "ActivePercent", "MinBarrier", "InputChangeRate", ...
    "PathLength", "BoundaryRmse", "SurfaceNees", "StepTime"];
groups = unique(runs(:, {'Scenario', 'Source', 'SourceKey'}), 'stable');
summary = groups;
for name = metricNames
    means = zeros(height(groups), 1);
    stds = zeros(height(groups), 1);
    for g = 1:height(groups)
        inGroup = runs.Scenario == groups.Scenario(g) & runs.Source == groups.Source(g);
        means(g) = mean(runs.(name)(inGroup));
        stds(g) = std(runs.(name)(inGroup));
    end
    summary.(name + "Mean") = means;
    summary.(name + "Std") = stds;
end
end

function saveFigure(figureHandle, stem, sizeCm, fontPoints)
%SAVEFIGURE Export a figure as vector PDF and PNG at sizeCm = [width, height].
%
% exportgraphics lays the figure out at the requested size, so fonts keep
% their size in points (fontPoints, when given) on the printed page.

if nargin > 3
    fontsize(figureHandle, fontPoints, 'points');
end
sizeOptions = {'Width', sizeCm(1), 'Height', sizeCm(2), 'Units', 'centimeters'};
exportgraphics(figureHandle, stem + ".pdf", 'ContentType', 'vector', sizeOptions{:});
exportgraphics(figureHandle, stem + ".png", 'Resolution', 150, sizeOptions{:});
end

function writeLatexTable(summary, path, numSeeds)
%WRITELATEXTABLE Write the seed means (+- std where it matters) as booktabs.
%
% Ten centered columns, with one italic row per scenario instead of a
% scenario column; sized for a two-column table* at \footnotesize. Visibility is 100% in every run,
% so it is stated in the caption; the generated file records the minimum
% in a comment. The oracle's belief is the raw scan, so its RMSE and NEES
% are shown as "--".

sourceNames = dictionary(["oracle", "latest", "filter", "filter-conservative"], ...
    ["(i) Or\'aculo", "(ii) Leitura", "(iii) EKF", "(iv) EKF, $\eta = 0$"]);

file = fopen(path, 'w');
cleanup = onCleanup(@() fclose(file));
fprintf(file, ['%% Generated by scripts/plotResults.m (mean and $\\pm$ std over ', ...
    '%d seeds); needs \\usepackage{booktabs}.\n'], numSeeds);
fprintf(file, '%% Minimum share of time with the leader truly visible: %.1f%%.\n', ...
    min(summary.VisiblePercentMean));
fprintf(file, '\\begin{tabular}{@{}lccccccccc@{}}\n\\toprule\n');
fprintf(file, ['Fonte & $h^{\\mathrm{real}}_{\\min}$ (m) & $t_{h<0}$ (s) & Infact. & Ativo (\\%%) ', ...
    '& $\\Delta u$ (s$^{-1}$) & Caminho (m) & RMSE (m) & NEES & ms/passo \\\\\n']);
for k = 1:height(summary)
    if k == 1 || summary.Scenario(k) ~= summary.Scenario(k - 1)
        fprintf(file, '\\midrule\n\\multicolumn{10}{@{}l}{\\textit{%s}} \\\\\n', ...
            summary.Scenario(k));
    end
    rmse = '--';
    if summary.SourceKey(k) ~= "oracle"
        rmse = number(summary.BoundaryRmseMean(k), '%.3f');
    end
    nees = '--';
    if ~isnan(summary.SurfaceNeesMean(k))
        nees = number(summary.SurfaceNeesMean(k), '%.2f');
    end
    fprintf(file, '%s & %s & %s & %s & %s & %s & %s & %s & %s & %s \\\\\n', ...
        sourceNames(summary.SourceKey(k)), ...
        meanStd(summary.MinTrueBarrierMean(k), summary.MinTrueBarrierStd(k), '%.3f'), ...
        meanStd(summary.TrueMarginTimeMean(k), summary.TrueMarginTimeStd(k), '%.2f'), ...
        meanStd(summary.InfeasibleStepsMean(k), summary.InfeasibleStepsStd(k), '%.0f'), ...
        number(summary.ActivePercentMean(k), '%.0f'), ...
        meanStd(summary.InputChangeRateMean(k), summary.InputChangeRateStd(k), '%.2f'), ...
        number(summary.PathLengthMean(k), '%.2f'), rmse, nees, ...
        number(summary.StepTimeMean(k), '%.0f'));
end
fprintf(file, '\\bottomrule\n\\end{tabular}\n');
end

function writeEstimationTable(report, path, numRuns)
%WRITEESTIMATIONTABLE Per-beam-type EKF statistics as a booktabs tabular.
%
% One row per predicted beam type with a return (metrics.filterConsistency
% labels): number of beams pooled over the runs, RMSE of the prediction and
% of the corrected mean, mean NIS of the prediction, mean NEES of the
% corrected mean, and the share of beams the gate re-initialised.
% No-return beams (predicted and measured at MaxRange, error near zero) are
% left out and their share recorded in a comment. Portuguese, decimal comma.

types = ["blend", "edge", "overlap", "disoccluded", "new"];
names = ["Interpolado", "Aresta", "Oclus\~ao nova", "Desoclu\'{\i}do", ...
    "Rec\'em-explorado"];
perLabel = report.PerLabel;
noReturnShare = 100 * sum(perLabel.Count(perLabel.Label == "no-return")) ...
    / sum(perLabel.Count);

file = fopen(path, 'w');
cleanup = onCleanup(@() fclose(file));
fprintf(file, ['%% Generated by scripts/plotResults.m (boundary EKF, %d runs ', ...
    'pooled); needs \\usepackage{booktabs}.\n'], numRuns);
fprintf(file, '%% No-return beams (left out): %.1f%% of all beams.\n', noReturnShare);
fprintf(file, '\\begin{tabular}{@{}lcccccc@{}}\n\\toprule\n');
fprintf(file, ['Feixe & $N$ & $e_{\\mathrm{pred}}$ (m) & $e_{\\mathrm{corr}}$ (m) ', ...
    '& NIS & NEES & Reinic. (\\%%) \\\\\n\\midrule\n']);
for t = 1:numel(types)
    row = perLabel(perLabel.Label == types(t), :);
    if isempty(row)
        continue
    end
    fprintf(file, '%s & %s & %s & %s & %s & %s & %s \\\\\n', names(t), ...
        number(row.Count, '%d'), number(row.PredictionRMSE, '%.3f'), ...
        number(row.RMSE, '%.3f'), number(row.MeanNIS, '%.2f'), ...
        number(row.MeanNEES, '%.2f'), number(100 * row.GateFailureRate, '%.1f'));
end
fprintf(file, '\\bottomrule\n\\end{tabular}\n');
end

function text = meanStd(meanValue, stdValue, format)
%MEANSTD One "mean +- std" cell with a decimal comma.

text = sprintf('$%s \\pm %s$', decimalComma(meanValue, format), ...
    decimalComma(stdValue, format));
end

function text = number(value, format)
%NUMBER One plain cell with a decimal comma.

text = sprintf('$%s$', decimalComma(value, format));
end

function text = decimalComma(value, format)
%DECIMALCOMMA Format a number with LaTeX's math-safe decimal comma.

text = strrep(sprintf(format, value), '.', '{,}');
end
