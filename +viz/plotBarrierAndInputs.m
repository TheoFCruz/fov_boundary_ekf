function handles = plotBarrierAndInputs(results, labels, varargin)
%PLOTBARRIERANDINPUTS Barrier and applied inputs over time, one column per run.
%
%   handles = viz.plotBarrierAndInputs(results, labels)
%   handles = viz.plotBarrierAndInputs(results, labels, ...
%       'DistanceMargin', 0.1, 'ShowInputs', true, 'Language', "en", ...
%       'Visible', false)
%
% results is a cell array of completed runs on the same time grid, labels
% a string array of their names. Each run gets a column: on top, the
% barrier h the policy saw and the true h (metrics.trueClearance minus
% DistanceMargin); below, unless ShowInputs is false, the applied body
% inputs. Rows share their axis limits so the columns compare directly.
% Language "pt" writes the axis and legend text in Portuguese, for the
% paper. handles.Figure is the figure.

parser = inputParser;
parser.FunctionName = 'viz.plotBarrierAndInputs';
addParameter(parser, 'DistanceMargin', 0.1);
addParameter(parser, 'ShowInputs', true);
addParameter(parser, 'Language', "en");
addParameter(parser, 'Visible', true);
parse(parser, varargin{:});
options = parser.Results;
if ~(islogical(options.Visible) && isscalar(options.Visible) ...
        && islogical(options.ShowInputs) && isscalar(options.ShowInputs) ...
        && ismember(string(options.Language), ["en", "pt"]))
    error('viz:plotBarrierAndInputs:InvalidOption', ...
        'Visible and ShowInputs must be logical scalars; Language "en" or "pt".');
end
visibility = 'off';
if options.Visible
    visibility = 'on';
end
words = struct('PolicyH', "h (policy)", 'TrueH', "h (true)", ...
    'Barrier', "Barrier h (m)", 'Input', "Body input", 'Time', "Time (s)");
if options.Language == "pt"
    words = struct('PolicyH', "h (controlador)", 'TrueH', "h (real)", ...
        'Barrier', "Barreira h (m)", 'Input', "Entrada", 'Time', "Tempo (s)");
end

numRuns = numel(results);
numRows = 1 + options.ShowInputs;
figureHandle = figure('Name', 'Barrier and inputs', 'Color', 'w', 'Visible', visibility);
layout = tiledlayout(figureHandle, numRows, numRuns, 'TileSpacing', 'compact');
barrierAxes = gobjects(1, numRuns);
inputAxes = gobjects(1, numRuns);
for k = 1:numRuns
    result = results{k};
    time = result.Time(1:end-1);
    barrier = cellfun(@(diagnostic) diagnostic.BarrierValue, result.PolicyDiagnostics);
    trueBarrier = metrics.trueClearance(result) - options.DistanceMargin;

    % Top: the h the policy acted on, against the true h.
    barrierAxes(k) = nexttile(layout, k);
    hold(barrierAxes(k), 'on');
    plot(barrierAxes(k), time, barrier, 'Color', [0.00, 0.45, 0.74], ...
        'LineWidth', 1.0, 'DisplayName', words.PolicyH);
    plot(barrierAxes(k), result.Time, trueBarrier, 'Color', [0.10, 0.10, 0.10], ...
        'LineWidth', 1.0, 'DisplayName', words.TrueH);
    yline(barrierAxes(k), 0, '--', 'Color', [0.5, 0.5, 0.5], 'HandleVisibility', 'off');
    title(barrierAxes(k), labels(k));
    grid(barrierAxes(k), 'on');
    if ~options.ShowInputs
        xlabel(barrierAxes(k), words.Time);
        continue
    end

    % Bottom: the applied body inputs.
    inputAxes(k) = nexttile(layout, numRuns + k);
    stairs(inputAxes(k), time, result.ObserverInput, 'LineWidth', 1.0);
    ylim(inputAxes(k), 'padded');
    xlabel(inputAxes(k), words.Time);
    grid(inputAxes(k), 'on');
end
ylabel(barrierAxes(1), words.Barrier);
legend(barrierAxes(1), 'Location', 'best');
linkaxes(barrierAxes, 'xy');
if options.ShowInputs
    ylabel(inputAxes(1), words.Input);
    legend(inputAxes(1), 'v_x (m/s)', 'v_y (m/s)', '\omega (rad/s)', 'Location', 'best');
    linkaxes(inputAxes, 'xy');
end
handles = struct('Figure', figureHandle);
end
