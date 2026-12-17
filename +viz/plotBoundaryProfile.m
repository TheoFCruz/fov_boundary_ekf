function handles = plotBoundaryProfile(result, frame, varargin)
%PLOTBOUNDARYPROFILE The EKF's predicted and corrected boundary at one sample.
%
%   handles = viz.plotBoundaryProfile(result, frame)
%   handles = viz.plotBoundaryProfile(result, frame, 'Language', "pt", ...
%       'Visible', false)
%
% Range against beam angle at logged sample frame of a boundary-EKF run:
% the true first boundary (noiseless cast), the noisy scan, the prediction
% mu_bar with its +-2 sigma band (belief.PredictedMean/PredictedVariance),
% and the corrected mean. Predicted beams that are not plain interpolation
% (edge, new occlusion, disoccluded, newly explored) are marked by type.
% Language "pt" writes the text in Portuguese, for the paper.
% handles.Figure is the figure.

parser = inputParser;
parser.FunctionName = 'viz.plotBoundaryProfile';
addParameter(parser, 'Language', "en");
addParameter(parser, 'Visible', true);
parse(parser, varargin{:});
options = parser.Results;
belief = result.Beliefs{frame};
if ~(islogical(options.Visible) && isscalar(options.Visible) ...
        && ismember(string(options.Language), ["en", "pt"]))
    error('viz:plotBoundaryProfile:InvalidOption', ...
        'Visible must be a logical scalar; Language "en" or "pt".');
end
if ~isfield(belief, 'PredictedMean') || all(isnan(belief.PredictedMean))
    error('viz:plotBoundaryProfile:NoPrediction', ...
        'Sample %d has no logged prediction (boundary EKF, after the first scan).', frame);
end
visibility = 'off';
if options.Visible
    visibility = 'on';
end

words = struct('Truth', "True boundary", 'Scan', "Scan", ...
    'Band', "Prediction \pm 2\sigma", 'Prediction', "Prediction", ...
    'Posterior', "Corrected mean", 'Angle', "Beam angle (deg)", 'Range', "Range (m)", ...
    'Labels', ["Edge", "New occlusion", "Disoccluded", "Newly explored"]);
if options.Language == "pt"
    words = struct('Truth', "Fronteira real", 'Scan', "Leitura", ...
        'Band', "Predição \pm 2\sigma", 'Prediction', "Predição", ...
        'Posterior', "Média corrigida", 'Angle', "Ângulo do feixe (°)", ...
        'Range', "Alcance (m)", ...
        'Labels', ["Aresta", "Oclusão nova", "Desocluído", "Recém-explorado"]);
end

angles = rad2deg(belief.Angles(:));
predicted = belief.PredictedMean(:);
sigma = sqrt(max(belief.PredictedVariance(:), 0));
truth = result.RawCasts{frame}.Distances(:);
scan = result.Scans{frame}.Ranges(:);

figureHandle = figure('Name', 'Boundary profile', 'Color', 'w', 'Visible', visibility);
ax = axes(figureHandle);
hold(ax, 'on');

% The prediction band, clipped to the sensor's range interval.
upper = min(predicted + 2 * sigma, belief.MaxRange);
lower = max(predicted - 2 * sigma, 0);
fill(ax, [angles; flipud(angles)], [upper; flipud(lower)], [0.00, 0.31, 0.78], ...
    'FaceAlpha', 0.15, 'EdgeColor', 'none', 'DisplayName', words.Band);
plot(ax, angles, truth, '-', 'Color', [0.1, 0.1, 0.1], 'LineWidth', 1.2, ...
    'DisplayName', words.Truth);
plot(ax, angles, scan, '.', 'Color', [0.55, 0.55, 0.55], 'MarkerSize', 7, ...
    'DisplayName', words.Scan);
plot(ax, angles, predicted, '--', 'Color', [0.00, 0.31, 0.78], 'LineWidth', 1.0, ...
    'DisplayName', words.Prediction);
plot(ax, angles, belief.Mean(:), '-', 'Color', [0.00, 0.31, 0.78], 'LineWidth', 1.2, ...
    'DisplayName', words.Posterior);

% Predicted beams handled by the special cases, marked by type.
types = ["edge", "overlap", "disoccluded", "new"];
markers = ["s", "d", "o", "^"];
colors = [0.90, 0.50, 0.05; 0.20, 0.60, 0.20; 0.75, 0.15, 0.10; 0.45, 0.20, 0.65];
for t = 1:numel(types)
    isType = belief.Labels(:) == types(t);
    if any(isType)
        plot(ax, angles(isType), predicted(isType), markers(t), 'Color', colors(t, :), ...
            'MarkerFaceColor', colors(t, :), 'MarkerSize', 4, ...
            'DisplayName', words.Labels(t));
    end
end

% Positive angles are to the observer's left: reverse the axis to match the view.
set(ax, 'XDir', 'reverse');
xlim(ax, [min(angles), max(angles)]);
ylim(ax, [0, 1.05 * belief.MaxRange]);
xlabel(ax, words.Angle);
ylabel(ax, words.Range);
grid(ax, 'on');
legend(ax, 'Location', 'southoutside', 'NumColumns', 3);
handles = struct('Figure', figureHandle);
end
