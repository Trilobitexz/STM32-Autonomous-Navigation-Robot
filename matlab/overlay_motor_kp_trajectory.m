% Overlay the 0:0.5:6.5 motor-Kp runs from the long-term history CSV.
% Paths are estimated from encoder odometry; the shared origin is aligned.

csvPath = 'C:\我的\大學\大三上\自主專題\PID測試資料\pid_history.csv';
outputPath = fullfile(fileparts(mfilename('fullpath')), ...
    'motor_kp_trajectory_overlay_0_6_5.png');
minimumKp = 0;
maximumKp = 6.5;
straightnessLimit = 0.90;

if ~isfile(csvPath)
    error('History CSV was not found: %s', csvPath);
end
history = readtable(csvPath, 'TextType', 'string');
requiredColumns = ["run_id", "sample_index", "motor_kp", "route_id", ...
    "odom_x_cm", "odom_y_cm", "odom_interval_valid"];
if ~all(ismember(requiredColumns, string(history.Properties.VariableNames)))
    error('History CSV is missing required motor-Kp or odometry columns.');
end

candidateRows = isfinite(history.motor_kp) & ...
    history.motor_kp >= minimumKp & history.motor_kp <= maximumKp;
candidateIds = unique(history.run_id(candidateRows), 'stable');
if isempty(candidateIds)
    error('No logged motor Kp runs were found in the range 0 to 6.5.');
end

figureHandle = figure('Name', 'Motor Kp Trajectory Overlay', ...
    'Color', 'w', 'Position', [100 100 1120 850]);
ax = axes(figureHandle);
hold(ax, 'on');
colormap(ax, turbo(256));
caxis(ax, [minimumKp maximumKp]);
colorMap = turbo(256);
keptKp = zeros(0, 1);
excludedStraight = 0;
excludedRouteLabel = 0;
excludedInvalid = 0;

for runIndex = 1:numel(candidateIds)
    run = history(history.run_id == candidateIds(runIndex), :);
    run = sortrows(run, 'sample_index');
    kp = run.motor_kp(1);
    routeName = lower(strtrim(run.route_id(1)));
    if contains(routeName, 'straight') || contains(routeName, 'inner')
        excludedRouteLabel = excludedRouteLabel + 1;
        continue;
    end

    x = run.odom_x_cm;
    y = run.odom_y_cm;
    intervalValid = logical(run.odom_interval_valid);
    if numel(x) < 2 || any(~isfinite(x)) || any(~isfinite(y))
        excludedInvalid = excludedInvalid + 1;
        continue;
    end
    dx = diff(x);
    dy = diff(y);
    validSteps = intervalValid(1:end-1);
    pathLengthCm = sum(hypot(dx(validSteps), dy(validSteps)));
    directDistanceCm = hypot(x(end) - x(1), y(end) - y(1));
    straightness = directDistanceCm / max(pathLengthCm, eps);
    if straightness >= straightnessLimit
        excludedStraight = excludedStraight + 1;
        continue;
    end

    colorIndex = max(1, min(size(colorMap, 1), ...
        round((kp - minimumKp) / (maximumKp - minimumKp) * ...
        (size(colorMap, 1) - 1)) + 1));
    pathColor = colorMap(colorIndex, :);
    [plotX, plotY] = insertOdometryGaps(x, y, intervalValid);
    plot(ax, plotX, plotY, 'Color', pathColor, 'LineWidth', 1.8);
    scatter(ax, x(end), y(end), 35, pathColor, 'o', ...
        'filled', 'MarkerEdgeColor', [0.15 0.15 0.15]);
    keptKp(end + 1, 1) = kp; %#ok<SAGROW>
end

if isempty(keptKp)
    close(figureHandle);
    error('All motor-Kp runs were excluded by the route filters.');
end

plot(ax, 0, 0, 'p', 'MarkerSize', 13, 'MarkerFaceColor', [0.12 0.12 0.12], ...
    'MarkerEdgeColor', 'w', 'DisplayName', 'Shared start (0,0)');
grid(ax, 'on');
axis(ax, 'equal');
box(ax, 'on');
set(ax, 'FontSize', 11, 'LineWidth', 0.9, 'TickDir', 'out', ...
    'GridAlpha', 0.28, 'Color', 'w');
xlabel(ax, 'Forward X (cm)');
ylabel(ax, 'Left Y (cm)');
title(ax, {'Encoder-estimated trajectories by motor Kp (0 to 6.5)', ...
    sprintf('%d runs; common start aligned; circle marks each end', numel(keptKp))}, ...
    'FontWeight', 'bold');
colorbarHandle = colorbar(ax);
colorbarHandle.Label.String = 'Motor Kp';
colorbarHandle.Ticks = 0:0.5:6.5;
colorbarHandle.TickLabels = compose('%.1f', colorbarHandle.Ticks);
legend(ax, 'Location', 'northwest', 'Box', 'off');
text(ax, 0.99, 0.02, ...
    sprintf(['Encoder odometry estimate; wheel 60 mm, wheelbase 120 mm, ' ...
    'front/rear track 145/130 mm.\nStraight-like excluded (ratio >= %.2f): %d. ' ...
    'Route IDs are blank; inner-route labels excluded: %d.'], ...
    straightnessLimit, excludedStraight, excludedRouteLabel), ...
    'Units', 'normalized', 'HorizontalAlignment', 'right', ...
    'VerticalAlignment', 'bottom', 'FontSize', 8, ...
    'Color', [0.28 0.32 0.38], 'BackgroundColor', 'w', ...
    'Margin', 5, 'EdgeColor', [0.86 0.88 0.91]);

exportgraphics(figureHandle, outputPath, 'Resolution', 300);
fprintf('Saved trajectory overlay: %s\n', outputPath);
fprintf('Included %d runs; excluded %d straight-like, %d route-labeled, %d invalid.\n', ...
    numel(keptKp), excludedStraight, excludedRouteLabel, excludedInvalid);
fprintf('Included motor Kp: %s\n', mat2str(sort(unique(keptKp)).', 3));

function [plotX, plotY] = insertOdometryGaps(x, y, intervalValid)
plotX = x(1);
plotY = y(1);
for sample = 1:numel(x)-1
    if ~intervalValid(sample)
        plotX(end + 1, 1) = NaN; %#ok<AGROW>
        plotY(end + 1, 1) = NaN; %#ok<AGROW>
    end
    plotX(end + 1, 1) = x(sample + 1); %#ok<AGROW>
    plotY(end + 1, 1) = y(sample + 1); %#ok<AGROW>
end
end
