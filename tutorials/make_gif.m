function make_gif()
%MAKE_GIF Simulate a trip and save the animation shown on the front page.
here = fileparts(mfilename('fullpath'));
file = fullfile(here, 'images', 'kinova_moving.gif');
m = kinova.model();
c = kinova.config();
c.qgoal = [-1.2; 0.8; -0.9; 0.8; 0.9; 0.5];          % radians
log = kinova.simulate(m, c);

fig = figure('Visible', 'off', 'Position', [50 50 640 560]);
if exist('theme', 'file'), theme(fig, 'light'); end  % themes exist since R2025a
fig.Color = 'w';
ax = axes(fig, 'Position', [.04 .03 .92 .94]);
robot = [];
frames = round(linspace(1, numel(log.t), 46));
for n = 1:numel(frames)
    k = frames(n);
    robot = kinova.draw_robot(log.q(:,k), m, ax, robot);
    if n == 1
        trail = plot3(ax, NaN, NaN, NaN, 'Color', [.145 .490 .878], 'LineWidth', 2.5);
        view(ax, 35, 20);
        xlim(ax, [-.35 .75]); ylim(ax, [-.35 .75]); zlim(ax, [0 1]);
        xticklabels(ax, []); yticklabels(ax, []); zticklabels(ax, []);
        xlabel(ax, ''); ylabel(ax, ''); zlabel(ax, '');
    end
    set(trail, 'XData', log.position(1,1:k), 'YData', log.position(2,1:k), 'ZData', log.position(3,1:k));
    drawnow;
    [picture, colors] = rgb2ind(print(fig, '-RGBImage', '-r96'), 64, 'nodither');
    pause_time = 0.08;
    if n == numel(frames), pause_time = 1.5; end     % rest on the last pose
    if n == 1
        imwrite(picture, colors, file, 'gif', 'LoopCount', inf, 'DelayTime', pause_time);
    else
        imwrite(picture, colors, file, 'gif', 'WriteMode', 'append', 'DelayTime', pause_time);
    end
end
close(fig);
fprintf('Largest joint error %.3f deg, hand within %.3f mm, torque use %.0f %%\n', ...
    log.metrics.max_joint_error_deg, log.metrics.max_position_error_mm, ...
    100 * log.metrics.max_command_utilization);
end
