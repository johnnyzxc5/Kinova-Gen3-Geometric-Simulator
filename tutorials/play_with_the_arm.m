function fig = play_with_the_arm()
%PLAY_WITH_THE_ARM Six sliders and one robot. Drag them and watch what changes.
%   The window shows where the hand is and how hard each motor has to work
%   just to hold the pose you chose.
m = kinova.model();
q = [0; 0.35; -0.7; 0; 0.35; 0];
lowest = max(m.qmin, -2*pi);               % joints 1, 4 and 6 have no stops:
highest = min(m.qmax, 2*pi);               % let them turn once in each direction
fig = figure('Name', 'Play with the arm', 'NumberTitle', 'off', 'MenuBar', 'none', ...
    'Position', [80 80 1200 640]);
ax = axes(fig, 'Position', [.05 .09 .50 .86]);
robot = kinova.draw_robot(q, m, ax);
view(ax, 40, 18);
xlim(ax, [-.7 .9]); ylim(ax, [-.8 .8]); zlim(ax, [-.1 1.2]);

panel = uipanel(fig, 'Position', [.60 .06 .38 .88], 'BorderType', 'none');
slider = gobjects(6, 1);
label = gobjects(6, 1);
for i = 1:6
    top = 1 - .130*i;
    label(i) = uicontrol(panel, 'Style', 'text', 'Units', 'normalized', ...
        'Position', [0 top+.045 1 .045], 'HorizontalAlignment', 'left', 'FontSize', 11);
    slider(i) = uicontrol(panel, 'Style', 'slider', 'Units', 'normalized', ...
        'Position', [0 top .95 .04], 'Min', lowest(i), 'Max', highest(i), 'Value', q(i), ...
        'Tag', sprintf('joint%d', i), 'Callback', @refresh);
    addlistener(slider(i), 'ContinuousValueChange', @refresh);   % also while dragging
end
hand = uicontrol(panel, 'Style', 'text', 'Units', 'normalized', 'Position', [0 .02 1 .07], ...
    'HorizontalAlignment', 'left', 'FontSize', 12, 'FontWeight', 'bold', 'Tag', 'hand');
refresh();

    function refresh(~, ~)
        q = arrayfun(@(s) s.Value, slider);
        robot = kinova.draw_robot(q, m, ax, robot);
        T = kinova.fk(q, m);
        [~, torque] = kinova.dynamics(q, zeros(6,1), m);
        for j = 1:6
            label(j).String = sprintf('Joint %d: %.0f degrees. Holding it takes %.1f N m (%.0f %% of the limit)', ...
                j, rad2deg(q(j)), abs(torque(j)), 100*abs(torque(j))/m.taumax(j));
        end
        hand.String = sprintf('Hand at x = %.2f, y = %.2f, z = %.2f m', round(T(1:3,4), 2) + 0);
    end
end
