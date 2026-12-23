%% Lesson 4. Joints that never stop turning
% The page with the explanation: tutorials/04-joints-that-never-stop-turning.md

m = kinova_s1.model();                     % the same robot, written with points on circles

%% Step 1. Which joints have a stop?
for i = 1:6
    if isinf(m.qmax(i))
        fprintf('  joint %d turns for ever\n', i);
    else
        fprintf('  joint %d stops at %.0f and %+.0f degrees\n', i, rad2deg([m.qmin(i) m.qmax(i)]));
    end
end

%% Step 2. From 170 to -170 degrees: subtract the angles, or measure on the circle?
start = [deg2rad(170);  0.35; -0.7; 0; 0.35; 0];
goal  = [deg2rad(-170); 0.35; -0.7; 0; 0.35; 0];
by_subtracting = goal - start;
on_the_circle = kinova_s1.geodesic_diff(kinova_s1.from_q(goal), kinova_s1.from_q(start));
fprintf('\nSubtracting the angles: %+.0f degrees\n', rad2deg(by_subtracting(1)));
fprintf('On the circle:          %+.0f degrees\n', rad2deg(on_the_circle(1)));

%% Step 3. Make both trips and compare
c = kinova.config();
c.motion_time = 10;                        % slow enough for the long way round
c.end_time = 12;                           % and time to settle
c.q0 = start;
c.qgoal = start + by_subtracting;
trip_long = kinova_s1.simulate(m, c);
c.qgoal = start + on_the_circle;
trip_short = kinova_s1.simulate(m, c);
apart = norm(trip_long.position(:,end) - trip_short.position(:,end));
fprintf('\nBoth trips finish with the hand in the same place (%.3f mm apart)\n', 1000 * apart);
fprintf('Friction took %.1f J the long way and %.1f J the short way\n', ...
    trip_long.friction_loss(end), trip_short.friction_loss(end));

%% Step 4. What the circle forgets
c = kinova.config();
c.qgoal = c.q0;
c.qgoal(6) = 4*pi;                         % turn the last joint twice, like a screw
c.motion_time = 20;
c.end_time = 21;
screw = kinova_s1.simulate(m, c);
point = round(squeeze(screw.X(:,6,[1 end])), 2) + 0;     % the + 0 turns -0.00 into 0.00
fprintf('\nJoint 6 at the start: point (%.2f, %.2f), %4.0f degrees counted\n', ...
    point(:,1), rad2deg(screw.q(6,1)));
fprintf('Joint 6 at the end:   point (%.2f, %.2f), %4.0f degrees counted\n', ...
    point(:,2), rad2deg(screw.q(6,end)));

%% Picture: the two routes of joint 1
blue = [.145 .490 .878];
orange = [.957 .447 .188];
on_circle = @(angle, r) r .* [cos(angle); sin(angle)];
figure('Name', 'lesson04_two_routes', 'Position', [100 100 1120 520]);
tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile;
hold(ax, 'on'); axis(ax, 'equal', 'off');
ring = on_circle(linspace(0, 2*pi, 400), 1);
plot(ax, ring(1,:), ring(2,:), 'Color', [.72 .72 .72], 'LineWidth', 6);
long_way = on_circle(start(1) + linspace(0, by_subtracting(1), 400), .84);
plot(ax, long_way(1,:), long_way(2,:), 'Color', orange, 'LineWidth', 2.5);
short_way = on_circle(start(1) + linspace(0, on_the_circle(1), 60), .84);
plot(ax, short_way(1,:), short_way(2,:), 'Color', blue, 'LineWidth', 4);
ends = on_circle([start(1) goal(1)], 1);
plot(ax, ends(1,:), ends(2,:), 'o', 'MarkerSize', 13, 'MarkerFaceColor', [.15 .15 .15], ...
    'MarkerEdgeColor', 'w', 'LineWidth', 2);
text(ax, ends(1,1) - .1, ends(2,1) + .04, 'start 170\circ', 'FontSize', 13, 'HorizontalAlignment', 'right');
text(ax, ends(1,2) - .1, ends(2,2) - .04, 'goal -170\circ', 'FontSize', 13, 'HorizontalAlignment', 'right');
text(ax, -.76, 0, {'on the circle', '20\circ'}, 'FontSize', 13);
text(ax, .76, 0, {'subtracting', '340\circ'}, 'FontSize', 13, 'HorizontalAlignment', 'right');
xlim(ax, [-1.75 1.1]); ylim(ax, [-1.1 1.1]);
title(ax, 'The circle of joint 1', 'Visible', 'on');
ax = nexttile;
plot(ax, trip_long.t, rad2deg(trip_long.q(1,:)), 'Color', orange, 'LineWidth', 2); hold(ax, 'on');
plot(ax, trip_short.t, rad2deg(trip_short.q(1,:)), 'Color', blue, 'LineWidth', 2);
grid(ax, 'on'); box(ax, 'off');
ylim(ax, [-200 220]); yticks(ax, -180:90:180);
xlabel(ax, 'Time (s)');
ylabel(ax, 'Angle of joint 1 (degrees)');
legend(ax, {'Subtracting the angles', 'On the circle'}, 'Location', 'southwest', 'Box', 'off', 'FontSize', 11);
title(ax, 'Same start, same goal');
