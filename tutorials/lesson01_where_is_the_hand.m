%% Lesson 1. Where is the hand?
% The page with the explanation: tutorials/01-where-is-the-hand.md
% Run the whole file with F5, or one block at a time with Ctrl+Enter.

m = kinova.model();                        % the robot: lengths, masses, limits

%% Step 1. Seen from the side, the arm is three sticks
shoulder = 0.2848;                         % height of the shoulder, in metres
upper_arm = 0.4100;
forearm = 0.3144;
wrist = 0.1674;                            % from the last bend to the plate at the end

q = [0; 0.35; -0.7; 0; 0.35; 0];           % radians. Only joints 2, 3 and 5 bend the arm
lean1 = q(2);                              % how far each stick leans from the vertical
lean2 = q(2) - q(3);
lean3 = q(2) - q(3) - q(5);
x = upper_arm*sin(lean1) + forearm*sin(lean2) + wrist*sin(lean3);
z = shoulder + upper_arm*cos(lean1) + forearm*cos(lean2) + wrist*cos(lean3);
fprintf('By hand:      x = %.4f m, z = %.4f m\n', x, z);

%% Step 2. Ask the simulator
T = kinova.fk(q, m);                       % "fk" = forward kinematics
fprintf('Simulator:    x = %.4f m, z = %.4f m\n', T(1,4), T(3,4));

%% Step 3. Twist joint 4 and the drawing is no longer flat
q_twisted = q;
q_twisted(4) = 1;
T = kinova.fk(q_twisted, m);
fprintf('\nJoint 4 at 1 rad: x = %.4f m, y = %.4f m, z = %.4f m\n', T(1:3,4));

%% Step 4. Turn one joint a little. How far does the hand go?
T = kinova.fk(q, m);
distance = zeros(1, 6);
height = zeros(1, 6);
for i = 1:6
    q_new = q;
    q_new(i) = q_new(i) + 0.1;             % 0.1 rad is 5.7 degrees
    T_new = kinova.fk(q_new, m);
    move = 1000 * (T_new(1:3,4) - T(1:3,4));   % millimetres
    distance(i) = norm(move);
    height(i) = move(3);
end
fprintf('\nTurning one joint by 0.1 rad moves the hand by (mm):\n');
disp(array2table(round([distance; height], 1), 'VariableNames', "joint " + (1:6), ...
    'RowNames', {'distance', 'change in height'}))

%% Picture: the robot and the three sticks
blue = [.145 .490 .878];
figure('Name', 'lesson01_sticks', 'Position', [100 100 1050 600]);
tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile;
kinova.draw_robot(q, m, ax);
view(ax, 0, 0);                            % look from the side
xlim(ax, [-.25 .75]); ylim(ax, [-.4 .4]); zlim(ax, [-.02 1.1]);
yticks(ax, []); ylabel(ax, '');
title(ax, 'The robot from the side');

ax = nexttile;
hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on');
corners_x = [0, 0, cumsum([upper_arm*sin(lean1), forearm*sin(lean2), wrist*sin(lean3)])];
corners_z = [0, shoulder, shoulder + cumsum([upper_arm*cos(lean1), forearm*cos(lean2), wrist*cos(lean3)])];
for k = 2:4
    plot(ax, corners_x(k)*[1 1], corners_z(k) + [0 .16], ':', 'Color', [.6 .6 .6], 'LineWidth', 1.2);
end
plot(ax, corners_x(1:2), corners_z(1:2), 'Color', [.6 .6 .6], 'LineWidth', 6);
plot(ax, corners_x(2:end), corners_z(2:end), '-o', 'Color', blue, 'LineWidth', 4, ...
    'MarkerFaceColor', 'w', 'MarkerSize', 9);
text(ax, .10, .46, 'upper arm 0.41 m', 'FontSize', 12);
text(ax, .30, .73, 'forearm 0.31 m', 'FontSize', 12);
text(ax, .50, .87, 'wrist 0.17 m', 'FontSize', 12);
text(ax, .54, .97, 'hand', 'FontSize', 13, 'FontWeight', 'bold');
text(ax, -.03, .14, 'base 0.28 m', 'FontSize', 12, 'HorizontalAlignment', 'right');
xlim(ax, [-.25 .75]); ylim(ax, [-.02 1.1]);
xlabel(ax, 'x (m)'); ylabel(ax, 'z (m)');
title(ax, 'The same pose with three sticks');
