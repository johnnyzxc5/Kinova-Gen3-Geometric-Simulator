%% Lesson 2. A small motor that feels heavy
% The page with the explanation: tutorials/02-a-small-motor-that-feels-heavy.md

m = kinova.model();
q = [0; 0.35; -0.7; 0; 0.35; 0];
still = zeros(6, 1);

%% Step 1. What a gearbox does to the inertia of a motor
motor = 9.3e-6;                            % kg m^2, the spinning part of a joint 1 motor
gearbox = 7.9e-6;                          % kg m^2, the gearbox itself, seen from the output
ratio = 100;                               % the motor turns 100 times while the joint turns once
felt = motor * ratio^2 + gearbox;
fprintf('Motor alone: %.7f kg m^2.  Through the gearbox: %.7f kg m^2\n', motor, felt);
fprintf('The simulator uses %.7f kg m^2 for joint 1\n\n', m.Japp(1,1));

%% Step 2. How much of what each joint moves is the arm, and how much is its own motor?
only_arm = kinova.model(struct('actuator_profile', 'rigid_links'));
M = kinova.dynamics(q, still, only_arm);
arm = diag(M);                             % inertia of the arm felt by each joint
motors = diag(m.Japp);                     % inertia of each motor and gearbox
share = 100 * motors ./ (arm + motors);
disp('Inertia felt by each joint (kg m^2):')
disp(array2table(round([arm, motors]', 4), 'VariableNames', "joint " + (1:6), ...
    'RowNames', {'the arm', 'its own motor'}))
fprintf('Share of the motor (%%):  %s\n', sprintf('%8.1f', share));

%% Step 3. Friction appears as soon as the joint moves
speeds = [0.01 0.1 0.5 1.0];               % rad/s
fprintf('\nTorque lost to friction in joint 1 (N m)\n');
for v = speeds
    f = kinova.friction(v * ones(6,1), m);
    fprintf('  at %.2f rad/s: %.2f\n', v, f(1));
end

%% Step 4. Switch the motors off and let the arm fall
c = kinova.config();
c.control_function = @(t, q, dq, qr, dqr, ddqr, model) zeros(6, 1);   % no torque at all
c.motion_time = 0.4;
c.end_time = 0.4;
no_friction = kinova.model(struct('friction_profile', 'none'));
nothing = kinova.model(struct('friction_profile', 'none', 'actuator_profile', 'rigid_links'));
fall_all = kinova.simulate(m, c);
fall_motors = kinova.simulate(no_friction, c);
fall_arm = kinova.simulate(nothing, c);
drop = @(run) 100 * (run.position(3,1) - run.position(3,end));
fprintf('\nIn 0.4 s the hand falls (cm):\n');
fprintf('  %.0f with only the arm\n', drop(fall_arm));
fprintf('  %.0f adding the inertia of the motors\n', drop(fall_motors));
fprintf('  %.0f adding friction too\n', drop(fall_all));

%% Pictures
blue = [.145 .490 .878];
orange = [.957 .447 .188];
aqua = [0 .722 .580];
figure('Name', 'lesson02_inertia', 'Position', [100 100 900 400]);
ax = axes;
bars = barh(ax, [100 - share, share], 0.55, 'stacked', 'EdgeColor', 'w', 'LineWidth', 1.5);
bars(1).FaceColor = blue;
bars(2).FaceColor = orange;
for i = 1:6
    text(ax, 102, i, sprintf('%.1f %%', share(i)), 'FontSize', 12);
end
ax.YDir = 'reverse'; box(ax, 'off'); grid(ax, 'on'); ax.YGrid = 'off';
xlim(ax, [0 112]); xticks(ax, 0:20:100);
yticklabels(ax, "joint " + (1:6));
xlabel(ax, 'Share of the inertia that the joint has to move (%)');
legend(ax, {'The arm', 'Its own motor and gearbox (number on the right)'}, ...
    'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 11);

figure('Name', 'lesson02_fall', 'Position', [100 100 900 440]);
ax = axes;
plot(ax, fall_all.t, fall_all.position(3,:), 'Color', blue, 'LineWidth', 2); hold(ax, 'on');
plot(ax, fall_motors.t, fall_motors.position(3,:), 'Color', orange, 'LineWidth', 2);
plot(ax, fall_arm.t, fall_arm.position(3,:), 'Color', aqua, 'LineWidth', 2);
grid(ax, 'on'); box(ax, 'off');
xlim(ax, [0 .4]); ylim(ax, [0 1]);
xlabel(ax, 'Time since the motors were switched off (s)');
ylabel(ax, 'Height of the hand (m)');
legend(ax, {'Arm, motors and friction', 'Arm and motors', 'Only the arm'}, ...
    'Location', 'southwest', 'Box', 'off', 'FontSize', 11);
title(ax, 'The gearboxes slow the fall');
