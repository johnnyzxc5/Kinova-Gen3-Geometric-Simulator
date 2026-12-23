%% Lesson 3. Make it move
% The page with the explanation: tutorials/03-make-it-move.md

m = kinova.model();
c = kinova.config();                       % start, goal, duration, controller gains

%% Step 1. The trip
fprintf('From (deg): %s\n', sprintf('%6.0f', rad2deg(c.q0)));
fprintf('To   (deg): %s\n', sprintf('%6.0f', rad2deg(c.qgoal)));
fprintf('Moving for %.1f s, then holding until %.1f s\n', c.motion_time, c.end_time);

%% Step 2. Simulate it
run_ok = kinova.simulate(m, c);
fprintf('\nLargest joint error: %.3f deg.  Hand stays within %.3f mm of the plan.\n', ...
    run_ok.metrics.max_joint_error_deg, run_ok.metrics.max_position_error_mm);

%% Step 3. Follow the energy
stored   = run_ok.H - run_ok.H(1);         % kinetic + potential, compared with the start
motors   = run_ok.work_joint;              % work done by the motors
friction = run_ok.friction_loss;           % turned into heat
fprintf('\nStored energy changed by   %+.3f J\n', stored(end));
fprintf('Motors put in              %+.3f J\n', motors(end));
fprintf('Friction took              %+.3f J\n', -friction(end));
fprintf('Unaccounted for, at worst  %.1e J\n', max(abs(run_ok.energy_residual)));

%% Step 4. A controller that forgets something
c_no_friction = c;
c_no_friction.controller_model = kinova.model(struct('friction_profile', 'none'));
run_no_friction = kinova.simulate(m, c_no_friction);

c_no_motors = c;
c_no_motors.controller_model = kinova.model(struct('actuator_profile', 'rigid_links'));
run_no_motors = kinova.simulate(m, c_no_motors);

fprintf('\nWorst hand error (mm): %.2f knowing everything, %.2f forgetting friction, %.2f forgetting the motors\n', ...
    run_ok.metrics.max_position_error_mm, run_no_friction.metrics.max_position_error_mm, ...
    run_no_motors.metrics.max_position_error_mm);
worst = @(run) rad2deg(max(abs(run.q - run.qref), [], 2))';
disp('Worst error of each joint (degrees):')
disp(array2table(round([worst(run_no_friction); worst(run_no_motors)], 2), ...
    'VariableNames', "joint " + (1:6), 'RowNames', {'forgets friction', 'forgets the motors'}))

%% Pictures
blue = [.145 .490 .878];
orange = [.957 .447 .188];
aqua = [0 .722 .580];
hand_error = @(run) 1000 * vecnorm(run.position - run.position_ref);

figure('Name', 'lesson03_errors', 'Position', [100 100 900 440]);
ax = axes;
plot(ax, run_ok.t, hand_error(run_no_friction), 'Color', orange, 'LineWidth', 2); hold(ax, 'on');
plot(ax, run_ok.t, hand_error(run_no_motors), 'Color', aqua, 'LineWidth', 2);
plot(ax, run_ok.t, hand_error(run_ok), 'Color', blue, 'LineWidth', 2);
grid(ax, 'on'); box(ax, 'off');
xlim(ax, [0 c.end_time]);
xlabel(ax, 'Time (s)');
ylabel(ax, 'Distance between hand and plan (mm)');
legend(ax, {'Forgets friction', 'Forgets the motors', 'Knows everything'}, ...
    'Location', 'northeast', 'Box', 'off', 'FontSize', 11);
title(ax, 'The same trip with three controllers');

figure('Name', 'lesson03_energy', 'Position', [100 100 900 440]);
ax = axes;
plot(ax, run_ok.t, stored, 'Color', blue, 'LineWidth', 2); hold(ax, 'on');
plot(ax, run_ok.t, motors, 'Color', orange, 'LineWidth', 2);
plot(ax, run_ok.t, -friction, 'Color', aqua, 'LineWidth', 2);
grid(ax, 'on'); box(ax, 'off');
xlim(ax, [0 c.end_time]);
xlabel(ax, 'Time (s)');
ylabel(ax, 'Energy since the start (J)');
legend(ax, {'Stored in the arm', 'Put in by the motors', 'Taken by friction'}, ...
    'Location', 'southwest', 'Box', 'off', 'FontSize', 11);
title(ax, 'Where the energy goes');
