# Lesson 3. Make it move

Code for this lesson: [lesson03_make_it_move.m](lesson03_make_it_move.m)

We ask the arm to go from one pose to another in three seconds and stay there.

```matlab
m = kinova.model();
c = kinova.config();                       % start, goal, duration, controller gains
run_ok = kinova.simulate(m, c);
```

```text
From (deg):      0    20   -40     0    20     0
To   (deg):     20    34   -54    17    32   -14
Moving for 3.0 s, then holding until 3.6 s
```

250 times per simulated second, the program compares the arm with the plan, calculates the torque that the model says is needed to follow it, adds a correction that pulls the arm back towards the plan like a spring with a damper, and lets the physics run for 4 ms.

```text
Largest joint error: 0.190 deg.  Hand stays within 0.229 mm of the plan.
```

A quarter of a millimetre is a very good result, and it has an easy explanation: the controller and the simulated robot use the same equations. The controller knows this arm perfectly. That never happens in a laboratory, and we will come back to it below.

## Where does the energy go?

![Energy stored in the arm, work of the motors and friction during the trip](images/lesson03_energy.png)

```text
Stored energy changed by   -4.424 J
Motors put in              -1.053 J
Friction took              -3.370 J
Unaccounted for, at worst  3.3e-09 J
```

The arm finishes lower than it started, so it gives back 4.4 J. In this model, three quarters of that energy ends as heat in the gearboxes. The motors only had to brake the remaining 1.1 J.

The last line is the check. The three numbers have to add up at every instant, and the largest gap is a few billionths of a joule. If it were large, there would be a mistake in the physics.

## A controller that forgets something

Lesson 2 showed two things that you cannot see from the outside: the inertia of the motors and the friction. What if the person who writes the controller does not know about them?

```matlab
c.controller_model = kinova.model(struct('friction_profile', 'none'));        % forgets friction
c.controller_model = kinova.model(struct('actuator_profile', 'rigid_links')); % forgets the motors
```

The robot stays the same. Only what the controller believes about it changes.

![Distance between the hand and the plan with three controllers](images/lesson03_errors.png)

```text
Worst hand error (mm): 0.23 knowing everything, 47.56 forgetting friction, 10.96 forgetting the motors
```

Forgetting friction sends the hand almost 5 cm away from where it should be. Now look at the joints one by one:

```text
Worst error of each joint (degrees):
                          joint 1    joint 2    joint 3    joint 4    joint 5    joint 6
                          _______    _______    _______    _______    _______    _______

    forgets friction       4.09       1.22       8.37       15.97      10.91      13.29
    forgets the motors     0.31       0.08       0.58        9.32          4      14.12
```

The second row is lesson 2 again. Forgetting the motors hardly matters in joints 1 to 3, where most of the inertia is the arm. It ruins joints 4, 5 and 6, where most of the inertia *is* the motor.

This is why robotics laboratories spend so much time measuring friction and motors before they trust a model.

## Try it yourself

1. Make the same trip at half the speed: `c.motion_time = 6; c.end_time = 6.6;`. Does friction take half the energy?
   <details><summary>Answer</summary>

   No. It takes 3.11 J instead of 3.37. Most of this friction does not depend on the speed, so what counts is how far the joints turn, and that has not changed.
   </details>

2. After one second, let motor 2 lose 10 % of its torque: `c.effectiveness_function = @(t) [1; 1 - 0.10*(t >= 1); 1; 1; 1; 1];`. How far does the hand get from the plan? Which joint has the largest error?
   <details><summary>Answer</summary>

   The hand gets up to 9.9 mm away. The largest error is in joint 3 (2.4°), not in the one that failed (2.0°). The joints of an arm are connected, and a missing push in one of them moves the others. [Lesson 4 of the Panda simulator](https://github.com/johnnyzxc5/Franka-Panda-Geometric-Simulator/blob/main/tutorials/04-make-it-move.md) looks at this in more detail.
   </details>

Next: [joints that never stop turning](04-joints-that-never-stop-turning.md)
