# Lesson 2. A small motor that feels heavy

Code for this lesson: [lesson02_a_small_motor_that_feels_heavy.m](lesson02_a_small_motor_that_feels_heavy.m)

Push a car that is in neutral and it rolls. Put it in first gear with the engine off, push again, and it hardly moves. The car did not get heavier. You are now also spinning the engine, and the gearbox is working against you.

The joints of a robot arm are like that car in first gear, all the time.

## What the gearbox does

Inside each joint there is a small motor that turns fast and a gearbox that trades speed for force. We use a ratio of 100: the motor turns a hundred times while the joint turns once.

Energy grows with the square of the speed. If the motor spins 100 times faster than the joint, then from the outside its inertia counts 100 × 100 = 10,000 times:

```math
I_{\text{felt}} = N^2 \, I_{\text{motor}} + I_{\text{gearbox}}
```

```text
Motor alone: 0.0000093 kg m^2.  Through the gearbox: 0.0930079 kg m^2
```

## Is that a lot?

Compare it with the inertia of the arm that each joint has to move:

```text
Inertia felt by each joint (kg m^2):
                     joint 1    joint 2    joint 3    joint 4    joint 5    joint 6
                     _______    _______    _______    _______    _______    _______

    the arm          0.3824     1.1971     0.2241     0.0022     0.0094     0.0002
    its own motor     0.093      0.093      0.093      0.056      0.056      0.056
```

![Share of the inertia that belongs to the arm and to the motor, for each joint](images/lesson02_inertia.png)

The first three joints mostly move the arm. In the wrist it is the other way round. Of the effort it takes to speed up joint 6, 99.6 % goes into spinning its own motor. The metal you can see turning hardly matters.

## Friction

A gearbox also rubs. In this model the friction appears as soon as the joint starts to move, and then grows slowly:

```text
Torque lost to friction in joint 1 (N m)
  at 0.01 rad/s: 1.01
  at 0.10 rad/s: 2.35
  at 0.50 rad/s: 3.15
  at 1.00 rad/s: 4.15
```

For joint 1, which can push with 39 N m, that is small. The wrist joints lose about 1.7 N m at 0.1 rad/s and can only push with 9, so almost a fifth of their strength goes into just getting moving.

## Switch the motors off

What happens if the power goes out? The simulator lets you replace its controller with your own. This one asks for no torque at all:

```matlab
c = kinova.config();
c.control_function = @(t, q, dq, qr, dqr, ddqr, model) zeros(6, 1);
```

We drop the arm three times: first as if the motors and the friction did not exist, then adding the inertia of the motors, and then adding friction too.

![Height of the hand during the fall in the three cases](images/lesson02_fall.png)

```text
In 0.4 s the hand falls (cm):
  79 with only the arm
  70 adding the inertia of the motors
  35 adding friction too
```

What you cannot see from the outside, the motors and the rubbing, cuts the fall to less than half.

## Where these numbers come from

This is the least certain part of the model, so it is worth being clear about it.

* **The motors.** The description file that Kinova publishes does not include them. We use the values of commercial motors and gearboxes that A. Cholet chose in a [2025 master's thesis](../README.md#sources) because they perform like those of the Kinova. The real ones may be different.
* **The friction.** B. Muraccioli and colleagues measured it on a Kinova Gen3 with *seven* joints and published it in 2025. We use the same values for the six-joint arm, which is an assumption.

You can switch either of them off, as we did above, or use your own numbers. [The model notes](../docs/MODEL.md) explain how.

## Try it yourself

1. How heavy would the motor of joint 1 feel with a gearbox of ratio 50?
   <details><summary>Answer</summary>

   9.3e-6 × 50² + 7.9e-6 = 0.0232579 kg m². Half the ratio, a quarter of the inertia.
   </details>

2. Stretch the arm forward. Does the motor of joint 1 now count for more or for less?
   <details><summary>Answer</summary>

   For less. With the arm horizontal, the total inertia that joint 1 feels is 1.41 kg m², and the motor is still 0.093 of it: 6.6 %, down from 19.6 %.
   </details>

Next: [make it move](03-make-it-move.md)
