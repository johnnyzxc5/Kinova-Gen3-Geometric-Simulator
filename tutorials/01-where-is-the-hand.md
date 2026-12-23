# Lesson 1. Where is the hand?

Code for this lesson: [lesson01_where_is_the_hand.m](lesson01_where_is_the_hand.m)

A robot arm cannot see its own hand. All it knows is the angle of each motor, and from those angles it has to work out where the hand is. That calculation is called **forward kinematics**. It has a serious name, but for this arm you can do it with a pencil.

## Three sticks

The Kinova has two kinds of joints. Joints 2, 3 and 5 bend the arm, like your elbow. Joints 1, 4 and 6 twist it, like a screwdriver. If the twisting joints stay at zero, the arm moves in a flat vertical plane, and seen from the side it is just three sticks on top of a base:

![The robot seen from the side, next to a drawing of the same pose with three sticks](images/lesson01_sticks.png)

For each stick we need to know how far it leans from the vertical, which is the dotted line in the drawing. Joint 2 leans the first one. Joints 3 and 5 bend the arm further, and each bend adds to the ones before it. (They are subtracted because a positive angle turns them the other way.)

```matlab
q = [0; 0.35; -0.7; 0; 0.35; 0];           % radians. Only joints 2, 3 and 5 bend the arm
lean1 = q(2);
lean2 = q(2) - q(3);
lean3 = q(2) - q(3) - q(5);
```

From there it is school trigonometry. The sine of each lean says how far forward the stick goes, and the cosine says how far up:

```matlab
x = upper_arm*sin(lean1) + forearm*sin(lean2) + wrist*sin(lean3);
z = shoulder + upper_arm*cos(lean1) + forearm*cos(lean2) + wrist*cos(lean3);
```

```text
By hand:      x = 0.5211 m, z = 0.9544 m
Simulator:    x = 0.5211 m, z = 0.9544 m
```

The hand is 52 cm in front of the base and 95 cm up, and the simulator agrees with the pencil.

## When the arm twists

Now turn joint 4 by 1 rad. The last stick leaves the plane of the drawing, and the hand moves 5 cm to one side:

```text
Joint 4 at 1 rad: x = 0.5344 m, y = 0.0495 m, z = 0.9313 m
```

The flat drawing no longer works. The simulator uses a method that works for any arm: it treats every joint as a hinge that turns about a line in space, and turns the hinges one at a time. [The first lesson of the Panda simulator](https://github.com/johnnyzxc5/Franka-Panda-Geometric-Simulator/blob/main/tutorials/01-where-is-the-hand.md) builds that method step by step.

## What does each joint do to the hand?

Turn one joint at a time by 0.1 rad (5.7°) and see how far the hand goes:

```text
Turning one joint by 0.1 rad moves the hand by (mm):
                        joint 1    joint 2    joint 3    joint 4    joint 5    joint 6
                        _______    _______    _______    _______    _______    _______

    distance             52.1        84.8      47.5        5.7       16.7         0
    change in height        0       -55.4      36.6       -0.3       10.1         0
```

The further the hand is from the line about which a joint turns, the more it moves. Joint 2 has almost the whole arm in front of it, so it moves the hand the most. Joint 6 turns about a line that goes through the hand, so it only spins it.

## Try it yourself

1. Set every angle to zero. Work out where the hand is with the sticks before you ask the simulator.
   <details><summary>Answer</summary>

   Every stick points straight up, so you only have to add the lengths: 0.2848 + 0.4100 + 0.3144 + 0.1674 = 1.1766 m. The simulator says the same.
   </details>

2. What is the furthest that the hand can reach in front of the base?
   <details><summary>Answer</summary>

   Lay the three sticks flat, with joint 2 at 90° and the others at zero: 0.4100 + 0.3144 + 0.1674 = 0.8918 m.
   </details>

3. Which joints never change the height of the hand, whatever the pose?
   <details><summary>Answer</summary>

   Joint 1, because its line is vertical, and joint 6, because its line goes through the hand.
   </details>

Next: [a small motor that feels heavy](02-a-small-motor-that-feels-heavy.md)
