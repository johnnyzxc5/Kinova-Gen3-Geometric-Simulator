# Lesson 4. Joints that never stop turning

Code for this lesson: [lesson04_joints_that_never_stop_turning.m](lesson04_joints_that_never_stop_turning.m)

Your wrist turns about half a turn and stops. Three joints of the Kinova do not stop at all. You can turn them in the same direction all day:

```text
  joint 1 turns for ever
  joint 2 stops at -128 and +128 degrees
  joint 3 stops at -147 and +147 degrees
  joint 4 turns for ever
  joint 5 stops at -120 and +120 degrees
  joint 6 turns for ever
```

It is a nice thing to have, and it sets a trap for whoever writes the program.

## 20 degrees or 340?

Joint 1 is at 170° and we want it at -170°. How far does it have to turn?

A program that subtracts the two angles says -340°, almost a full turn. But look at a circle. The two angles are next to each other, one on each side of 180°, and the joint can cross that point without any problem.

![Left: on the circle, start and goal are 20 degrees apart. Right: the angle of joint 1 during both trips](images/lesson04_two_routes.png)

One solution is to stop storing the angle and store the point of the circle that it points to, with its two coordinates $(\cos q, \sin q)$. On the circle, 180° and -180° are the same point, so there is no jump. That is what the folder `+kinova_s1` does. (Mathematicians call the circle $S^1$, which is where the name comes from.)

```matlab
on_the_circle = kinova_s1.geodesic_diff(kinova_s1.from_q(goal), kinova_s1.from_q(start));
```

```text
Subtracting the angles: -340 degrees
On the circle:          +20 degrees
```

## Does it matter?

We simulated both trips, giving ten seconds to each one:

```text
Both trips finish with the hand in the same place (0.000 mm apart)
Friction took 22.8 J the long way and 0.7 J the short way
```

Same start, same end, and the long way wastes thirty times more energy. It also sweeps the arm through almost a full circle, over whatever and whoever is around the robot.

## What the circle forgets

Now turn the last joint twice, like a screw:

```text
Joint 6 at the start: point (1.00, 0.00),    0 degrees counted
Joint 6 at the end:   point (1.00, 0.00),  720 degrees counted
```

On the circle nothing happened. The point is back where it started. But if a cable were attached to the hand, it would now be wrapped around it twice.

So the circle is the right way to measure *how far apart* two poses are, and it is not enough to know *how many turns* the joint has made. The simulator keeps both: the point on the circle, and a separate count of the turns. If you ask for two turns, you get two turns.

## The joints that do have a stop

Joints 2, 3 and 5 have the opposite problem. There, the short way round the circle may go through the metal stop. `kinova_s1.box_diff` takes this into account: it uses the short way in the joints that turn for ever, and the way the joint can really travel in the others. [Lesson 5 of the Panda simulator](https://github.com/johnnyzxc5/Franka-Panda-Geometric-Simulator/blob/main/tutorials/05-angles-or-circles.md) is about this case.

## Try it yourself

1. Move joint 3 from -140° to +140°. What do `geodesic_diff` and `box_diff` say?
   <details><summary>Answer</summary>

   `geodesic_diff` says -80°, which goes through the stop. `box_diff` says +280°, the long way, which is the only one possible.
   </details>

2. When would you *want* the 340° route in joint 1?
   <details><summary>Answer</summary>

   When something other than the joint is in the way: a cable that is already wound, or an obstacle next to the robot. The mathematics gives you the shortest way, not the wisest one.
   </details>

You have reached the end. The full mathematics of both versions is in [Two ways to write the same robot](../docs/TWO_FORMULATIONS.md), and [the validation notes](../docs/VALIDATION.md) explain how the simulator was checked.
