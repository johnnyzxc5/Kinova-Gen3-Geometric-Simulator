# Learn how the Kinova arm works, one question at a time

Four short lessons. Each one starts with a question, answers it with a few lines of MATLAB that you can run, and ends with something to try on your own.

You need MATLAB (we used R2026a) and nothing else: no toolboxes, no robot. If you remember what sine and cosine are, you can follow all of them.

| | Question | What you will see |
|---|---|---|
| 1 | [Where is the hand?](01-where-is-the-hand.md) | You can find it with a pencil and three sticks |
| 2 | [Why does a small motor feel heavy?](02-a-small-motor-that-feels-heavy.md) | In the wrist, over 85 % of what a motor moves is itself |
| 3 | [Make it move](03-make-it-move.md) | Friction takes three quarters of the energy, and a controller that forgets it pays for it |
| 4 | [Joints that never stop turning](04-joints-that-never-stop-turning.md) | How to avoid turning 340° when 20° were enough |

If you want more detail about speeds, forces and gravity, the [tutorials of the Panda simulator](https://github.com/johnnyzxc5/Franka-Panda-Geometric-Simulator/tree/main/tutorials) explain them with another arm. The code is almost the same: write `kinova` where they write `panda`.

## How to run them

Open MATLAB in the main folder of the repository and type `setup_kinova` once. It tells MATLAB where the files are. Then open a lesson and run it one block at a time with **Ctrl+Enter**:

```matlab
setup_kinova
edit lesson01_where_is_the_hand
```

If you would rather start by playing, type `play_with_the_arm`. It opens a window with one slider per joint. Drag them and watch where the hand goes and how hard each motor has to work to hold the pose.

![A window with the robot on the left and six sliders on the right](images/play_with_the_arm.png)

## Words you will meet

| Word | What it means here |
|---|---|
| Joint | A motor and the hinge it turns. This arm has six, counted from the base |
| Pose | The six joint angles at one instant |
| Hand | The metal plate at the end of the arm, where a gripper would be screwed on. Engineers call it the *flange* |
| rad | The unit of angle used in the code. 1 rad is about 57° |
| N m | The unit of torque, the twisting effort of a motor |
| Inertia | How much something resists being spun faster or slower |

Everything here is a simulation. The shape and the masses of the arm come from the manufacturer. The motors and the friction are the best published values we found, and not measurements of this exact robot. Lesson 2 says where each one comes from.

The pictures are made by the lessons themselves. `make_images` draws them again.
