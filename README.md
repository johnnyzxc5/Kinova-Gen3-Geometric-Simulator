# Kinova Gen3 simulator

A robot arm with six joints that you can move, measure and break on your own computer. It runs in plain MATLAB, without Simulink or any toolbox, and you do not need the robot.

![The simulated arm moves from one pose to another while a blue line shows the path of its hand](tutorials/images/kinova_moving.gif)

The shape and the masses come from the files that Kinova publishes. On top of them the simulator adds two things that you cannot see from the outside: the inertia of the motors inside the joints and the friction of their gearboxes. With all of it, you can find out where the hand is, how hard each motor works, where the energy goes, and what happens when the controller does not know the robot as well as it thinks.

## Try it in two minutes

[Download the repository](https://github.com/johnnyzxc5/Kinova-Gen3-Geometric-Simulator/archive/refs/heads/main.zip) or clone it, open MATLAB in its folder, and type:

```matlab
setup_kinova           % tells MATLAB where the files are
play_with_the_arm      % opens a window with one slider per joint
```

Drag the sliders. The window shows where the hand is and how much torque each motor needs just to hold that pose.

![A window with the robot on the left and six sliders on the right](tutorials/images/play_with_the_arm.png)

Now let the motors do the work. This is the movement in the animation above:

```matlab
m = kinova.model();
c = kinova.config();
c.qgoal = [-1.2; 0.8; -0.9; 0.8; 0.9; 0.5];       % where to go: six angles in radians
trip = kinova.simulate(m, c);                     % takes a few seconds
animate_kinova(trip, m)                           % watch it
trip.metrics                                      % how well it went
```

Change `c.qgoal` and run it again.

## Learn how it works

The [tutorials](tutorials/README.md) explain the simulator one question at a time. You only need to remember what sine and cosine are.

1. [Where is the hand?](tutorials/01-where-is-the-hand.md)
2. [Why does a small motor feel heavy?](tutorials/02-a-small-motor-that-feels-heavy.md)
3. [Make it move](tutorials/03-make-it-move.md)
4. [Joints that never stop turning](tutorials/04-joints-that-never-stop-turning.md)

There is a sister project with a seven-joint arm, the [Franka Panda simulator](https://github.com/johnnyzxc5/Franka-Panda-Geometric-Simulator). It works in the same way and its tutorials cover other questions.

## What it can do

In the example movement (`kinova.config()` as it comes, 3 seconds of motion and 0.6 of rest) we got this:

| | Result |
|---|---|
| Largest distance between the hand and the plan | 0.229 mm |
| Largest error of a joint | 0.190° |
| Hardest that any motor worked | 36 % of its limit |
| Energy that ended as heat in the gearboxes | 3.4 of the 4.4 J that the arm gave back |
| Energy that the simulation cannot account for | a few billionths of a joule |

These are results of a simulation in which the controller knows the robot perfectly. [Lesson 3](tutorials/03-make-it-move.md) shows how they get worse when it does not.

## Two versions of the same robot

The folder `+kinova` stores each joint as an angle. The folder `+kinova_s1` stores it as a point on a circle, which is useful here because joints 1, 4 and 6 can turn for ever. Both describe the same robot with the same physics, and their movements agree to within a billionth of a radian. The second one is about 1.4 times faster in a full simulation, mostly because of simpler formulas and not because of the circles.

[Lesson 4](tutorials/04-joints-that-never-stop-turning.md) explains the idea. [Two ways to write the same robot](docs/TWO_FORMULATIONS.md) has the mathematics, the benchmark and the limits of the comparison.

## What it does not do

* The robot is the version without a camera, and it ends at the plate where a gripper would be mounted. There is no gripper and no load.
* The motor values are those of similar commercial motors, and the friction was measured on the seven-joint version of the arm. They are reasonable stand-ins, not measurements of this robot. [Lesson 2](tutorials/02-a-small-motor-that-feels-heavy.md#where-these-numbers-come-from) explains both.
* The links and the joints are rigid, and there is no electrical model of the motors.
* The simulator tells you how close you get to the limits of each joint, but it does not simulate hitting a stop or touching an object.
* Nothing here has been compared with a real robot moving. The checks are mathematical, and [the validation notes](docs/VALIDATION.md) explain each one.

## Where things are

| Folder | Contents |
|---|---|
| `tutorials/` | The four lessons, their code and their pictures |
| `+kinova/` | The robot written with joint angles |
| `+kinova_s1/` | The robot written with points on circles |
| `examples/` | `animate_kinova`, to watch a simulation |
| `tests/`, `tools/` | Checks and benchmarks |
| `docs/` | [The model and its equations](docs/MODEL.md), [how it was checked](docs/VALIDATION.md), [the two versions compared](docs/TWO_FORMULATIONS.md) |
| `sources/`, `third_party/` | Robot data and code from other authors, with their licenses |

To repeat every check and simulate the example, run `run_kinova_demo` or `run_kinova_s1_demo`. They write their output in `results/`, over the files stored there. It should work in MATLAB R2021a or later. We tested it in R2026a.

## Sources

- [Kinova official 6-DoF URDF](https://github.com/Kinovarobotics/ros_kortex/blob/5f66bbd1be84cb699020621dc7c8f3df01394960/kortex_description/arms/gen3/6dof/urdf/GEN3-6DOF_NO-VISION_URDF_ARM_V01.urdf).
- T. Lee, M. Leok, and N. H. McClamroch, *Global Formulations of Lagrangian and Hamiltonian Dynamics on Manifolds*, Springer, 2018.
- A. Cholet, *Development of a Versatile Exploration and Optimization Tool for the Conceptual Design of Serial Robot Manipulators*, master's thesis, Polytechnique Montréal, 2025.
- B. Muraccioli, M. Celerier, M. Benallegue and G. Venture, *Demonstrating a Control Framework for Physical Human-Robot Interaction Toward Industrial Applications*, RSS 2025.
- K. M. Lynch and F. C. Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press, 2017.

## License and citation

The code of this repository is under the [MIT license](LICENSE), © Johnny Garcia. The robot files keep the license of Kinova, and parts of the code come from the Modern Robotics library. [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) has the details, and `python tools/verify_sources.py` checks that those files are unchanged.

If you use the simulator in your work, [CITATION.cff](CITATION.cff) tells you how to cite it.
