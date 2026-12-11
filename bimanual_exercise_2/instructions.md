In this exercise, it is required to perform cooperative manipulation by implementing the task priority
algorithm considering the two Franka Panda manipulators as two distinct robots.

1.  The transformations between the world and the base of each robot must be computed knowing
    that:

        (a) The left arm base coincides with the world frame.
        (b) The right arm base is rotated of π w.r.t. z-axis and is positioned 1.06 m along the x-axis
            and -0.01 m along the y-axis.

2.  The transformation from each base to the respective end-effector is given in the code and is
    retrieved from the URDF model thanks to the Robotic System Toolbox of Matlab.

3.  Then, define the tool frame for both manipulators; the tool frames must be placed at 21.04 cm
    along the z-axis of the end-effector frame and rotated with an angle of -44.9949 deg around the
    z-axis of the end-effector.

4.  The first phase foresees to move the tool frames to the grasping points, by implementing the
    “move to” action for both manipulators. Please note: each manipulator has his own Task
    Priority Inverse Kinematic Algorithm(tpik algorithm). Define the goal frames for each manipulator such
    that their origin corresponds to the grasping points. HINT: the position of the grasping points
    can be computed by knowing the origin of the object frame w Oo and the object length lobj . The
    goal orientation of the tool frames is obtained by rotating the tool frames 30 deg around their
    y-axis.
                        wOo = [0.5, 0, 0.59]⊤ (m);                      (3)
                            length_obj = 12 (cm).                       (4)

    During this phase of the mission, the following safety tasks must be implemented: end-effector
    minimum altitude, minimum manipulability and joint limits. The joint limits specifications can
    be found in the datasheet of the robot. The minimum altitude from the table should be 15 cm.

5.  Once the manipulators reach the grasping points the second phase of the mission should start.
    In this phase, the cooperation policy ensures that the two agents carry out the manipulation
    task together.

        (a) Define the object frame as a rigid body attached to the tool frame of each manipulator.
        (b) You have to move the object to another position while both manipulators hold it firmly.
            The desired object goal position is
                            wOg = [0.60, 0.40, 0.48]⊤ (m)               (5)

        (c) Compute the non-cooperative object frame velocities. HINT: Suppose manipulators com-
            municate ideally and can exchange the respective end-effector velocities
        (d) Apply the coordination policy to the non-cooperative object frame velocities.
        (e) Compute the cooperative object frame velocities.

6.  Once the object has been moved to the required position you have to implement a final phase of
    the mission in which the joint velocities are set to zero, and every action is deactivated except
    for the minimum altitude task.

---

Part of it (steps 1-3) has been already implemented since it was part of a previous exercise I did with the same type of Franka manipulators, only they were considered as a unified robot, here instead they are considered as separate. Indeed, I copied that exercise and used it as a new project, so there is still the code of that exercise. Only thing is that i think i have to split the actionmanagers for the two robots from the start, so even before the two arms actualy reach the object, since it is asked to implement the motion for the two robots separately with two different tpik algorithm at step 4. of the assignment (i talk about it later as well at step 2 in my theoretical guide)

To implement the cooperative policy i have a series of theoretical steps that must be executed at each sampling interval, for some of them i have more or less an idea on how to implement them, but for others it is less clear:
1. need to get the desired object velocity, which should be given by a "reference generator", that provides it to the tpik algorithm of both manipulators.
    What i thought: for this one i am not sure which is the desired object velocity, or better how to compute it, i guess it should be an xdotbar, so i wasn thinking something like gamma*(goal_obj_pos - current_obj_pos) following the structure of the distance zeroing problem(considering the goal is fixed and gamma is a gain), but i am not sure

2. each arm runs its own tpik algorithm with the normal tasks needed to move the object(so i guess this should take place after the object has been grasped by both manipulators), which means maybe a manipulability task, joint limits,... and finally also the task for the tool movement(which i guess has been prolonged already for both manipulators onto the center of the object), but it only computes the corresponding desired velocities (ydot for manipulators A and B), it doesnt actually run them, since they are still taken separately.
    What i thought: about this part i am a bit perplexed about how i should implement two separate tpik algorithm(which i dont think refers to the tpik folder in the project, i mean there are only defined the existing tasks), i was thinking of creating two separate actionmanagers, to manage different actions for the two manipulators, in order to simulate the fact that they are distinct, but in step 8 there will be the need to defined two others tpik procedures, one for each manipulator, which makes me think that by "tpik algorithm" the assignment is referring to an action maybe? 

3. obviously each manipulator also evaluates the corresponding xdotbar of the actions defined at step 2., but again without actually applying them. These will be called: non cooperative velocities (xdot_tool_i=J_tool_i*ydot_i with i=a for arm A and i=b for arm B), and in general they should different from each other.
    What i thought: so i guess that these two velocities, one for each manipualtor, would be the resulting velocities given by the tasks for "motion after grasping" of the two manipualtors, computed considering the two arms separately, which in that scenario would allow each arm to take the object to the goal position. I guess that in this case it would be enough to use the moveObjectTasks already defined in the BimanualMain of the previous exercise(obviously by removing the tasks of the other arm as well as bimanualRigidConstraintTask), but i am not sure how to only compute the xdotbar, and not actually apply it on the robot

4. the two arms must exchange the non cooperative velocities as well as the H matricies: 
H_i=J_tool_i*pseudoinverse(J_tool_i)
    What i thought: the main problem here is linked to point 2., so what things represent the two robots and thus exchange this variables, two actionmanagers perhaps?

5. each robot computes the cooperative velocities, executing this weightes sum(so the result should be the same for both arms):
xdotcap_tool=[1/(mu_a+mu_b)]*(mu_a*xdot_tool_a+mu_b*xdot_tool_b)
with mu_a = mu_0+||xdotbar_tool-xdot_tool_a||^2 and mu_b = mu_0+||xdotbar_tool-xdot_tool_b||^2,
where mu_0 is a constant > 0 but small, xdotbar is the desired object velocity given by the "reference generator" of step 1, xdot_tool_a and xdot_tool_b are the non cooperative velocities. This makes mu_a and mu_b both > 0,
    What i thought: this point should be pretty straightforward since it should be just computation i guess

6. for each arm compute the cartesian constraint matrix C, where C=[H_a -H_b]*[xdotbar; xdotbar] with xdotbar given by the "reference generator" at step 1 i think maybe?
    What i thought: again it shold be simple computation

7. for each arm project the cooperative velocity vector (just the two cooperative velocities xdotcap_tool[which should be the same for both arms] stacked) in the feasible motion subspace, what i get are called feasible cooperative velocities:
[xtilde_tool; xtilde_tool]=H_ab*(I-pseudoinverse(C)*C)*[xdotcap_tool; xdotcap_tool],
where H_ab=[H_a zeros(6x6); zeros(6x6) H_b]
    What i thought: again it shold be simple computation

8. here both agents run a second tpik procedure(which at this point means action) equal to the initial ones, that each arm used to compute the corresponding non cooperative velocity but didnt actually apply it(done at step 2-3), but adding as highest priority task one with the reference rate=xtilde_tool (feasible cooperative velocity) called constrained tool velocity tracking. So it would be sth like(from highest to lowest priority):
constrained tool velocity tracking
joint limits
obstacle avoidance
manipulability
tool velocity tracking(following xdotbar_tool, given by the "reference generator" i think?)
    What i thought: here i link to the step 2, where i said "but in step 8 there will be the need to defined two others tpik procedures, one for each manipulator, which makes me think that by "tpik algorithm" the assignment is referring to an action maybe?" because it seems strange I have to define 4 tpik algorithms, i mean it is correct, but if i use two different actionmanagers, one for each robot, does it mean i have to define 4 total actionmanagers, since i have 4 tpik algorithms? i was thinking 2 actionamangers, and define 2 actions for each one, relative to motion after grasping the object, obviously i will have other actions to move the arm in place to grasp the object

9. actuate separately ydot_a and ydot_b obtained at step 8
    What i thought: 