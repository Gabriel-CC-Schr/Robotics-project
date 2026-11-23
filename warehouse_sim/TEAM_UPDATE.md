# Checkpoint 2 team update

The core required behaviors have been demonstrated live. The startup problem
was investigated: repeated Fuel scenery downloads and an encoding mistake in
our preparation helper blocked fresh launches. Persistent model caching and
corrected asset preparation now completed a fresh launch with both robots
visible. The fresh-start rehearsal then passed both independent navigation
goals and a dispatched item-location task, with the assigned robot released
back to available.
The earlier 85–90% estimate was a planning judgment, not a measured score.

We have two separately namespaced Ridgebacks in one Gazebo warehouse, each able
to navigate independently to a different goal. A basic dispatcher selects an
available robot by straight-line distance to an item location and sends its
navigation goal. We verified successful arrival, duplicate protection, explicit
failure for an outside-map goal, and availability after completion/failure.
Two overlapping tasks were assigned to different robots and both succeeded.
The combined automated regression suite now has 55 passing tests, including the new startup preparation logic.

Next we need to review/time the short presentation, review the changes for
commit/push, and test setup on a teammate computer before promising portability.
The HP runs the simulation slower than real time, so allow for loading and motion.

Expect a simulation demo of two robots navigating and automatic item-location
assignment. Arrival does not mean physical pickup. AprilTags, Velodyne conversion,
full pickup/delivery mechanics, and advanced fleet traffic management are deferred.
Localization uses Nav2 AMCL, with our existing custom A* planner/follower serving
the NavigateToPose action interface.

The handoff branch is santosh-two-robot-dispatcher. Use TEAMMATE_GUIDE.md for
requirements, first-time setup, cache handling and the exact test sequence.
The checkpoint runbook records evidence and limitations; Git history identifies
the published revision. Existing teammate code was preserved.
