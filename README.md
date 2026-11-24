# Warehouse robotics project

For the current **Checkpoint 2 two-Ridgeback demonstration**, start with
[the teammate setup and testing guide](warehouse_sim/TEAMMATE_GUIDE.md).
Use branch `santosh-two-robot-dispatcher`.

- [Checkpoint requirements, verification evidence and presentation outline](warehouse_sim/CHECKPOINT_2.md)
- [Short team progress update](warehouse_sim/TEAM_UPDATE.md)
- [Warehouse assets and older single-robot/native workflows](warehouse_sim/README.md)
- [Custom navigation implementation](warehouse_sim/src/pathfinding/README.md)

The tested checkpoint uses one Gazebo warehouse, two namespaced Ridgebacks,
Nav2 AMCL, our custom A* planner/follower, and a simple fleet dispatcher.
Navigation success confirms arrival at a map location; it does not perform
physical pickup. See the guide for tested behavior and remaining limitations.
