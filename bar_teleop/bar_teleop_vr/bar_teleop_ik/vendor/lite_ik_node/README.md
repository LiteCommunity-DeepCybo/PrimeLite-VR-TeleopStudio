# Lite_IK_node differential IK source

These three headers come from
[`Lite_IK_node`](https://github.com/TeamLite-DeepCybo/Lite_IK_node)
`include/lite_ik_node/` at commit `033f5f221a96caf82e9fa00ac2d491411b7179ae`.
Only trailing end-of-file whitespace was normalized.
The upstream package declares Apache-2.0 in `package.xml`; each header carries
its copyright and license notice.

The VR native binding uses `DifferentialIkSolver` with the same Lite arm model
already loaded for VR, supplying its MoveIt FK and Jacobian callbacks. The
standalone ROS topic node and its `move_msgs` dependency are not part of this
in-process integration. If the upstream headers change, recopy all three
together and run `test_lite_differential.py` for both arms.
