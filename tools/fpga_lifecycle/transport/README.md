# sbRIO driver transport recovery

This is a driver-local copy of the inspected sbRIO `install/include/NodeHandler.h`.
Its existing `0.0.0.0` acceptor and `CORE_IS_MASTER` behavior are preserved.
Only publisher and subscriber lock scope changes:

- Copy the latest outbound packet under the queue lock; release before socket send.
- Release the global dispatcher and inbound queue locks before invoking a callback.

The driver writes FPGA commands and then publishes feedback in the same main loop.
A blocked feedback sender holding its queue mutex could therefore stall the next
motor/all-off write. The matching regression test is
`LatestPacket.BlockedFeedbackSocketDoesNotFreezeDeviceLoopOrOff` in the Bridge tests.
Reinstating the old locking reproduces its failure; the new locking passes.
This establishes a software blocking path, not the cause of every observed stall.

The helper headers match `src/rinbo_ros_bridge/transport/`. Preserve both endpoint
copies when changing them. The installed shared Core header, FPGA bitfile,
register mappings, motor/PWM settings and service start logic are not overwritten.

`build_candidate.py` runs on sbRIO in a staging directory alongside these headers.
It rebuilds current sources using the existing compile/link recipe, writes a
candidate and a manifest, and never executes it or changes the production binary.
Deployment requires a separate inactive-process check, backup and atomic replace.
Current deployment/rollback evidence is in
`docs/diagnostics/stable_recovery_20260914/sbrio-deployment.json`.
