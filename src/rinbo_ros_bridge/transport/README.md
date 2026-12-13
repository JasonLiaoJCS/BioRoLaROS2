# Bridge-local Core transport

`NodeHandler.h` comes from this workspace's previously installed `install/include/NodeHandler.h` (SHA256 `8c01005dd9ab6948a850227bdabbd340ec6a4a84250100f075d3b6fd5207da2c`). The original installed header is unchanged. Only `rinbo_ros_bridge` selects this copy; other build targets retain their current dependencies.

The two publisher connection paths previously called blocking `ClientSocket::Send()` while holding the same queue mutex used by `Publisher::publish()`. A stalled send could block Bridge callbacks, enqueueing stop, and heartbeat scheduling. Both paths now copy the latest packet under the mutex and send that snapshot after releasing it via `latest_packet.hpp`.

Packet serialization, latest-message selection/retransmission, queue capacity, connection frequency, and handling of failed sends remain unchanged. This does not cancel an in-flight packet, guarantee delivery during network failure, or turn the forwarded monitor into a device ACK. No controller watchdog threshold is changed. This patch does not establish that a device-side watchdog exists.

The 2026-09-14 recovery also releases the global spin mutex and receiver queue mutex before invoking subscriber callbacks. A callback blocked in ROS publication must not prevent the sibling feedback stream from dispatching or stop its TCP receiver from draining the connection. Each subscriber retains its single callback thread and latest/replay behavior; `latest_dispatch.hpp` copies the selected message under the queue lock.

The corresponding sbRIO driver patch is in `tools/fpga_lifecycle/transport/`, preserving that host's existing bind/master behavior. Fixing only the Orin sender did not prevent the device loop from blocking while publishing telemetry. Both endpoints must be considered; software-forwarded status is not proof of physical standstill.

`test_latest_packet` simulates a blocked send while a second thread queues stop, and checks latest/repeat and failed-send behavior. No ROS node, Core connection, or hardware is created by these tests.
