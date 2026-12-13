// Build with -I pointing at the patched NI driver src directory. No hardware.
#include "sensor_window.hpp"
#include "command_order.hpp"
#include <cassert>
int main() {
    rslip_trace::SensorWindow sensor;
    rslip_trace::Order order;
    assert(!sensor.update(false,1) && !sensor.allow(true,true));
    assert(!sensor.update(true,2) && !sensor.update(true,3));
    assert(sensor.update(true,4) && sensor.epoch==4);
    assert(!sensor.allow(true,false));
    assert(order.accept("12:1:1:0",8 ^ sensor.epoch,1,true));
    assert(sensor.allow(true,true) && sensor.allow(true,false));
    assert(sensor.update(true,5) && sensor.epoch==4);
    assert(!sensor.allow(false,false) && !sensor.allow(true,false));
    assert(sensor.allow(true,true));
    assert(!sensor.update(false,6) && !sensor.armed && !sensor.epoch);
    assert(!sensor.update(true,7) && !sensor.update(true,8));
    assert(sensor.update(true,9) && sensor.epoch==9 && !sensor.allow(true,false));
    assert(!order.accept("12:1:1:0",8 ^ sensor.epoch,2,false));
    assert(order.accept("1:1:1:0",8 ^ sensor.epoch,3,true));
}
