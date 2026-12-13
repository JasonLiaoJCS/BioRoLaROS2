#include <gtest/gtest.h>
#include "policy_target.hpp"
using namespace rinbo_fsm::policy;
TEST(PolicyTarget, DeadmanCannotBeRenewedByInference) {
    Target t{7,10.,9.8,.2,1,1,1,1,1,1,.5};
    EXPECT_NO_THROW(validate(t,10.01,7));
    t[0]=8;t[1]=10.05;
    EXPECT_THROW(validate(t,10.06,8),std::runtime_error);
}
TEST(PolicyTarget, InvalidPacketsNeverReachEffort) {
    Target t{1,1.,0,0,0,0,0,0,0,0,0};
    EXPECT_NO_THROW(validate(t,1.01,1));
    t[3]=.1;EXPECT_THROW(validate(t,1.01,1),std::runtime_error);
    t[3]=.2;EXPECT_THROW(validate(t,1.01,1),std::runtime_error);
    t[2]=1;t[4]=NAN;EXPECT_THROW(validate(t,1.01,1),std::runtime_error);
    t[4]=0;EXPECT_THROW(validate(t,1.11,1),std::runtime_error);
    t[1]=1.12;EXPECT_THROW(validate(t,1.11,1),std::runtime_error);
}
TEST(PolicyTarget, NativeCountsPDAndAllMasksAndDisable) {
    const std::array<double,6> q{100,200,300,400,500,600},v{10,10,10,10,10,10};
    rinbo_fsm::MotionEffort effort{.38,.003,.005};
    for(int mask=0;mask<64;++mask) {
        Servo servo;std::array<bool,6> disabled{};
        for(int i=0;i<6;++i)disabled[i]=mask&(1<<i);
        const auto out=servo.step(q,{},v,disabled,effort,3300,.008,true);
        for(int i=0;i<6;++i) EXPECT_NEAR(out[i],disabled[i]?0:effort.command(.08,10,0),1e-9);
        const auto stopped=servo.step(q,{},v,disabled,effort,3300,.008,false);
        for(double x:stopped)EXPECT_EQ(x,0);
        EXPECT_EQ(servo.position,q);
    }
}
TEST(PolicyTarget, SaturationUsesNativeCapWithoutExtraSlew) {
    Servo servo;servo.reset({});std::array<double,6> v{};v.fill(1000000);
    const auto out=servo.step({}, {},v,{},rinbo_fsm::MotionEffort{.38,.003,.005},3300,.008,true);
    for(double x:out)EXPECT_EQ(x,3300);
}
