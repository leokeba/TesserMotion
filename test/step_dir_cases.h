// Step and direction motors (docs/DESIGN.md section 4.9): the ramp, the
// motors and their shared enable line, on fake outputs and fake TMC5160s
// strapped for step and direction.
#pragma once

#include <math.h>

#include <vector>

#include <ArduinoJson.h>

#include "TesserAPI.h"

#include "fake_hw.h"
#include "fake_tmc.h"
#include "tessermotion/pulse_words.h"
#include "tessermotion/step_dir.h"
#include "tessermotion/tmc/tmc5160_map.h"
#include "tessermotion/tmc5160.h"
#include "tessermotion/trees.h"

using namespace tessermotion;

namespace {

constexpr int kEnable = 4;
constexpr int kStep1 = 12, kDir1 = 13, kStep2 = 14, kDir2 = 27;
constexpr int kCs1 = 5, kCs2 = 6;
constexpr uint32_t kStepTickUs = 20000;

// Two motors on one enable line, each with a chip strapped for step and
// direction, ticked by hand at 50 Hz.
struct StepDirRig {
    fake::Gpio gpio;
    fake::Spi bus;
    fake::Tmc5160 chip1, chip2;
    Tmc5160 driver1{bus, Tmc5160Config{kCs1, -1}, &gpio};
    Tmc5160 driver2{bus, Tmc5160Config{kCs2, -1}, &gpio};
    fake::PulseOutput out1, out2;
    StepDirGroup group{kEnable, &gpio};
    StepDirMotor motor1{out1, driver1, group, StepDirConfig{kStep1, kDir1}, &gpio};
    StepDirMotor motor2{out2, driver2, group, StepDirConfig{kStep2, kDir2}, &gpio};
    Motion motion;
    uint64_t now = 1000000;

    StepDirRig(bool pulseBeginOk = true, bool pulseStartOk = true) {
        out1.beginOk = pulseBeginOk;
        out1.startOk = pulseStartOk;
        driver1.settings.microsteps = 16;
        driver2.settings.microsteps = 16;
        chip1.stepDir = true;
        chip2.stepDir = true;
        chip1.powerOn();
        chip2.powerOn();
        chip1.attach(bus, kCs1);
        chip2.attach(bus, kCs2);
        group.add(motor1);
        group.add(motor2);
        motion.add(group);
        motion.add(driver1);
        motion.add(driver2);
        motion.add(motor1);
        motion.add(motor2);
        fake::now = now;  // the platform's clock is the ticks' clock
        motion.begin();
    }
    void tick(int n = 1) {
        for (int i = 0; i < n; i++) {
            now += kStepTickUs;
            fake::now = now;
            motion.step(now);
        }
    }
    bool dirHigh1() { return gpio.level[kDir1]; }
};

// The planner alone, at 1 MHz ticks.
constexpr uint32_t kPlannerHz = 1000000;

}  // namespace

TEST(step_planner_ramps_to_its_goal) {
    StepPlanner p;
    p.configure(1000, kPlannerHz, 2);
    p.start(1);
    uint32_t last = 0;
    for (int i = 0; i < 5000; i++) {
        uint32_t period = p.next(100);
        CHECK(period > 0);
        CHECK(p.speed() <= 100.0001f);
        if (i > 0) CHECK(period <= last + 1);  // speeding up: periods shrink
        last = period;
    }
    CHECK(fabsf(p.speed() - 100) < 1e-3f);
    CHECK_EQ(last, 10000u);  // 100 µsteps/s at 1 MHz
    // The first pulse from rest: t = √(2/a) = 44.7 ms.
    StepPlanner q;
    q.configure(1000, kPlannerHz, 2);
    q.start(1);
    CHECK(fabsf(static_cast<float>(q.next(100)) - 44721.0f) < 2);
}

TEST(step_planner_brakes_to_rest_before_it_turns) {
    StepPlanner p;
    p.configure(1000, kPlannerHz, 2);
    p.start(1);
    for (int i = 0; i < 2000; i++) p.next(100);
    CHECK(fabsf(p.speed() - 100) < 1e-3f);
    // Against the direction: the speed falls to 0, never through it.
    int pulses = 0;
    for (;;) {
        uint32_t period = p.next(-100);
        if (period == 0) break;
        CHECK(p.speed() >= 0);
        CHECK(p.dir() == 1);
        pulses++;
        CHECK(pulses < 100000);
    }
    CHECK(p.speed() == 0);
    CHECK(pulses > 0);
    // At rest, the train ends for any goal against its direction.
    CHECK_EQ(p.next(-100), 0u);
    CHECK_EQ(p.next(0), 0u);
}

TEST(step_planner_jumps_without_acceleration) {
    StepPlanner p;
    p.configure(0, kPlannerHz, 2);
    p.start(-1);
    CHECK_EQ(p.next(-500), 2000u);  // 500 µsteps/s at 1 MHz
    CHECK(fabsf(p.speed() - 500) < 1e-3f);
    CHECK_EQ(p.next(-500), 2000u);
    CHECK_EQ(p.next(500), 2000u);  // the other way: the last pulse of this direction
    CHECK(p.speed() == 0);
    CHECK_EQ(p.next(500), 0u);  // at rest: the train ends
    CHECK(p.dir() == -1);
}

TEST(step_planner_rmt_refill_uses_fixed_point_ramp) {
    StepPlanner p;
    p.configure(51200, 10000000, 22);
    p.start(1);
    CHECK_EQ(p.next(853), 62500u);
    CHECK_EQ(p.roundedSpeed(), 320);
    for (int i = 0; i < 100; i++) p.next(853);
    CHECK_EQ(p.roundedSpeed(), 853);
    CHECK_EQ(p.next(853), 11723u);
}

TEST(step_planner_finite_move_is_exact_and_obeys_both_rates) {
    StepPlanner p;
    p.configureMove(800, 1200, 4000, kPlannerHz, 2);
    p.start(1);
    std::vector<uint32_t> periods;
    for (uint64_t left = 1000; left > 0; --left) {
        const uint32_t period = p.nextMove(left);
        CHECK(period >= 2);
        periods.push_back(period);
    }
    CHECK_EQ(periods.size(), 1000u);
    CHECK_EQ(p.nextMove(0), 0u);
    CHECK(p.speed() == 0);
    CHECK(periods.front() > periods[100]);  // acceleration
    CHECK(periods[500] <= periods[100]);
    CHECK(periods.back() > periods[periods.size() - 100]);  // deceleration

    StepPlanner one;
    one.configureMove(800, 1200, 4000, kPlannerHz, 2);
    one.start(-1);
    CHECK(one.nextMove(1) > 0);
    CHECK(one.speed() == 0);
    CHECK_EQ(one.nextMove(0), 0u);
}

TEST(step_planner_periods_at_the_longest_and_shortest) {
    StepPlanner p;
    p.configure(0, kPlannerHz, 2);
    p.start(1);
    // A speed of 0.5 µsteps/s would be 2 s: the period is at most 1 s.
    p.next(0);  // still at rest: ends
    StepPlanner slow;
    slow.configure(0, kPlannerHz, 2);
    slow.start(1);
    CHECK(slow.next(1) == 1000000u);  // 1 µstep/s
    StepPlanner fast;
    fast.configure(0, kPlannerHz, 2);
    fast.start(1);
    CHECK_EQ(fast.next(10000000), 2u);  // never shorter than minTicks
}

TEST(step_dir_plays_a_velocity_and_holds) {
    StepDirRig r;
    CHECK(r.motor1.present());
    CHECK_EQ(r.motor1.microsteps(), 16u);
    CHECK(!r.motor1.setVelocity(1000));  // disabled
    r.motor1.enable(true);
    CHECK(r.motor1.enabled());
    CHECK(r.motor2.enabled());  // one line
    CHECK(!r.gpio.level[kEnable]);
    CHECK(r.motor1.setVelocity(1000));
    CHECK(r.motor1.velocity() == 1000);
    r.tick(2);  // DIR first, then the train
    CHECK(r.out1.starts == 1);
    CHECK(r.dirHigh1());
    // Jumps: 1000 µsteps/s at 10 MHz is a period of 10000 ticks.
    r.out1.pump(10);
    for (size_t i = 0; i < 10; i++) CHECK_EQ(r.out1.periods[i], 10000u);
    CHECK(r.motor1.actualVelocity() == 1000);
    CHECK(r.out2.starts == 0);  // the other motor is still at rest
    r.motor1.hold();
    CHECK(r.motor1.velocity() == 0);
    r.tick();
    r.out1.pump(1000);
    CHECK(!r.out1.running());
    CHECK(r.motor1.actualVelocity() == 0);
    CHECK(r.motor1.enabled());  // held: enabled, at rest
}

TEST(step_dir_ramps_through_zero_and_changes_direction_at_rest) {
    StepDirRig r;
    r.motor1.ramp.acceleration = 20000;
    r.motor1.enable(true);
    CHECK(r.motor1.setVelocity(500));
    r.tick(2);
    CHECK(r.out1.running());
    r.out1.pump(200);
    CHECK(r.motor1.actualVelocity() > 0);
    CHECK(r.motor1.actualVelocity() < 500 + 1);
    // Reverse: the chip's direction waits until the train has stopped.
    CHECK(r.motor1.setVelocity(-500));
    for (int i = 0; i < 5; i++) {
        r.tick();
        if (r.out1.running()) CHECK(r.dirHigh1());
        else break;
    }
    r.out1.pump(100000);
    CHECK(!r.out1.running());
    CHECK(r.motor1.actualVelocity() == 0);
    CHECK(r.dirHigh1());  // not changed while it played
    r.tick();             // now at rest: DIR goes low
    CHECK(!r.dirHigh1());
    r.tick();             // the first pulse, after the setup time
    CHECK(r.out1.running());
    CHECK(r.out1.starts == 2);
    const size_t before = r.out1.periods.size();
    r.out1.pump(300);
    CHECK(r.out1.periods.size() == before + 300);
    CHECK(r.motor1.actualVelocity() < 0);
}

TEST(step_dir_relative_moves_commit_exact_open_loop_endpoints) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.commandedPositionValid());
    CHECK_EQ(r.motor1.commandedPosition256(), 0);
    CHECK(r.motor1.moveRelative(1000, 800, 1200, 4000));
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Running);
    CHECK_EQ(r.motor1.commandedPosition256(), 0);  // not committed until drained

    r.tick(2);
    CHECK(r.out1.running());
    CHECK_EQ(r.out1.pump(2000), 1000u);
    CHECK(!r.out1.running());
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Complete);  // drained: settled on read
    CHECK_EQ(r.motor1.commandedPosition256(), 16000);
    r.tick();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Complete);
    CHECK(r.motor1.commandedPositionValid());
    CHECK(r.motor1.actualVelocity() == 0);

    r.driver1.setMicrosteps(32);
    CHECK_EQ(r.motor1.microsteps(), 32u);
    r.out1.periods.clear();
    CHECK(r.motor1.moveRelative(-2000, 600, 2000, 8000));
    r.tick(2);
    CHECK(r.out1.running());
    CHECK_EQ(r.out1.pump(3000), 2000u);
    r.tick();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Complete);
    CHECK_EQ(r.motor1.commandedPosition256(), 0);
}

TEST(step_dir_hold_decelerates_relative_move_and_keeps_commanded_position_valid) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.moveRelative(500, 300, 1000, 1000));
    r.tick(2);
    CHECK(r.out1.running());
    CHECK(r.out1.pump(10) > 0);
    const uint32_t stopsBefore = r.out1.stops;
    r.motor1.hold();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Stopping);
    CHECK_EQ(r.out1.stops, stopsBefore);
    CHECK_EQ(r.motor1.commandedPosition256(), 0);
    CHECK(r.out1.pump(100000) > 0);
    CHECK(!r.out1.running());
    r.tick();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Cancelled);
    CHECK(r.motor1.commandedPositionValid());
    CHECK(r.motor1.commandedPosition256() > 0);
    CHECK(r.motor1.commandedPosition256() < 500 * StepDirMotor::kPositionUnitsPerFullStep / 16);
    CHECK(r.motor1.moveRelative(-10, 100, 100, 100));
}

TEST(step_dir_disable_interrupts_relative_move_and_invalidates_position) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.moveRelative(500, 300, 1000, 1000));
    r.tick(2);
    CHECK(r.out1.running());
    CHECK(r.out1.pump(10) > 0);
    r.motor1.enable(false);
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Interrupted);
    CHECK(!r.motor1.commandedPositionValid());
    CHECK_EQ(r.motor1.commandedPosition256(), 160);  // the generated pulses, though some may not have played
}

TEST(step_dir_mres_change_during_relative_move_interrupts_and_invalidates_position) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.moveRelative(500, 300, 1000, 1000));
    r.tick(2);
    CHECK(r.out1.running());
    CHECK(r.out1.pump(10) > 0);
    r.driver1.setMicrosteps(32);
    r.tick();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Interrupted);
    CHECK(!r.motor1.commandedPositionValid());
    CHECK_EQ(r.motor1.commandedPosition256(), 160);  // counted at the old resolution
    CHECK(!r.out1.running());
}

TEST(step_dir_relative_move_start_failure_is_observable) {
    StepDirRig r(true, false);
    r.motor1.enable(true);
    CHECK(r.motor1.moveRelative(10, 100, 100, 100));
    r.tick(2);
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Failed);
    CHECK(r.motor1.commandedPositionValid());
    CHECK_EQ(r.motor1.commandedPosition256(), 0);
    CHECK_EQ(r.motor1.pulseStartFailures(), 1u);
}

TEST(step_dir_velocity_mode_counts_its_pulses_into_the_position) {
    StepDirRig r;
    r.motor1.ramp.acceleration = 20000;
    r.motor1.enable(true);
    CHECK(r.motor1.setVelocity(500));
    CHECK(r.motor1.commandedPositionValid());
    r.tick(2);
    CHECK(r.out1.running());
    size_t forward = r.out1.pump(300);
    CHECK_EQ(forward, 300u);
    CHECK_EQ(r.motor1.commandedPosition256(), 0);  // committed at rest, not while it plays
    // Reverse: the forward train brakes to rest, then a backward one plays.
    CHECK(r.motor1.setVelocity(-500));
    forward += r.out1.pump(100000);
    CHECK(!r.out1.running());
    r.tick();
    CHECK_EQ(r.motor1.commandedPosition256(), static_cast<int64_t>(forward) * 16);  // 256 / MRES 16
    r.tick();  // the setup time
    CHECK(r.out1.running());
    size_t backward = r.out1.pump(120);
    r.motor1.hold();
    backward += r.out1.pump(100000);
    CHECK(!r.out1.running());
    r.tick();
    CHECK(r.motor1.commandedPositionValid());
    CHECK_EQ(r.motor1.commandedPosition256(), (static_cast<int64_t>(forward) - static_cast<int64_t>(backward)) * 16);
    // A relative move follows without a zero.
    CHECK(r.motor1.moveRelative(10, 100, 1000, 1000));
}

TEST(step_dir_velocity_position_survives_a_deadman_stop) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.setVelocity(-1000));
    r.tick(2);
    const size_t pulses = r.out1.pump(40);
    r.tick(60);  // not renewed: the deadman ends the train
    CHECK_EQ(r.out1.pump(100000), 1u);  // speeds jump: one last pulse at rest's goal
    CHECK(!r.out1.running());
    r.tick();
    CHECK(r.motor1.commandedPositionValid());
    CHECK_EQ(r.motor1.commandedPosition256(), -static_cast<int64_t>(pulses + 1) * 16);
}

TEST(step_dir_velocity_counts_a_long_train_across_ticks) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.setVelocity(2000));
    r.tick(2);
    size_t pulses = 0;
    for (int i = 0; i < 50; i++) {
        pulses += r.out1.pump(40);
        r.motor1.setVelocity(2000);
        r.tick();  // drains the count while the train plays
    }
    r.motor1.hold();
    pulses += r.out1.pump(100000);
    CHECK_EQ(r.motor1.commandedPosition256(), static_cast<int64_t>(pulses) * 16);  // the getter settles too
    CHECK(r.motor1.commandedPositionValid());
}

TEST(step_dir_disable_during_velocity_invalidates_position) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.setVelocity(400));
    r.tick(2);
    CHECK(r.out1.pump(10) > 0);
    r.motion.stopAll();
    CHECK(!r.motor1.commandedPositionValid());
    r.motor1.enable(true);
    CHECK(!r.motor1.moveRelative(10, 100, 100, 100));
    CHECK(r.motor1.zeroCommandedPosition());
    CHECK(r.motor1.moveRelative(10, 100, 100, 100));
}

TEST(step_dir_disable_after_a_drained_train_keeps_position) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.setVelocity(400));
    r.tick(2);
    size_t pulses = r.out1.pump(10);
    r.motor1.hold();
    pulses += r.out1.pump(100000);
    CHECK(!r.out1.running());
    r.motor1.enable(false);  // before any tick saw the train end
    CHECK(r.motor1.commandedPositionValid());
    CHECK_EQ(r.motor1.commandedPosition256(), static_cast<int64_t>(pulses) * 16);

    // The same for a finite move.
    r.motor1.enable(true);
    CHECK(r.motor1.moveRelative(-30, 300, 1000, 1000));
    r.tick(2);
    CHECK_EQ(r.out1.pump(100000), 30u);
    r.motor1.enable(false);
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Complete);
    CHECK(r.motor1.commandedPositionValid());
    CHECK_EQ(r.motor1.commandedPosition256(), (static_cast<int64_t>(pulses) - 30) * 16);
}

TEST(step_dir_mres_change_during_velocity_invalidates_position) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.setVelocity(400));
    r.tick(2);
    CHECK(r.out1.pump(10) > 0);
    r.driver1.setMicrosteps(32);
    r.tick();
    CHECK(!r.motor1.commandedPositionValid());
    CHECK(r.out1.running());  // the velocity plays on; only the count is lost
    r.motor1.hold();
    r.out1.pump(100000);
    r.tick();
    CHECK(!r.motor1.commandedPositionValid());
}

TEST(step_dir_zero_after_a_drained_velocity_train_is_not_overwritten) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.setVelocity(400));
    r.tick(2);
    r.out1.pump(10);
    r.motor1.hold();
    r.out1.pump(100000);
    CHECK(r.motor1.zeroCommandedPosition());  // before a tick commits the train
    r.tick();
    CHECK_EQ(r.motor1.commandedPosition256(), 0);
}

TEST(step_planner_knows_whether_it_can_stop_in_time) {
    StepPlanner p;
    p.configureMove(1000, 10000, 10000, kPlannerHz, 2);
    p.start(1);
    for (uint64_t left = 100000; left > 99000; --left) p.nextMove(left);
    CHECK(fabsf(p.speed() - 1000) < 1);
    // v²/2a = 1000² / 20000 = 50 pulses to stop.
    CHECK(!p.canStopWithin(40));
    CHECK(p.canStopWithin(60));
    CHECK(!p.canStopWithin(0));
    StepPlanner rest;
    rest.configureMove(1000, 10000, 10000, kPlannerHz, 2);
    CHECK(rest.canStopWithin(1));
}

TEST(step_dir_relative_moves_add_up_while_running) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.moveRelative(1000, 800, 1200, 4000));
    r.tick(2);
    CHECK_EQ(r.out1.pump(100), 100u);
    CHECK(r.motor1.moveRelative(500, 800, 1200, 4000));  // the running move goes on
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Running);
    CHECK_EQ(r.out1.pump(100000), 1400u);
    r.tick();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Complete);
    CHECK_EQ(r.motor1.commandedPosition256(), 1500 * 16);
    CHECK_EQ(r.out1.starts, 1u);  // without a stop between
}

TEST(step_dir_move_to_retargets_behind_by_braking_and_coming_back) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.moveTo(1000 * 16, 800, 1200, 4000));
    r.tick(2);
    CHECK_EQ(r.out1.pump(300), 300u);
    CHECK(r.dirHigh1());
    CHECK(r.motor1.moveTo(100 * 16, 800, 1200, 4000));  // behind
    const size_t out = 300 + r.out1.pump(100000);       // brakes: the train ends past 300
    CHECK(out > 300u);
    CHECK(!r.out1.running());
    r.tick();  // the first train committed, DIR turns
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Running);
    CHECK_EQ(r.motor1.commandedPosition256(), static_cast<int64_t>(out) * 16);
    CHECK(!r.dirHigh1());
    r.tick();  // after the setup time, back
    CHECK(r.out1.running());
    CHECK_EQ(r.out1.pump(100000), out - 100);
    r.tick();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Complete);
    CHECK_EQ(r.motor1.commandedPosition256(), 100 * 16);
    CHECK(r.motor1.commandedPositionValid());
}

TEST(step_dir_move_to_too_close_ahead_overshoots_and_returns) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.moveTo(5000 * 16, 2000, 4000, 4000));
    r.tick(2);
    r.out1.pump(1000);  // at speed: 2000² / 8000 = 500 pulses to stop
    CHECK(r.motor1.moveTo(1010 * 16, 2000, 4000, 4000));
    const size_t out = 1000 + r.out1.pump(100000);
    CHECK(out > 1010u);
    r.tick(2);
    CHECK_EQ(r.out1.pump(100000), out - 1010);
    r.tick();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Complete);
    CHECK_EQ(r.motor1.commandedPosition256(), 1010 * 16);
}

TEST(step_dir_move_to_rounds_to_the_nearest_pulse) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.moveTo(10 * 16 + 9, 800, 1200, 4000));
    r.tick(2);
    CHECK_EQ(r.out1.pump(1000), 11u);
    r.tick();
    CHECK_EQ(r.motor1.commandedPosition256(), 11 * 16);
    CHECK(r.motor1.moveTo(11 * 16 + 3, 800, 1200, 4000));  // already there
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Complete);
}

TEST(step_dir_hold_then_retarget_resumes_the_move) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.moveTo(1000 * 16, 300, 1000, 1000));
    r.tick(2);
    r.out1.pump(50);
    r.motor1.hold();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Stopping);
    CHECK(r.motor1.moveTo(500 * 16, 300, 1000, 1000));
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Running);
    CHECK_EQ(r.out1.pump(100000), 450u);
    r.tick();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Complete);
    CHECK_EQ(r.motor1.commandedPosition256(), 500 * 16);
}

TEST(step_dir_move_blends_from_a_velocity_braking_out) {
    StepDirRig r;
    r.motor1.ramp.acceleration = 20000;
    r.motor1.enable(true);
    CHECK(r.motor1.setVelocity(500));
    r.tick(2);
    CHECK_EQ(r.out1.pump(50), 50u);
    r.motor1.hold();  // 0 set, the train still playing
    CHECK(r.out1.running());
    CHECK(r.motor1.moveRelative(200, 500, 20000, 20000));  // no force needed
    CHECK_EQ(r.out1.pump(100000), 200u);
    r.tick();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Complete);
    CHECK_EQ(r.motor1.commandedPosition256(), 250 * 16);
    CHECK_EQ(r.out1.starts, 1u);
}

TEST(step_dir_force_takes_over_a_velocity) {
    StepDirRig r;
    r.motor1.ramp.acceleration = 20000;
    r.motor1.enable(true);
    CHECK(r.motor1.setVelocity(-500));
    r.tick(2);
    CHECK_EQ(r.out1.pump(60), 60u);
    CHECK(!r.motor1.moveRelative(100, 500, 20000, 20000));  // a velocity is set
    CHECK(!r.motor1.moveTo(0, 500, 20000, 20000));
    CHECK(r.motor1.moveTo(0, 500, 20000, 20000, true));  // back where it started
    CHECK(r.motor1.velocity() == 0);
    const size_t out = 60 + r.out1.pump(100000);  // brakes, the train ends
    r.tick(3);                                    // commit, DIR, start
    CHECK(r.out1.running());
    CHECK_EQ(r.out1.pump(100000), out);
    r.tick();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Complete);
    CHECK_EQ(r.motor1.commandedPosition256(), 0);
    CHECK(r.motor1.commandedPositionValid());
}

TEST(step_dir_force_moves_with_an_invalid_position) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.setVelocity(400));
    r.tick(2);
    r.out1.pump(10);
    r.motion.stopAll();
    CHECK(!r.motor1.commandedPositionValid());
    const int64_t before = r.motor1.commandedPosition256();
    r.motor1.enable(true);
    CHECK(!r.motor1.moveRelative(-30, 300, 1000, 1000));
    CHECK(r.motor1.moveRelative(-30, 300, 1000, 1000, true));
    r.tick(2);
    CHECK_EQ(r.out1.pump(100000), 30u);
    r.tick();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Complete);
    CHECK(!r.motor1.commandedPositionValid());  // still unknown, still counted
    CHECK_EQ(r.motor1.commandedPosition256(), before - 30 * 16);
}

TEST(step_dir_set_commanded_position_at_rest_and_while_moving) {
    StepDirRig r;
    CHECK(r.motor1.setCommandedPosition(5000));
    CHECK_EQ(r.motor1.commandedPosition256(), 5000);
    r.motor1.enable(true);
    r.motor1.setVelocity(400);
    r.tick(2);
    r.out1.pump(10);
    r.motion.stopAll();
    CHECK(!r.motor1.commandedPositionValid());
    CHECK(r.motor1.setCommandedPosition(-160));
    CHECK(r.motor1.commandedPositionValid());
    CHECK_EQ(r.motor1.commandedPosition256(), -160);

    // While a move plays: the pulses so far are where it says, and the move
    // keeps its remaining distance.
    r.motor1.enable(true);
    CHECK(r.motor1.moveRelative(1000, 800, 1200, 4000));
    r.tick(2);
    CHECK_EQ(r.out1.pump(100), 100u);
    CHECK(r.motor1.setCommandedPosition(0));
    CHECK_EQ(r.out1.pump(100000), 900u);
    r.tick();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Complete);
    CHECK_EQ(r.motor1.commandedPosition256(), 900 * 16);
    CHECK(!r.motor1.setCommandedPosition(int64_t(1) << 62));
}

TEST(step_dir_velocity_takes_a_new_acceleration_while_it_plays) {
    StepDirRig r;
    r.motor1.ramp.acceleration = 1000;
    r.motor1.enable(true);
    CHECK(r.motor1.setVelocity(1000));
    r.tick(2);
    r.out1.pump(5);
    CHECK(r.out1.periods.back() > 50000u);  // still slow: ~100 µsteps/s
    r.motor1.ramp.acceleration = 0;         // jumps from now on
    r.tick();
    r.out1.pump(3);
    CHECK_EQ(r.out1.periods.back(), 10000u);  // 1000 µsteps/s at 10 MHz
    CHECK_EQ(r.out1.starts, 1u);
}

TEST(step_dir_move_rates_change_while_it_plays) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(!r.motor1.setMoveRates(1000, 1000, 1000));  // no move
    CHECK(r.motor1.moveRates().maxSpeed == 0);
    CHECK(r.motor1.moveTo(5000 * 16, 500, 5000, 5000));
    r.tick(2);
    r.out1.pump(500);
    CHECK_EQ(r.out1.periods.back(), 20000u);  // cruising at 500
    CHECK(r.motor1.setMoveRates(2000, 5000, 5000));
    CHECK(r.motor1.moveRates().maxSpeed == 2000);
    r.out1.pump(1500);
    CHECK_EQ(r.out1.periods.back(), 5000u);  // cruising at 2000
    CHECK_EQ(r.out1.pump(100000), 3000u);
    r.tick();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Complete);
    CHECK_EQ(r.motor1.commandedPosition256(), 5000 * 16);
    CHECK_EQ(r.out1.starts, 1u);
}

TEST(step_dir_move_given_a_deceleration_too_low_to_stop_comes_back) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.moveTo(1000 * 16, 2000, 8000, 8000));
    r.tick(2);
    r.out1.pump(600);  // 400 left; 2000² / 16000 = 250 to stop
    CHECK(r.motor1.setMoveRates(2000, 8000, 1000));  // 2000 to stop now
    const size_t out = 600 + r.out1.pump(100000);
    CHECK(out > 1000u);
    r.tick(3);
    CHECK_EQ(r.out1.pump(100000), out - 1000);
    r.tick();
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Complete);
    CHECK_EQ(r.motor1.commandedPosition256(), 1000 * 16);
    CHECK_EQ(r.out1.starts, 2u);
}

TEST(step_dir_a_lowered_max_speed_applies_to_what_plays) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.moveTo(5000 * 16, 2000, 8000, 8000));
    r.tick(2);
    r.out1.pump(1000);
    CHECK_EQ(r.out1.periods.back(), 5000u);
    r.motor1.settings.maxSpeed = 500;
    r.tick();
    CHECK(r.motor1.moveRates().maxSpeed == 500);
    r.out1.pump(500);
    CHECK_EQ(r.out1.periods.back(), 20000u);
    r.out1.pump(100000);
    r.tick();
    CHECK_EQ(r.motor1.commandedPosition256(), 5000 * 16);

    CHECK(r.motor1.setVelocity(-400));
    r.motor1.settings.maxSpeed = 300;
    r.tick();
    CHECK(r.motor1.velocity() == -300);
}

TEST(step_dir_velocity_takes_over_a_running_move_without_stopping) {
    StepDirRig r;
    r.motor1.ramp.acceleration = 8000;
    r.motor1.enable(true);
    CHECK(r.motor1.moveTo(5000 * 16, 2000, 8000, 8000));
    r.tick(2);
    size_t pulses = r.out1.pump(1000);
    CHECK_EQ(r.out1.periods.back(), 5000u);  // cruising at 2000
    CHECK(r.motor1.setVelocity(500));
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Cancelled);
    CHECK(r.motor1.velocity() == 500);
    pulses += r.out1.pump(1000);
    CHECK_EQ(r.out1.periods.back(), 20000u);  // down to 500 on the ramp
    CHECK(r.out1.running());
    CHECK_EQ(r.out1.starts, 1u);
    r.motor1.hold();
    pulses += r.out1.pump(100000);
    r.tick();
    CHECK(r.motor1.commandedPositionValid());
    CHECK_EQ(r.motor1.commandedPosition256(), static_cast<int64_t>(pulses) * 16);
}

TEST(step_dir_velocity_against_a_move_brakes_and_turns) {
    StepDirRig r;
    r.motor1.ramp.acceleration = 8000;
    r.motor1.enable(true);
    CHECK(r.motor1.moveTo(5000 * 16, 2000, 8000, 8000));
    r.tick(2);
    const size_t forward = r.out1.pump(1000);
    CHECK(r.motor1.setVelocity(-1000));
    const size_t braking = r.out1.pump(100000);  // to rest, the train ends
    CHECK(!r.out1.running());
    r.tick(3);  // commit, DIR, start
    CHECK(r.out1.running());
    CHECK(!r.dirHigh1());
    const size_t back = r.out1.pump(300);
    r.motor1.hold();
    const size_t stop = r.out1.pump(100000);
    r.tick();
    CHECK_EQ(r.motor1.commandedPosition256(),
             (static_cast<int64_t>(forward + braking) - static_cast<int64_t>(back + stop)) * 16);
    CHECK(r.motor1.commandedPositionValid());
}

TEST(step_dir_velocity_before_a_move_starts_replaces_it) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.moveRelative(100, 500, 1000, 1000));
    CHECK(r.motor1.setVelocity(-200));  // not started: nothing played
    CHECK(r.motor1.moveState() == StepDirMotor::MoveState::Cancelled);
    r.tick(2);
    CHECK(r.out1.running());
    CHECK(!r.dirHigh1());
}

TEST(step_dir_zero_commanded_position_requires_enabled_idle_motor) {
    StepDirRig r;
    CHECK(!r.motor1.zeroCommandedPosition());
    CHECK(!r.motor1.enabled());
    CHECK_EQ(r.motor1.commandedPosition256(), 0);

    r.motor1.enable(true);
    CHECK(r.motor1.moveRelative(20, 100, 100, 100));
    r.tick(2);
    CHECK(r.out1.running());
    CHECK(r.out1.pump(10) > 0);
    CHECK(!r.motor1.zeroCommandedPosition());

    r.motor1.hold();
    CHECK(!r.motor1.zeroCommandedPosition());
    CHECK(r.out1.pump(100000) > 0);
    CHECK(!r.out1.running());

    CHECK(r.motor1.commandedPositionValid());
    CHECK(r.motor1.commandedPosition256() > 0);
    const uint32_t starts = r.out1.starts;
    const uint32_t stops = r.out1.stops;
    CHECK(r.motor1.zeroCommandedPosition());
    CHECK_EQ(r.motor1.commandedPosition256(), 0);
    CHECK(r.motor1.commandedPositionValid());
    CHECK(r.motor1.enabled());
    CHECK(!r.out1.running());
    CHECK_EQ(r.out1.starts, starts);
    CHECK_EQ(r.out1.stops, stops);
}

TEST(step_dir_zero_commanded_position_refuses_velocity_and_running_output) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.setVelocity(100));
    CHECK(!r.motor1.zeroCommandedPosition());
    r.tick(2);
    CHECK(r.out1.running());
    CHECK(r.out1.pump(10) > 0);
    r.motor1.hold();
    CHECK(!r.motor1.zeroCommandedPosition());
    CHECK(r.out1.pump(100000) > 0);
    CHECK(!r.out1.running());
    CHECK(r.motor1.zeroCommandedPosition());
    CHECK_EQ(r.motor1.commandedPosition256(), 0);
    CHECK(r.motor1.commandedPositionValid());
}

TEST(step_dir_waits_for_its_setup_time) {
    StepDirRig r;
    r.motor1.settings.dirSetupUs = 50000;  // 2.5 ticks at 50 Hz
    r.motor1.enable(true);
    r.motor1.setVelocity(100);
    r.tick();  // DIR set now
    CHECK(!r.out1.running());
    r.tick();  // 20 ms: not yet
    CHECK(!r.out1.running());
    r.tick();  // 40 ms: not yet
    CHECK(!r.out1.running());
    r.tick();  // 60 ms: started
    CHECK(r.out1.running());
}

TEST(step_dir_reports_pulse_output_failures) {
    StepDirRig beginFailure(false);
    CHECK(!beginFailure.motor1.pulseOutputReady());
    beginFailure.motor1.enable(true);
    CHECK(beginFailure.motor1.setVelocity(1000));
    beginFailure.tick(2);
    CHECK_EQ(beginFailure.out1.startAttempts, 0u);
    CHECK_EQ(beginFailure.motor1.pulseStartFailures(), 0u);

    StepDirRig startFailure(true, false);
    CHECK(startFailure.motor1.pulseOutputReady());
    startFailure.motor1.enable(true);
    CHECK(startFailure.motor1.setVelocity(1000));
    startFailure.tick(2);
    CHECK_EQ(startFailure.out1.startAttempts, 1u);
    CHECK_EQ(startFailure.motor1.pulseStartFailures(), 1u);
}

TEST(step_dir_deadman_stops_an_unrenewed_velocity) {
    StepDirRig r;
    r.motor1.ramp.acceleration = 20000;
    r.motor1.enable(true);
    r.motor1.setVelocity(300);
    r.tick(2);
    r.out1.pump(20);
    r.tick(60);  // 1.2 s without renewing
    CHECK(r.motor1.velocity() == 0);
    r.out1.pump(100000);
    CHECK(!r.out1.running());
    CHECK(r.motor1.actualVelocity() == 0);
    // Renewed, it turns on.
    r.motor1.setVelocity(300);
    r.tick(2);
    CHECK(r.out1.running());
}

TEST(step_dir_keeps_velocity_when_tick_timestamp_predates_renewal) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.setVelocity(1000));

    // Motion captures `now` before an earlier Part renews the velocity.
    r.motor1.update(fake::now - 1);
    CHECK_EQ(r.motor1.velocity(), 1000.0f);

    r.tick();
    CHECK(r.out1.running());
}

TEST(step_dir_group_shares_its_enable_line) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor2.enabled());
    CHECK(r.driver1.enabled());
    CHECK(r.driver2.enabled());  // each chip's power stage follows the group
    CHECK(r.motor2.setVelocity(-200));
    r.tick(2);
    CHECK(r.out2.running());
    r.motor2.enable(false);
    CHECK(!r.motor1.enabled());
    CHECK(r.gpio.level[kEnable]);  // high: disabled
    CHECK(!r.out2.running());
    CHECK(r.motor2.velocity() == 0);
    CHECK(!r.driver1.enabled());
    CHECK(!r.driver2.enabled());
    CHECK(!r.motor1.setVelocity(100));
}

TEST(step_dir_stop_disables_the_group) {
    StepDirRig r;
    r.motor1.enable(true);
    r.motor1.setVelocity(400);
    r.tick(2);
    CHECK(r.out1.running());
    r.motion.stopAll();
    CHECK(!r.out1.running());
    CHECK(!r.motor1.enabled());
    CHECK(!r.motor2.enabled());
    CHECK(r.gpio.level[kEnable]);
}

TEST(step_dir_clamps_velocity_and_claims) {
    StepDirRig r;
    r.motor1.enable(true);
    CHECK(r.motor1.setVelocity(1e9f));
    CHECK(r.motor1.velocity() == r.motor1.settings.maxSpeed);
    CHECK(r.motor1.setVelocity(-1e9f));
    CHECK(r.motor1.velocity() == -r.motor1.settings.maxSpeed);
    CHECK(r.motor1.owner().empty());
    r.motor1.claim("motophonique");
    CHECK(r.motor1.owner() == "motophonique");
    r.motor1.release();
    CHECK(r.motor1.owner().empty());
}

TEST(step_dir_group_refuses_a_fifth_motor) {
    StepDirGroup g(-1);
    fake::PulseOutput out;
    fake::Spi bus;
    Tmc5160 chip{bus, Tmc5160Config{7, -1}};
    StepDirMotor m(out, chip, g, StepDirConfig{1, 2});
    for (size_t i = 0; i < StepDirGroup::kMaxMotors; i++) CHECK(g.add(m));
    CHECK(!g.add(m));
}

namespace {

// A source of fixed periods, then the end.
struct ListSource : PulseSource {
    std::vector<uint32_t> periods;
    size_t next = 0;
    size_t nextPeriods(uint32_t* ticks, size_t max) override {
        if (max == 0 || next >= periods.size()) return 0;
        ticks[0] = periods[next++];
        return 1;
    }
};

}  // namespace

// Drains a source into words, `chunk` at a time.
std::vector<PulseWord> wordsOf(PulseSource& src, PulseWords& words, size_t chunk = 5) {
    std::vector<PulseWord> out;
    PulseWord buf[8];
    bool ended = false;
    size_t guard = 0;
    while (!ended && guard++ < 1000000) {
        const size_t n = words.write(src, buf, chunk < 8 ? chunk : 8, ended);
        for (size_t i = 0; i < n; i++) out.push_back(buf[i]);
    }
    return out;
}

// The words of a train: each period is a high pulse of `high` ticks, then its
// low, in words of two durations, none of them zero.
TEST(pulse_words_carry_each_period) {
    const uint32_t high = 20;
    const std::vector<uint32_t> periods = {10000, 100000, high + 2, 32767 + high, 65534 + high + 1, 1000000, 189};
    for (uint32_t p : periods) {
        ListSource one;
        one.periods = {p};
        PulseWords w(high);
        const std::vector<PulseWord> words = wordsOf(one, w);
        uint64_t total = 0;
        for (size_t i = 0; i < words.size(); i++) {
            const PulseWord& word = words[i];
            CHECK(word.duration0 >= 1 && word.duration0 <= PulseWords::kMaxDuration);
            CHECK(word.duration1 >= 1 && word.duration1 <= PulseWords::kMaxDuration);
            CHECK(!word.level1);
            CHECK_EQ(word.level0, i == 0);  // the high part opens the pulse
            total += word.duration0 + word.duration1;
        }
        // A last tick may be counted twice (a word needs two durations).
        CHECK(total == p || total == p + 1);
        CHECK(!words.empty());
    }
    // 100 000 ticks: the high, then 32 767 + 32 767 + 1 679 of low in three words.
    ListSource big;
    big.periods = {100000};
    PulseWords bw(high);
    CHECK_EQ(wordsOf(big, bw).size(), 3u);
}

TEST(pulse_words_count_each_pulse_once) {
    ListSource src;
    for (uint32_t i = 0; i < 500; i++) src.periods.push_back(40 + i * 37);
    PulseWords w(20);
    const std::vector<PulseWord> words = wordsOf(src, w, 3);
    size_t pulses = 0;
    for (const PulseWord& word : words) pulses += word.level0 ? 1 : 0;
    CHECK_EQ(pulses, 500u);
    CHECK(src.next == 500);
}

namespace {

// The rig's motors and group on a TesserAPI, as the application mounts them.
struct StepDirTreeRig : StepDirRig {
    tesser::Api api;
    StepDirTreeRig() {
        api.mount("a", motor1);
        api.mount("group", group);
    }
    struct Reply {
        tesser::Status status;
        std::string body;
    };
    Reply request(tesser::Op op, const std::string& path, const std::string& body = {}) {
        JsonDocument doc;
        if (!body.empty()) deserializeJson(doc, body);
        tesser::Request req;
        req.op = op;
        req.path = path;
        req.body = doc.as<JsonVariantConst>();
        req.client.authenticated = true;
        tesser::StringReply reply;
        api.handle(req, reply);
        return {reply.status, reply.body};
    }
    Reply get(const std::string& path) { return request(tesser::Op::Get, path); }
    Reply set(const std::string& path, const std::string& body) { return request(tesser::Op::Set, path, body); }
    Reply action(const std::string& path, const std::string& body) { return request(tesser::Op::Set, path, body); }
};

}  // namespace

TEST(step_dir_tree) {
    StepDirTreeRig r;
    CHECK_EQ(tesser::declarationErrors(), 0);
    CHECK_EQ(r.get("/a/present").body, "true");
    CHECK_EQ(r.get("/a/enabled").body, "false");
    CHECK_EQ(r.get("/a/pulseOutputReady").body, "true");
    CHECK_EQ(r.get("/a/pulseStartFailures").body, "0");
    CHECK_EQ(r.get("/a/commandedPosition256").body, "0");
    CHECK_EQ(r.get("/a/commandedPositionValid").body, "true");
    CHECK_EQ(r.get("/a/moveState").body, "\"idle\"");
    CHECK(r.set("/a/velocity", "1000").status == tesser::Status::NotAllowed);
    CHECK(r.set("/a/enabled", "true").status == tesser::Status::Ok);
    CHECK_EQ(r.get("/group/enabled").body, "true");
    CHECK(r.set("/a/velocity", "1000").status == tesser::Status::Ok);
    CHECK_EQ(r.get("/a/velocity").body, "1000");
    CHECK_EQ(r.get("/a/microsteps").body, "16");
    // A claimed motor refuses tree writes, naming the owner.
    r.motor1.claim("motophonique");
    CHECK(r.set("/a/velocity", "500").status == tesser::Status::Busy);
    CHECK_EQ(r.get("/a/owner").body, "\"motophonique\"");
    r.motor1.release();
    CHECK(r.set("/a/velocity", "500").status == tesser::Status::Ok);
    CHECK(r.set("/a/ramp/acceleration", "20000").status == tesser::Status::Ok);
    CHECK_EQ(r.get("/a/ramp/acceleration").body, "20000");
}

TEST(step_dir_relative_move_tree_action_and_observations) {
    StepDirTreeRig r;
    CHECK(r.set("/a/enabled", "true").status == tesser::Status::Ok);
    CHECK(r.action("/a/moveRelative", "{\"steps\":12,\"maxSpeed\":200,\"acceleration\":500,\"deceleration\":800}")
              .status == tesser::Status::Ok);
    CHECK_EQ(r.get("/a/moveState").body, "\"running\"");
    CHECK_EQ(r.get("/a/commandedPosition256").body, "0");
    r.tick(2);
    CHECK_EQ(r.out1.pump(100), 12u);
    r.tick();
    CHECK_EQ(r.get("/a/moveState").body, "\"complete\"");
    CHECK_EQ(r.get("/a/commandedPosition256").body, "192");
    CHECK_EQ(r.get("/a/commandedPositionValid").body, "true");
}

TEST(step_dir_zero_commanded_position_tree_action) {
    StepDirTreeRig r;
    CHECK(r.action("/a/zeroCommandedPosition", "{}").status == tesser::Status::NotAllowed);
    CHECK(r.set("/a/enabled", "true").status == tesser::Status::Ok);
    CHECK(r.action("/a/zeroCommandedPosition", "{}").status == tesser::Status::Ok);
    CHECK_EQ(r.get("/a/commandedPosition256").body, "0");
    CHECK_EQ(r.get("/a/commandedPositionValid").body, "true");
}

TEST(step_dir_move_to_force_and_set_position_tree_actions) {
    StepDirTreeRig r;
    CHECK(r.set("/a/enabled", "true").status == tesser::Status::Ok);
    CHECK(r.action("/a/setCommandedPosition", "{\"position256\":-320}").status == tesser::Status::Ok);
    CHECK_EQ(r.get("/a/commandedPosition256").body, "-320");
    CHECK(r.action("/a/moveTo", "{\"position256\":160,\"maxSpeed\":200,\"acceleration\":500,\"deceleration\":800}")
              .status == tesser::Status::Ok);
    r.tick(2);
    CHECK_EQ(r.out1.pump(1000), 30u);
    r.tick();
    CHECK_EQ(r.get("/a/commandedPosition256").body, "160");
    CHECK(r.set("/a/velocity", "100").status == tesser::Status::Ok);
    const char* move = "{\"steps\":5,\"maxSpeed\":200,\"acceleration\":500,\"deceleration\":800";
    CHECK(r.action("/a/moveRelative", std::string(move) + "}").status == tesser::Status::NotAllowed);
    CHECK(r.action("/a/moveRelative", std::string(move) + ",\"force\":1}").status == tesser::Status::InvalidValue);
    CHECK(r.action("/a/moveRelative", std::string(move) + ",\"force\":true}").status == tesser::Status::Ok);
    CHECK_EQ(r.get("/a/velocity").body, "0");
    CHECK(r.action("/a/setCommandedPosition", "{}").status == tesser::Status::InvalidValue);
}

TEST(step_dir_set_move_rates_tree_action) {
    StepDirTreeRig r;
    CHECK(r.set("/a/enabled", "true").status == tesser::Status::Ok);
    CHECK(r.action("/a/setMoveRates", "{\"maxSpeed\":100}").status == tesser::Status::NotAllowed);
    CHECK(r.action("/a/moveTo", "{\"position256\":16000,\"maxSpeed\":200,\"acceleration\":500,\"deceleration\":800}")
              .status == tesser::Status::Ok);
    CHECK(r.action("/a/setMoveRates", "{\"maxSpeed\":400}").status == tesser::Status::Ok);
    CHECK(r.motor1.moveRates().maxSpeed == 400);
    CHECK(r.motor1.moveRates().deceleration == 800);  // kept
    CHECK(r.action("/a/setMoveRates", "{\"acceleration\":\"fast\"}").status == tesser::Status::InvalidValue);
    CHECK(r.action("/a/setMoveRates", "{\"deceleration\":-1}").status == tesser::Status::NotAllowed);
}

TEST(tmc_says_its_steps_come_from_the_step_input) {
    StepDirRig r;
    r.tick(2);
    CHECK(r.driver1.stepInput());
    fake::Gpio gpio;
    fake::Spi bus;
    fake::Tmc5160 chip;
    chip.attach(bus, kCs1);
    Tmc5160 driver{bus, Tmc5160Config{kCs1, -1}, &gpio};
    Motion motion;
    motion.add(driver);
    motion.begin();
    motion.step(1000000);
    CHECK(!driver.stepInput());
}

TEST(step_dir_live_position_follows_a_playing_train) {
    StepDirRig r;
    r.motor1.enable(true);
    r.motor1.setVelocity(1600);
    r.tick(2);
    CHECK(r.out1.running());
    CHECK_EQ(r.motor1.livePosition256(), 0);
    r.out1.pump(100);
    const int64_t live = r.motor1.livePosition256();
    CHECK(live >= 100 * 16);  // 16 microsteps: 16/256 of a full step each
    CHECK_EQ(live % 16, 0);
    CHECK_EQ(r.motor1.commandedPosition256(), 0);  // where the train started
    r.motor1.hold();
    for (int i = 0; i < 50 && r.out1.running(); i++) r.out1.pump(1000);
    r.tick();
    CHECK(!r.out1.running());
    CHECK(r.motor1.livePosition256() >= live);
    CHECK_EQ(r.motor1.livePosition256(), r.motor1.commandedPosition256());
}

// A chip that lost its power comes back with its stage off, the group still
// on: its motor isn't enabled any more, and its pulses would move nothing.
TEST(step_dir_a_chip_reset_underneath_ends_its_motor_only) {
    StepDirRig r;
    r.motor1.enable(true);
    r.motor1.setVelocity(400);
    r.motor2.setVelocity(400);
    r.tick(2);
    CHECK(r.out1.running());
    CHECK(r.out2.running());
    r.chip1.powerOn();
    for (int i = 0; i < 100 && r.motor1.enabled(); i++) {
        r.motor2.setVelocity(400);
        r.tick();
    }
    r.motor2.setVelocity(400);
    r.tick();
    CHECK(!r.motor1.enabled());
    CHECK_EQ(r.driver1.status().resets, 1u);
    CHECK(!r.out1.running());
    CHECK(!r.motor1.commandedPositionValid());
    CHECK(!r.motor1.setVelocity(400));
    CHECK(r.motor2.enabled());
    CHECK(r.out2.running());
    CHECK(r.motor2.commandedPositionValid());
    CHECK(!r.gpio.level[kEnable]);  // still low: the group is on

    // Enabled again: its stage back on, and a re-zero holds.
    r.motor1.enable(true);
    r.tick(3);
    CHECK(r.motor1.enabled());
    CHECK(r.driver1.enabled());
    CHECK(r.motor1.zeroCommandedPosition());
    r.tick(3);
    CHECK(r.motor1.commandedPositionValid());
    CHECK(r.motor1.setVelocity(400));
    r.tick(2);
    CHECK(r.out1.running());
}

TEST(tmc_driver_error_is_told_anew_when_enabled_again) {
    StepDirRig r;
    const uint8_t gstat = 0x01;
    r.motor1.enable(true);
    r.tick(2);
    r.chip1.regs[gstat] |= 1u << 1;  // drv_err, latched
    r.chip1.regs[gstat] |= 1u << 2;  // uv_cp
    r.tick(100);
    CHECK(r.driver1.status().driverError);
    CHECK(r.driver1.status().undervoltage);
    r.motor1.enable(false);
    r.tick(100);
    CHECK(r.driver1.status().driverError);  // said until enabled again
    r.motor1.enable(true);
    r.tick(100);
    CHECK(!r.driver1.status().driverError);
    CHECK(r.driver1.status().undervoltage);  // the chip's own, not cleared here
}
