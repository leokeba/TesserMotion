#pragma once

// Step and direction motors (docs/DESIGN.md section 4.9): a generator of step
// pulses for a driver strapped for step and direction (a TMC5160 with SD_MODE
// high, whose own motion is off), with a ramp, velocities and holds as a
// MotionDrive has. Several motors share one enable line (a StepDirGroup);
// each has its own step and direction pins and its own pulse output.
//
// A velocity is in µsteps of the chip's resolution (its MRES) per second: a
// STEP pulse is one µstep. The ramp changes the pulse period on every pulse:
// the period follows from the speed, and the speed from the acceleration and
// the period, so the output asks the source for periods in chunks and no
// interrupt runs per step. A velocity through zero ends the train at rest;
// the direction changes only then, after a setup time, before the first pulse
// of the new direction.
//
// The enable line is active low (DRV_ENN). Its power stage is the chip's
// (TOFF), set through the chip's TmcDriver: the group enables both.

#include <stdint.h>

#include <atomic>
#include <string>

#include "tessermotion/motion_drive.h"
#include "tessermotion/platform.h"
#include "tessermotion/tmc_driver.h"

namespace tessermotion {

class StepDirGroup;

// A finite move's rates in the planner's fixed point, so a running train can
// take them without floating point.
struct StepProfile {
    uint32_t accelerationQ8 = 0;
    uint32_t decelerationQ8 = 0;
    uint32_t maxSpeedQ8 = 0;
    uint32_t firstPeriodTicks = 1;
};

// The ramp for one motor: the speed, the period of the next pulse, and the
// speed after it. Pure: the host tests and the platform's refill both use it.
class StepPlanner {
public:
    // The longest period (1 s): slower speeds still pulse once a second.
    static constexpr float kMaxPeriodS = 1.0f;

    // `acceleration` in µsteps/s² (0: speeds jump); `tickHz` the output's
    // clock; `minTicks` the shortest period.
    void configure(float acceleration, uint32_t tickHz, uint32_t minTicks);
    // Configures a finite-move profile. All floating-point work is done here,
    // before the pulse output starts.
    void configureMove(float maxSpeed, float acceleration, float deceleration, uint32_t tickHz, uint32_t minTicks);
    // Starts a train in direction `dir` (±1) from rest.
    void start(int dir);
    // The period of the next pulse, in ticks, toward `target` (signed µsteps/s;
    // a target against the train's direction brakes it to rest first). 0: the
    // train ends (at rest, with nothing to do).
    uint32_t next(int32_t target);
    // The period of the next pulse in a finite move with `stepsRemaining`
    // pulses left, including this one. Returns 0 when none remain.
    uint32_t nextMove(uint64_t stepsRemaining);
    // Continues with a controlled deceleration to rest. Returns 0 at rest.
    uint32_t nextStop();
    // The speed magnitude, µsteps/s, and the train's direction.
    float speed() const;
    // Rounded speed for the pulse refill; does not use floating point.
    int32_t roundedSpeed() const;
    int dir() const { return dir_; }
    // The rates configureMove() set, and setting them on a running train
    // (integer only: the refill does it).
    StepProfile profile() const;
    void setProfile(const StepProfile& profile);
    // Whether the train, at its speed, can stop at the last of `steps` more
    // pulses under its deceleration.
    bool canStopWithin(uint64_t steps) const;
    // Back at rest, without a period (after a stop).
    void rest() {
        speedQ8_ = 0;
        accelerationRemainder_ = 0;
    }

private:
    uint32_t nextToward(uint64_t goal, bool finiteMove);
    static uint64_t integerSqrt(uint64_t value);

    static constexpr uint32_t kSpeedScale = 256;
    uint32_t accelerationQ8_ = 0;
    uint32_t decelerationQ8_ = 0;
    uint32_t maxSpeedQ8_ = 0;
    uint32_t tickHz_ = 1;
    uint32_t minTicks_ = 1;
    uint32_t firstPeriodTicks_ = 1;
    uint64_t speedQ8_ = 0;
    uint64_t accelerationRemainder_ = 0;
    int dir_ = 1;
};

struct StepDirConfig {
    int step;             // STEP
    int dir;              // DIR
    bool invert = false;  // a forward velocity drives DIR low
    uint32_t tickHz = 10000000;  // the output's clock: 0.1 µs
    uint32_t highTicks = 20;     // a pulse: 2 µs high at 10 MHz (the chip wants 100 ns)
};

class StepDirMotor : public MotionDrive, public Part, public PulseSource {
public:
    enum class MoveState : uint8_t { Idle, Running, Stopping, Complete, Cancelled, Interrupted, Failed };
    static constexpr int64_t kPositionUnitsPerFullStep = 256;

    struct Settings {
        float maxSpeed = 51200;      // µsteps/s, the most a velocity can be
        uint32_t deadmanMs = 1000;   // a velocity not renewed for this long stops
        uint32_t dirSetupUs = 50;    // from DIR to the first pulse of the new direction
    };

    // `chip` is the driver strapped for step and direction: the power stage
    // (TOFF) and the resolution (MRES) are its. `group` holds the enable line.
    StepDirMotor(PulseOutput& output, TmcDriver& chip, StepDirGroup& group, const StepDirConfig& config,
                 Gpio* gpio = nullptr);

    // Set before Motion starts, or under lock() afterwards. A lower maxSpeed,
    // and ramp.acceleration, apply to what plays at the next tick.
    Settings settings;

    // MotionDrive. enable() enables the whole group: the enable line is
    // shared. enabled() is false too once the chip's own power stage went off
    // by itself (it lost its power, or was lost from the bus and found
    // again): the pulses stop, the position is invalid, the other motors go
    // on. enable(true) then turns this chip's stage on again.
    void enable(bool on) override;
    bool enabled() override;
    // During a move, the velocity takes it over from its speed without
    // stopping (the move ends `cancelled`, the position still exact).
    bool setVelocity(float microstepsPerSecond) override;
    float velocity() override;
    float actualVelocity() override;
    // An exact, finite move of `steps` STEP pulses. At rest, from here.
    // During a move, it adds to the move's end and the running move goes on
    // to the new one. While a velocity brakes out (0 set, the train still
    // playing), from the pulses so far, without stopping first. Refused
    // while a velocity is set, or the position is invalid, unless `force`:
    // then the velocity ends and the move takes over from its speed, or the
    // move runs with the position still invalid.
    bool moveRelative(int32_t steps, float maxSpeed, float acceleration, float deceleration, bool force = false);
    // To `position256` (canonical units), at the nearest pulse: as
    // moveRelative(), and during a move it replaces the end.
    bool moveTo(int64_t position256, float maxSpeed, float acceleration, float deceleration, bool force = false);
    // A running move's rates, changed as it plays (the end stays). A lower
    // deceleration it can no longer stop in brakes past the end and comes
    // back. False without a move. moveRates() reads them (zeros: no move).
    struct MoveRates {
        float maxSpeed = 0, acceleration = 0, deceleration = 0;
    };
    bool setMoveRates(float maxSpeed, float acceleration, float deceleration);
    MoveRates moveRates();
    // Canonical open-loop position in 1/256 full-step units, independent of
    // MRES. Exact at rest; while a train plays, where the train started.
    int64_t commandedPosition256();
    // The same with the playing train's pulses so far: where the motor is
    // now, ahead of it by the pulses the output holds (a block at most).
    int64_t livePosition256();
    bool commandedPositionValid();
    // Asserts the current shaft position is zero without moving the motor.
    // Accepted only while enabled and fully idle.
    bool zeroCommandedPosition();
    // Asserts the shaft is at `position256` now and marks the position valid,
    // at any time. Exact at rest; while a train plays, the pulses the output
    // holds (a block at most) count as done. A running move keeps its
    // remaining distance.
    bool setCommandedPosition(int64_t position256);
    MoveState moveState();
    // A finite move decelerates and drains before returning its final position;
    // velocity motion retains its usual ramp-to-zero behavior.
    void hold() override;
    uint16_t microsteps() override;
    bool pulseOutputReady() const { return outputReady_.load(std::memory_order_relaxed); }
    uint32_t pulseStartFailures() const { return startFailures_.load(std::memory_order_relaxed); }
    void claim(const char* owner) override;
    void release() override;
    std::string owner() override;
    bool present() override;

    // Part
    void begin() override;
    void update(uint64_t now) override;
    // Disables the motor (through the group).
    void stop() override;

    // PulseSource, from the platform's refill.
    size_t nextPeriods(uint32_t* ticks, size_t max) override;

private:
    friend class StepDirGroup;
    // Under the lock: the train stops and the motor rests (the group disabled).
    void rest();
    // Under the lock: drains the refill's count into the train, and once the
    // output has drained, commits the train to the position and completes or
    // cancels the move it served.
    void settleTrain();
    // Under the lock, after output_.stop(): commits the train's generated
    // pulses and invalidates the position (the output dropped some).
    void dropTrain();
    void commitSteps(uint64_t steps, int dir, uint16_t microsteps);
    // livePosition256(), under the lock.
    int64_t livePosition() const;
    // The chip's stage went off underneath: see enabled().
    void lost();
    // Pulses from the position (a playing train's start) to the move's end.
    int64_t pulsesToEnd() const;
    void endMove(MoveState state);
    float speedLimit() const;
    // Checks a move's rates and clamps and rounds its speed.
    bool ratesOk(float& maxSpeed, float acceleration, float deceleration) const;
    // Posts the move's end and rates to a playing train (a stop, once held).
    void postMove();
    bool moveGuards(bool force, float& maxSpeed, float acceleration, float deceleration, int64_t& units);
    bool startMove(int64_t end256, int64_t units, float maxSpeed, float acceleration, float deceleration);
    // A new end or a stop for the playing train, from the lock's side; the
    // refill takes it at its next call.
    void post(uint8_t mode, uint32_t end, const StepProfile& profile);
    void takeMailbox();

    PulseOutput& output_;
    TmcDriver& chip_;
    StepDirGroup& group_;
    const StepDirConfig config_;
    Gpio* gpio_;

    // Target and actual velocity: written under the lock, read by the refill.
    std::atomic<int32_t> target_{0};
    std::atomic<int32_t> actual_{0};
    // Pulses the refill has given the current train, drained each tick.
    std::atomic<uint32_t> trainSteps_{0};
    std::atomic<bool> outputReady_{false};
    std::atomic<uint32_t> startFailures_{0};
    // The mailbox to the refill (a sequence lock).
    std::atomic<uint32_t> mailboxSeq_{0};
    std::atomic<uint8_t> mailboxMode_{0};
    std::atomic<uint32_t> mailboxEnd_{0};  // pulses from the train's start, along it, modulo 2³²
    std::atomic<uint32_t> mailboxAcceleration_{0};
    std::atomic<uint32_t> mailboxDeceleration_{0};
    std::atomic<uint32_t> mailboxMaxSpeed_{0};
    std::atomic<uint32_t> mailboxFirstPeriod_{0};

    // The refill's only (set by the lock's side while the output is stopped).
    StepPlanner planner_;
    uint8_t mode_ = 0;                 // velocity, move, or stop
    uint64_t moveStepsRemaining_ = 0;
    uint32_t trainGenerated_ = 0;      // modulo 2³²
    uint32_t seenSeq_ = 0;

    // Under the lock.
    float velocity_ = 0;       // as set
    uint64_t renewedUs_ = 0;   // when the velocity was last set
    int dir_ = 1;              // the DIR pin's direction
    uint64_t dirSetUs_ = 0;    // when DIR was set
    bool dirSet_ = false;
    bool train_ = false;                // a train started and not yet committed
    int trainDir_ = 1;
    uint16_t trainMicrosteps_ = 0;
    uint64_t trainSteps64_ = 0;
    float trainAcceleration_ = 0;       // a velocity train's ramp, as last given to the refill
    bool moveActive_ = false;
    bool moveCancelled_ = false;        // hold() asked for a stop
    int64_t moveEnd256_ = 0;
    float moveMaxSpeed_ = 0;
    float moveAcceleration_ = 0;
    float moveDeceleration_ = 0;
    uint16_t moveMicrosteps_ = 0;       // MRES when the move was accepted
    int64_t commandedPosition256_ = 0;  // zero at boot; a playing train's start
    bool commandedPositionValid_ = true;
    bool lost_ = false;  // lost() done, until enabled again
    MoveState moveState_ = MoveState::Idle;
    std::string owner_;
};

// The enable line both motors share, and the motors it enables.
class StepDirGroup : public Part {
public:
    static constexpr size_t kMaxMotors = 4;

    // `enable`: EN, active low; -1: tied low on the board (the chips'
    // power stages then follow the enable calls alone).
    explicit StepDirGroup(int enable, Gpio* gpio = nullptr);

    // Adds a motor to the group, before begin().
    bool add(StepDirMotor& motor);

    // Enables or disables every motor's power stage and drives EN.
    void enable(bool on);
    bool enabled();

    // Part
    void begin() override;
    void update(uint64_t now) override { (void)now; }
    // Disables everything.
    void stop() override;

private:
    const int enable_;
    Gpio* gpio_;
    bool enabled_ = false;  // under the lock
    StepDirMotor* motors_[kMaxMotors] = {};
    size_t count_ = 0;
};

}  // namespace tessermotion
